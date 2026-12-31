"""The joint limits of the body of the subject reach the safety controller of a device.

On the arm with its safety controller. The test is the operator, the session and the body
model: it says how far the elbow goes, and reads the safety controller back.
"""

import atexit
import contextlib
import math
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from horus_msgs.action import Calibrate
from horus_msgs.msg import BodyState, CalibrationState, JointLimits, SessionState

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
ELBOW = 'right_elbow_sagittal'  # the arm goes from 0 to 2.3 rad
NODE = '/devices/arm/calibration'
SAFETY = '/devices/arm/safety_controller'
LEAST = f'{ELBOW}/position.subject_min'
MOST = f'{ELBOW}/position.subject_max'
NONE = math.nan
NORMAL = f'; within the limits of a normal person: {ELBOW}'


def generate_test_description():
    share = get_package_share_directory('horus_sim')
    robot = IncludeLaunchDescription(
        f'{share}/launch/arm.launch.py',
        launch_arguments={
            'controller': 'safety_controller',
            'controller_config': f'{share}/config/arm_safety_controller.yaml',
        }.items(),
    )
    calibration = LifecycleNode(
        package='horus_device_calibration',
        executable='calibration',
        name='calibration',
        namespace='/devices/arm',
        parameters=[
            {
                'body': '/human/model/state',
                'calibrations': ['elbow'],
                'elbow.type': 'horus_calibration_core/Typed',
                'elbow.interface': 'position',
                'elbow.fields': ['least', 'most'],
                'elbow.names': [ELBOW],
                'elbow.limit_min': 'least',
                'elbow.limit_max': 'most',
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    return LaunchDescription([robot, calibration, launch_testing.actions.ReadyToTest()])


class TestBodyLimits(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_body_limits')
        cls.state = CalibrationState()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.body = node.create_publisher(BodyState, '/human/model/state', latched)
        cls.said = []  # every state of the node: (subject, why the limits are not kept)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        cls.report = ''  # what the node says of itself
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.calibrate = ActionClient(node, Calibrate, f'{NODE}/calibrate')
        cls.getter = node.create_client(GetParameters, f'{SAFETY}/get_parameters')
        cls.setter = node.create_client(SetParameters, f'{SAFETY}/set_parameters')
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()
        cls.thread.join()

    @classmethod
    def spin(cls):
        with contextlib.suppress(ExternalShutdownException):
            rclpy.spin(cls.node)

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == NODE:
                cls.report = status.message

    @classmethod
    def on_state(cls, msg):
        if msg.node == NODE:
            cls.state = msg
            cls.said.append((msg.subject, msg.unkept))

    def wait(self, done, what, timeout=15.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.state}; {self.report}')

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(20.0))
        done = client.call_async(request)
        self.wait(done.done, 'no answer')
        return done.result()

    def kept(self):
        """Read how far the elbow may go for the subject, in the safety controller."""
        answer = self.call(self.getter, GetParameters.Request(names=[LEAST, MOST]))
        return tuple(value.double_value for value in answer.values)

    def wait_kept(self, least, most):
        """Wait until the safety controller has these limits, and the node says so."""

        def there():
            same = all(
                a == b or (math.isnan(a) and math.isnan(b))
                for a, b in zip(self.kept(), (least, most), strict=True)
            )
            return same and self.state.unkept == ''

        self.wait(there, f'the safety controller does not have {least} and {most}: {self.kept()}')

    def select(self, subject):
        self.session.publish(SessionState(subject=subject))
        self.wait(lambda: self.state.subject == subject, f'the node does not follow {subject!r}')

    def show(self, subject, least, most, given=False, problem=''):
        """Be the body model: say how far the elbow goes, and another joint too."""
        limits = [
            JointLimits(joint=joint, min=least, max=most, min_given=given, max_given=given)
            for joint in (ELBOW, 'right_knee_sagittal')  # the arm has no knee
        ]
        self.body.publish(BodyState(subject=subject, limits=limits, problem=problem))

    def measure(self, least, most):
        """Measure the elbow of the subject."""
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration='elbow', unit=ELBOW, values=[least, most])
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        done = sent.result().get_result_async()
        self.wait(done.done, 'it does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_SUCCEEDED)

    def test_1_nobody_moves_before_the_body_is_known_and_then_the_normal_limits_count(self):
        self.select('S01')
        self.wait(lambda: 'the body of S01 are not known yet' in self.state.unkept, 'not said')
        self.show('S01', 0.2, 2.0)
        self.wait_kept(0.2, 2.0)
        (elbow,) = self.state.calibrations
        self.assertFalse(elbow.calibrated)  # a normal limit is no measured one
        self.assertTrue(elbow.applied)
        self.wait(lambda: self.report.endswith(NORMAL), 'nobody says that it is a normal one')

    def test_2_what_was_measured_counts_and_of_a_typed_one_the_narrower(self):
        self.measure(0.1, 2.1)
        self.wait_kept(0.1, 2.1)
        self.wait(lambda: 'normal person' not in self.report, 'it is a measured one')
        self.show('S01', 0.05, 1.5, given=True)
        self.wait_kept(0.1, 1.5)
        self.show('S01', 0.2, 2.0)  # what was typed is taken back
        self.wait_kept(0.1, 2.1)

    def test_3_another_subject_never_has_the_limits_of_the_one_before(self):
        self.said.clear()
        self.select('S02')
        self.wait(lambda: 'the body of S02 are not known yet' in self.state.unkept, 'not said')
        self.assertEqual(self.kept(), (0.1, 2.1))  # nothing is wider before it is known
        self.show('S02', 0.3, 1.8)
        self.wait_kept(0.3, 1.8)
        ready = [said for said in self.said if said == ('S02', '')]
        self.assertEqual(self.said.index(ready[0]), len(self.said) - len(ready), self.said)
        self.select('S01')
        self.show('S01', 0.2, 2.0)
        self.wait_kept(0.1, 2.1)

    def test_4_a_limit_that_is_lost_comes_back(self):
        lost = [Parameter(name, value=NONE).to_parameter_msg() for name in (LEAST, MOST)]
        self.call(self.setter, SetParameters.Request(parameters=lost))
        self.wait_kept(0.1, 2.1)

    def test_5_a_body_beyond_the_device_limits_nothing(self):
        self.select('S03')
        self.show('S03', -0.02, 2.5)
        self.wait_kept(NONE, NONE)

    def test_6_a_file_that_cannot_be_used_is_no_normal_body(self):
        self.show('S03', 0.2, 2.0, problem='subject.yaml cannot be read')
        self.wait(lambda: 'subject.yaml cannot be read' in self.state.unkept, 'it is not said')

    def test_7_nobody_sets_how_far_the_device_goes(self):
        own = Parameter(f'{ELBOW}/position.range', value=[0.0, 9.0]).to_parameter_msg()
        (answer,) = self.call(self.setter, SetParameters.Request(parameters=[own])).results
        self.assertFalse(answer.successful)
        self.assertIn('is no setting', answer.reason)
