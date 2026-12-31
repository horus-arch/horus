"""The most that the subject takes becomes a limit of the safety controller.

On the arm with its safety controller. The test is the operator, the session and the
supervisor: it types the values of the stimulation channel and reads the safety controller back.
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
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState, SessionState, SupervisorState

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
CHANNEL = 'right_biceps_brachii'
NODE = '/devices/arm/calibration'
SAFETY = '/devices/arm/safety_controller'
LIMIT = f'{CHANNEL}/pulse_width.subject_max'
TYPED = [0.0001, 0.00025]  # threshold and maximum [s]
CURRENT = f'{CHANNEL}/current.subject_max'
TOO_MUCH = [10.0, 30.0]  # typed in mA: the device gives 0.06 A at most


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
                'calibrations': ['current', 'pulse_width'],
                'current.type': 'horus_calibration_core/Typed',
                'current.interface': 'current',
                'current.fields': ['threshold', 'maximum'],
                'current.names': [CHANNEL],
                'current.limit_max': 'maximum',
                'pulse_width.type': 'horus_calibration_core/Typed',
                'pulse_width.interface': 'pulse_width',
                'pulse_width.fields': ['threshold', 'maximum'],
                'pulse_width.names': [CHANNEL],
                'pulse_width.limit_max': 'maximum',
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    return LaunchDescription([robot, calibration, launch_testing.actions.ReadyToTest()])


class TestSubjectLimit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_subject_limit')
        cls.state = CalibrationState()
        cls.report = None
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.calibrate = ActionClient(node, Calibrate, f'{NODE}/calibrate')
        cls.getter = node.create_client(GetParameters, f'{SAFETY}/get_parameters')
        cls.setter = node.create_client(SetParameters, f'{SAFETY}/set_parameters')
        cls.lifecycle = node.create_client(ChangeState, f'{NODE}/change_state')
        cls.mode = SupervisorState.MODE_STANDBY
        node.create_timer(0.1, cls.supervise)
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
    def supervise(cls):
        cls.supervisor.publish(SupervisorState(mode=cls.mode, may_move=['arm']))

    @classmethod
    def on_state(cls, msg):
        if msg.node == NODE:
            cls.state = msg

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == NODE:
                cls.report = status

    def setUp(self):
        type(self).mode = SupervisorState.MODE_STANDBY
        time.sleep(0.3)

    def wait(self, done, what, timeout=10.0):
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

    def limit(self, name=LIMIT):
        """Read the limit of the subject that the safety controller holds."""
        return self.call(self.getter, GetParameters.Request(names=[name])).values[0].double_value

    def select(self, subject):
        self.session.publish(SessionState(subject=subject))
        self.wait(lambda: self.state.subject == subject, f'the node does not follow {subject!r}')

    def said(self, name='pulse_width'):
        """Give what the node says of the limit: if there is one, and if it is applied."""
        one = next((one for one in self.state.calibrations if one.calibration == name), None)
        if one is None:
            return None, None
        self.assertTrue(one.limits)
        return one.calibrated, one.applied

    def type_values(self, values=TYPED, name='pulse_width'):
        """Type the values of a calibration. Return how it ended, and the result."""
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration=name, unit=CHANNEL, values=values)
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        done = sent.result().get_result_async()
        self.wait(done.done, 'it does not end')
        return done.result().status, done.result().result

    def test_1_without_a_subject_there_is_no_limit(self):
        self.select('')
        self.wait(lambda: math.isnan(self.limit()), 'a limit without a subject')
        self.wait(lambda: self.said() == (False, True), 'that there is none is not applied')

    def test_2_the_typed_maximum_is_the_limit(self):
        self.select('S01')
        status, result = self.type_values()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(self.limit(), TYPED[1])  # done: the safety controller has it already
        self.wait(lambda: self.said() == (True, True), 'the limit is held, and not applied')
        file = DATA / result.files[0]
        self.assertTrue(file.is_file())
        self.assertFalse(file.with_suffix('.mcap').exists())  # typed: nothing was measured

    def test_3_a_limit_that_is_lost_comes_back_at_once_also_in_a_protocol(self):
        self.select('S01')
        self.wait(lambda: self.limit() == TYPED[1] and self.said() == (True, True), 'no limit')
        type(self).mode = SupervisorState.MODE_RUN
        time.sleep(0.3)
        lost = Parameter(LIMIT, value=math.nan).to_parameter_msg()
        self.call(self.setter, SetParameters.Request(parameters=[lost]))  # it started again
        self.wait(lambda: self.limit() == TYPED[1], 'the limit is not written again')
        self.wait(lambda: self.said() == (True, True), 'it is held again, and not applied')
        type(self).mode = SupervisorState.MODE_STANDBY

    def test_4_a_node_that_starts_again_in_a_protocol_takes_no_limit_away(self):
        self.select('S01')
        self.wait(lambda: self.limit() == TYPED[1] and self.said() == (True, True), 'no limit')
        type(self).mode = SupervisorState.MODE_RUN
        time.sleep(0.3)
        steps = (
            Transition.TRANSITION_DEACTIVATE,
            Transition.TRANSITION_CLEANUP,
            Transition.TRANSITION_CONFIGURE,
            Transition.TRANSITION_ACTIVATE,
        )
        type(self).state = CalibrationState()
        for step in steps:  # as when its program died
            request = ChangeState.Request(transition=Transition(id=step))
            self.assertTrue(self.call(self.lifecycle, request).success)
            if step == Transition.TRANSITION_DEACTIVATE:  # nobody looks at the limit any more
                self.wait(lambda: self.said() == (True, False), 'a node that sleeps vouches')
        end = time.monotonic() + 2.5
        while time.monotonic() < end:
            self.assertEqual(self.limit(), TYPED[1])
            time.sleep(0.02)
        # and it comes back with the results of the subject, although the protocol runs
        self.wait(lambda: self.said() == (True, True), 'it is not applied again')
        self.assertEqual(self.state.subject, 'S01')
        type(self).mode = SupervisorState.MODE_STANDBY

    def test_5_another_subject_has_its_own(self):
        self.select('S02')
        self.wait(lambda: math.isnan(self.limit()), 'the limit of another subject stays')
        self.wait(lambda: self.said() == (False, True), 'that S02 has none is not applied')
        self.select('S01')
        self.wait(lambda: self.limit() == TYPED[1], 'the limit of the subject does not come back')

    def test_6_a_limit_that_is_refused_does_not_hold_back_the_others(self):
        self.select('S03')
        status, result = self.type_values(TOO_MUCH, 'current')
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)  # it is not done, and it says why
        self.assertIn(f'{CHANNEL}: safety_controller does not take it: ', result.message)
        self.wait(lambda: self.said('current') == (True, False), 'a refused limit is applied')
        why = f'the limit of the subject for {CHANNEL}/current is not applied: safety_controller'
        self.wait(lambda: why in self.report.message, 'the diagnostics do not say why')
        self.assertNotEqual(self.report.level, DiagnosticStatus.OK)
        less = [TYPED[0], 0.8 * TYPED[1]]
        status, result = self.type_values(less)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(self.limit(), less[1])  # the good limit does not wait for the wrong one
        for subject, most in (('S01', TYPED[1]), ('S03', less[1])):
            self.select(subject)
            self.wait(lambda most=most: self.limit() == most, f'{subject} has no limit of its own')
        self.assertTrue(math.isnan(self.limit(CURRENT)))
        time.sleep(1.0)
        self.assertEqual(self.said('current'), (True, False))
        self.assertEqual(self.said(), (True, True))
