"""The calibration node with a controller that corrects the values in the control loop.

On the exoskeleton: the stock controller `chained_filter_controller` runs the filter `Offset` of
this package for the torque of every joint and for the torque of the thigh sensor, and a second
joint state broadcaster publishes what that controller gives to other controllers. The test is the
operator and the session.
"""

import atexit
import contextlib
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from control_msgs.msg import DynamicJointState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState, SessionState, SupervisorState

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
CONFIG = str(Path(__file__).parent / 'calibration_filter.yaml')
KNEE = ('right_knee_sagittal', 'effort')
HIP = ('right_hip_sagittal', 'effort')
THIGH = ('right_thigh_interaction', 'torque')  # a sensor that is tied to no joint
RAW = {KNEE: -0.8, HIP: 1.5, THIGH: 0.7}  # what three values read without load [Nm]
NODE = '/devices/exo/calibration'
FILTER = 'calibration_filter'
SINGLE = '/devices/exo/single'  # a second node, for a controller that filters one value only


def generate_test_description():
    robot = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('horus_sim'), 'launch', 'exo.launch.py']),
        launch_arguments={'person': 'false'}.items(),
    )

    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                controller,
                '--controller-manager',
                '/devices/exo/controller_manager',
                '--param-file',
                CONFIG,
            ],
        )

    # The broadcaster asks for what the filters give, so it starts when they are there.
    filtering = spawner(FILTER)
    single = spawner('single_filter')
    then_single = RegisterEventHandler(OnProcessExit(target_action=filtering, on_exit=[single]))
    broadcaster = RegisterEventHandler(
        OnProcessExit(target_action=single, on_exit=[spawner('calibration_broadcaster')])
    )
    calibration = LifecycleNode(
        package='horus_device_calibration',
        executable='calibration',
        name='calibration',
        namespace='/devices/exo',
        parameters=[
            {
                'controller': FILTER,
                'calibrations': ['torque_zero', 'interaction_zero'],
                'torque_zero.type': 'horus_device_calibration/Zero',
                'torque_zero.interface': 'effort',
                'torque_zero.duration': 0.5,
                'interaction_zero.type': 'horus_device_calibration/Zero',
                'interaction_zero.interface': 'torque',
                'interaction_zero.duration': 0.5,
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    one_value = LifecycleNode(
        package='horus_device_calibration',
        executable='calibration',
        name='single',
        namespace='/devices/exo',
        parameters=[
            {
                'controller': 'single_filter',
                'calibrations': ['interaction_zero'],
                'interaction_zero.type': 'horus_device_calibration/Zero',
                'interaction_zero.interface': 'torque',
                'interaction_zero.duration': 0.5,
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    return LaunchDescription(
        [
            robot,
            filtering,
            then_single,
            broadcaster,
            calibration,
            one_value,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestCalibrationController(unittest.TestCase):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_calibration_controller')
        cls.value = {}  # by name and interface: what the controller gives to other controllers
        cls.alone = None  # what the controller with one value gives for the thigh sensor
        cls.state = CalibrationState()
        cls.report = DiagnosticStatus()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        topic = '/devices/exo/calibration_broadcaster/dynamic_joint_states'
        node.create_subscription(DynamicJointState, topic, cls.on_values, 10)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        cls.mode = SupervisorState(mode=SupervisorState.MODE_STANDBY)
        node.create_timer(0.1, lambda: cls.supervisor.publish(cls.mode))
        cls.calibrate = ActionClient(node, Calibrate, f'{NODE}/calibrate')
        cls.calibrate_single = ActionClient(node, Calibrate, f'{SINGLE}/calibrate')
        cls.switch = node.create_client(ChangeState, f'{NODE}/change_state')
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
    def on_values(cls, msg):
        cls.value = {
            (name.removeprefix(f'{FILTER}/'), interface): value
            for name, given in zip(msg.joint_names, msg.interface_values, strict=True)
            for interface, value in zip(given.interface_names, given.values, strict=True)
            if name.startswith(f'{FILTER}/')
        }
        for name, given in zip(msg.joint_names, msg.interface_values, strict=True):
            if name == f'single_filter/{THIGH[0]}':
                cls.alone = given.values[0]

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
        type(self).mode = SupervisorState(mode=SupervisorState.MODE_STANDBY)

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.value}; {self.report.message}; {self.state}')

    def new_subject(self):
        """Be the session: select a subject that nobody has used yet, and wait for the node."""
        type(self).count += 1
        subject = f'S{self.count:02d}'
        self.session.publish(SessionState(subject=subject))
        self.wait(
            lambda: self.state.subject == subject and len(self.state.calibrations) == 7,
            f'the node does not follow subject {subject!r}',
            30.0,
        )
        return subject

    def calibrated(self, unit='', calibration='torque_zero', button=None):
        """Press the button and wait for the end. Return how it ended, and the result."""
        button = button or self.calibrate
        self.assertTrue(button.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration=calibration, unit=unit)
        sent = button.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted, 'the calibration was refused')
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        return done.result().status, done.result().result

    def says(self, count):
        """Wait until the node says how many values are calibrated and in the controller."""
        expected = f'{count} of 7 values calibrated, applied by {FILTER}'
        self.wait(lambda: self.report.message == expected, f'the node does not say: {expected}')
        self.assertEqual(self.report.level, DiagnosticStatus.OK)

    def assert_value(self, expected, value=KNEE):
        self.wait(
            lambda: abs(self.value.get(value, 1e9) - expected) < 0.01,
            f'{value} that the controller gives is not {expected}',
            5.0,
        )

    def test_1_the_controller_gives_the_raw_values_until_one_is_calibrated(self):
        # its three controllers are started one after the other, each by a program of its own
        self.wait(lambda: self.value, 'the controllers do not start', 30.0)
        self.new_subject()
        for value, raw in RAW.items():
            self.assert_value(raw, value)
        self.says(0)
        # this node does not correct a second time: it publishes no values of its own
        topics = [name for name, _ in self.node.get_topic_names_and_types()]
        self.assertNotIn(f'{NODE}/values', topics)

    def test_2_a_result_is_applied_in_the_control_loop_and_only_for_its_value(self):
        self.new_subject()
        status, result = self.calibrated(KNEE[0])
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assert_value(0.0, KNEE)
        self.assert_value(RAW[HIP], HIP)
        self.assert_value(RAW[THIGH], THIGH)
        self.says(1)

        # the sensor that is no joint, by the calibration that handles its interface
        status, result = self.calibrated(calibration='interaction_zero')
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assert_value(0.0, THIGH)
        self.assert_value(RAW[HIP], HIP)
        self.says(2)

    def test_3_another_subject_gets_the_raw_values_and_a_new_start_applies_again(self):
        first = self.new_subject()
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(
            self.calibrated(calibration='interaction_zero')[0], GoalStatus.STATUS_SUCCEEDED
        )
        for value in RAW:
            self.assert_value(0.0, value)

        self.new_subject()  # nothing of the subject before stays in the control loop
        for value, raw in RAW.items():
            self.assert_value(raw, value)

        self.session.publish(SessionState(subject=first))
        self.assert_value(0.0, KNEE)
        self.restart()
        self.says(7)  # it loaded the saved results and wrote them again
        self.assert_value(0.0, THIGH)

    def restart(self):
        """Bring the node down and up again, as after a crash of its program."""
        for transition in (
            Transition.TRANSITION_DEACTIVATE,
            Transition.TRANSITION_CLEANUP,
            Transition.TRANSITION_CONFIGURE,
            Transition.TRANSITION_ACTIVATE,
        ):
            self.assertTrue(self.switch.wait_for_service(10.0))
            request = ChangeState.Request(transition=Transition(id=transition))
            done = self.switch.call_async(request)
            self.wait(done.done, 'no answer')
            self.assertTrue(done.result().success)

    def test_4_a_result_that_the_node_does_not_know_any_more_leaves_the_control_loop(self):
        self.session.publish(SessionState(subject=''))  # nothing is saved
        self.wait(lambda: self.state.subject == '', 'the node does not follow')
        self.assertEqual(self.calibrated(KNEE[0])[0], GoalStatus.STATUS_SUCCEEDED)
        self.assert_value(0.0, KNEE)

        self.restart()  # the node has no result now, and the controller still has the offset
        self.says(0)
        self.assert_value(RAW[KNEE], KNEE)

    def test_5_a_protocol_corrects_every_joint_before_its_step_is_over(self):
        self.new_subject()
        self.says(0)
        type(self).mode = SupervisorState(
            mode=SupervisorState.MODE_RUN, calibrating=[f'{NODE}/torque_zero']
        )
        time.sleep(0.3)
        status, result = self.calibrated()
        # the step is over: from here on nothing may be written while the protocol runs
        type(self).mode = SupervisorState(mode=SupervisorState.MODE_RUN)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assert_value(0.0, KNEE)
        self.assert_value(0.0, HIP)
        self.says(6)

    def test_6_a_controller_with_one_value(self):
        self.wait(lambda: self.alone is not None, 'the controller with one value gives nothing')
        self.assertAlmostEqual(self.alone, RAW[THIGH], delta=0.01)
        status, result = self.calibrated(
            calibration='interaction_zero', button=self.calibrate_single
        )
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.wait(lambda: abs(self.alone) < 0.01, f'the value is not corrected: {self.alone}', 5.0)
