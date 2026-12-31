"""Values that the operator types, on the calibration node of a stimulator.

The test is the device, the operator, the session and the supervisor. The device has one
stimulation channel with a pulse width and a current, and a joint with a torque. The operator finds
by hand at which stimulation the muscle first contracts and how much the subject takes, and types
it.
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
from control_msgs.msg import DynamicJointState, InterfaceValue
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import yaml

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState, SessionState, SupervisorState

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
CHANNEL = 'right_biceps_brachii'
SILENT = 'right_triceps_brachii'  # a channel without state interfaces: its values never arrive
ELBOW = 'right_elbow_sagittal'
NODE = '/devices/stimulator/calibration'
FIELDS = ['threshold', 'maximum']


def generate_test_description():
    calibration = LifecycleNode(
        package='horus_device_calibration',
        executable='calibration',
        name='calibration',
        namespace='/devices/stimulator',
        parameters=[
            {
                'calibrations': ['torque_zero', 'pulse_width', 'current'],
                'torque_zero.type': 'horus_device_calibration/Zero',
                'torque_zero.interface': 'effort',
                'torque_zero.duration': 0.5,
                'pulse_width.type': 'horus_calibration_core/Typed',
                'pulse_width.interface': 'pulse_width',
                'pulse_width.fields': FIELDS,
                'current.type': 'horus_calibration_core/Typed',
                'current.interface': 'current',
                'current.fields': FIELDS,
                'current.names': [CHANNEL, SILENT],
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    return LaunchDescription([calibration, launch_testing.actions.ReadyToTest()])


class TestTypedValues(unittest.TestCase):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_typed_values')
        cls.state = CalibrationState()
        cls.value = {}  # by name and interface, of the last message of the node
        cls.messages = 0
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.device = node.create_publisher(
            DynamicJointState, '/devices/stimulator/dynamic_joint_states', 10
        )
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        node.create_subscription(DynamicJointState, f'{NODE}/values', cls.on_values, 10)
        cls.calibrate = ActionClient(node, Calibrate, f'{NODE}/calibrate')
        cls.mode = SupervisorState.MODE_STANDBY
        node.create_timer(0.01, cls.measure)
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
    def measure(cls):
        """Be the device: report every value by name, as the joint state broadcaster does."""
        msg = DynamicJointState(joint_names=[CHANNEL, ELBOW])
        msg.interface_values = [
            InterfaceValue(interface_names=['pulse_width', 'current'], values=[0.0002, 0.03]),
            InterfaceValue(interface_names=['position', 'effort'], values=[0.4, 0.2]),
        ]
        msg.header.stamp = cls.node.get_clock().now().to_msg()
        cls.device.publish(msg)

    @classmethod
    def supervise(cls):
        """Be the supervisor: say the mode, in which this device may move."""
        cls.supervisor.publish(SupervisorState(mode=cls.mode, may_move=['stimulator']))

    @classmethod
    def on_values(cls, msg):
        cls.value = {
            (name, interface): value
            for name, given in zip(msg.joint_names, msg.interface_values, strict=True)
            for interface, value in zip(given.interface_names, given.values, strict=True)
        }
        cls.messages += 1

    @classmethod
    def on_state(cls, msg):
        if msg.node == NODE:
            cls.state = msg

    def setUp(self):
        type(self).mode = SupervisorState.MODE_STANDBY
        time.sleep(0.3)  # the node hears the mode ten times per second

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.state}')

    def new_subject(self):
        """Be the session: select a subject that nobody has used yet."""
        type(self).count += 1
        return self.select(f'S{self.count:02d}')

    def select(self, subject):
        self.session.publish(SessionState(subject=subject))
        self.wait(
            lambda: self.state.subject == subject and len(self.state.calibrations) == 4,
            f'the node does not follow subject {subject!r}',
            30.0,
        )
        return subject

    def unit(self, calibration, name=CHANNEL):
        return next(
            one
            for one in self.state.calibrations
            if one.calibration == calibration and one.unit == name
        )

    def typed(self, calibration, values, unit=CHANNEL):
        """Send what the operator typed, and wait for the end. Return how it ended, the result."""
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration=calibration, unit=unit, values=values)
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted, 'the goal was refused')
        done = sent.result().get_result_async()
        self.wait(done.done, 'it does not end')
        return done.result().status, done.result().result

    def test_the_node_says_what_the_operator_types(self):
        self.new_subject()
        units = sorted(
            (one.calibration, one.unit, list(one.fields)) for one in self.state.calibrations
        )
        self.assertEqual(
            units,
            [
                ('current', CHANNEL, FIELDS),
                ('current', SILENT, FIELDS),  # named, so known without its values
                ('pulse_width', CHANNEL, FIELDS),
                ('torque_zero', ELBOW, []),  # a calibration that collects asks for nothing
            ],
        )
        self.assertFalse(self.unit('pulse_width').calibrated)
        self.assertEqual(list(self.unit('pulse_width').values), [])

    def test_a_channel_whose_values_never_arrive_takes_typed_values(self):
        self.new_subject()
        status, result = self.typed('current', [0.01, 0.04], SILENT)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.wait(lambda: self.unit('current', SILENT).calibrated, 'the node does not use them')
        self.assertEqual(list(self.unit('current', SILENT).values), [0.01, 0.04])

    def test_typed_values_are_kept_and_saved_for_the_subject(self):
        subject = self.new_subject()
        status, result = self.typed('pulse_width', [0.00012, 0.00028])
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(result.summary, f'{CHANNEL}: threshold 0.00012, maximum 0.00028')
        self.wait(lambda: self.unit('pulse_width').calibrated, 'the node does not use them')
        self.assertEqual(list(self.unit('pulse_width').values), [0.00012, 0.00028])
        saved = yaml.safe_load((DATA / result.files[0]).read_text())
        self.assertEqual(saved['result'], {'threshold': 0.00012, 'maximum': 0.00028})
        folder = f'subjects/{subject}/calibrations{NODE}/pulse_width/{CHANNEL}/'
        self.assertTrue(result.files[0].startswith(folder), result.files[0])
        self.assertFalse(self.unit('current').calibrated)  # every calibration has its own
        before = self.messages
        self.wait(lambda: self.messages > before + 2, 'the node does not publish')
        self.assertNotIn((CHANNEL, 'pulse_width'), self.value)  # typed values correct nothing

        self.new_subject()  # another person: nothing of the first stays in use
        self.assertEqual(list(self.unit('pulse_width').values), [])
        self.select(subject)
        self.wait(
            lambda: list(self.unit('pulse_width').values) == [0.00012, 0.00028],
            'the values of the subject do not come back',
        )

    def test_wrong_values_change_nothing_and_say_why(self):
        self.new_subject()
        self.assertEqual(self.typed('current', [0.02, 0.05])[0], GoalStatus.STATUS_SUCCEEDED)
        for values, unit, why in (
            ([0.02], CHANNEL, 'it needs one value for each of: threshold maximum'),
            ([0.02, math.nan], CHANNEL, 'a value is not a number'),
            ([0.02, 0.05], '', 'typed values are for one unit at a time'),
        ):
            status, result = self.typed('current', values, unit)
            self.assertEqual(status, GoalStatus.STATUS_ABORTED)
            self.assertEqual(result.message, why)
        self.assertEqual(list(self.unit('current').values), [0.02, 0.05])
        status, result = self.typed('torque_zero', [1.0], ELBOW)  # it collects: it takes no values
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('takes no typed values', result.message)

    def test_nothing_is_typed_while_a_protocol_runs(self):
        self.new_subject()
        type(self).mode = SupervisorState.MODE_RUN
        time.sleep(0.3)
        status, result = self.typed('pulse_width', [0.0001, 0.0002])
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', result.message)
        self.assertFalse(self.unit('pulse_width').calibrated)
        type(self).mode = SupervisorState.MODE_STANDBY  # after the protocol: allowed
        time.sleep(0.3)
        self.assertEqual(
            self.typed('pulse_width', [0.0001, 0.0002])[0], GoalStatus.STATUS_SUCCEEDED
        )
