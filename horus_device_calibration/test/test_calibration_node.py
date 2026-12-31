"""The calibration node of a device, without a controller.

The test is the device, the operator, the session and the supervisor. The device has two joints
with a torque and a position, and a sensor that is tied to no joint.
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
from control_msgs.msg import DynamicJointState, InterfaceValue
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
import rosbag2_py

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState, SessionState, SupervisorState
from horus_msgs.srv import ListCalibrations, LoadCalibration

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
KNEE = 'right_knee_sagittal'
HIP = 'right_hip_sagittal'
THIGH = 'right_thigh_interaction'  # a sensor on a body segment, not a joint
# What each value reads without load: the torque of the joints [Nm], and of the sensor [Nm].
RAW = {(KNEE, 'effort'): -0.8, (HIP, 'effort'): 1.5, (THIGH, 'torque'): 0.7}
NODE = '/devices/test/calibration'


def generate_test_description():
    calibration = LifecycleNode(
        package='horus_device_calibration',
        executable='calibration',
        name='calibration',
        namespace='/devices/test',
        parameters=[
            {
                'calibrations': ['torque_zero', 'interaction_zero'],
                'torque_zero.type': 'horus_device_calibration/Zero',
                'torque_zero.interface': 'effort',  # of every name that has it
                'torque_zero.duration': 0.5,
                'interaction_zero.type': 'horus_device_calibration/Zero',
                'interaction_zero.interface': 'torque',
                'interaction_zero.names': [THIGH],
                'interaction_zero.duration': 0.5,
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    # A calibration that does not say which interface it handles: the node is refused at configure.
    broken = LifecycleNode(
        package='horus_device_calibration',
        executable='calibration',
        name='calibration',
        namespace='/devices/broken',
        parameters=[
            {
                'calibrations': ['torque_zero'],
                'torque_zero.type': 'horus_device_calibration/Zero',
                'data_root': str(DATA),
            }
        ],
        output='screen',
    )
    return LaunchDescription([calibration, broken, launch_testing.actions.ReadyToTest()])


class TestCalibrationNode(unittest.TestCase):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_calibration')
        cls.load = dict.fromkeys(RAW, 0.0)  # what acts on each value
        cls.noise = 0.0  # how much the raw values jump from one message to the next
        cls.sent = 0
        cls.value = {}  # by name and interface, of the last message of the node
        cls.messages = 0
        cls.state = CalibrationState()
        cls.report = DiagnosticStatus()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        topic = '/devices/test/dynamic_joint_states'
        cls.device = node.create_publisher(DynamicJointState, topic, 10)
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_subscription(DynamicJointState, f'{NODE}/values', cls.on_values, 10)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.calibrate = ActionClient(node, Calibrate, f'{NODE}/calibrate')
        cls.lister = node.create_client(ListCalibrations, f'{NODE}/list_calibrations')
        cls.loader = node.create_client(LoadCalibration, f'{NODE}/load_calibration')
        cls.switch = node.create_client(ChangeState, f'{NODE}/change_state')
        cls.mode = SupervisorState.MODE_STANDBY
        cls.moves = 'test'  # the device that the supervisor lets move, in a mode with motion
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
        cls.sent += 1
        jump = cls.noise if cls.sent % 2 else 0.0
        raw = {key: RAW[key] + cls.load[key] + jump for key in RAW}
        msg = DynamicJointState(joint_names=[KNEE, HIP, THIGH])
        joint = ['position', 'effort']
        msg.interface_values = [
            InterfaceValue(interface_names=joint, values=[0.3, raw[KNEE, 'effort']]),
            InterfaceValue(interface_names=joint, values=[0.1, raw[HIP, 'effort']]),
            InterfaceValue(interface_names=['torque'], values=[raw[THIGH, 'torque']]),
        ]
        msg.header.stamp = cls.node.get_clock().now().to_msg()
        cls.device.publish(msg)

    @classmethod
    def supervise(cls):
        """Be the supervisor: say the mode."""
        cls.supervisor.publish(SupervisorState(mode=cls.mode, may_move=[cls.moves]))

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

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == NODE:
                cls.report = status

    def setUp(self):
        type(self).mode = SupervisorState.MODE_STANDBY
        type(self).moves = 'test'
        type(self).noise = 0.0
        self.load.update(dict.fromkeys(RAW, 0.0))
        time.sleep(0.3)  # the node hears the mode ten times per second

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.value}; {self.report.message}; {self.state}')

    def select(self, subject):
        """Be the session: select a subject, and wait until the node follows."""
        self.session.publish(SessionState(subject=subject))
        self.wait(
            lambda: self.state.subject == subject and len(self.state.calibrations) == 3,
            f'the node does not follow subject {subject!r}',
            30.0,
        )

    def new_subject(self):
        """Select a subject that nobody has used yet."""
        type(self).count += 1
        subject = f'S{self.count:02d}'
        self.select(subject)
        return subject

    def calibrated(self, unit='', calibration='torque_zero'):
        """Press the button and wait for the end. Return how it ended, and the result."""
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration=calibration, unit=unit)
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted, 'the calibration was refused')
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        return done.result().status, done.result().result

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(10.0))
        done = client.call_async(request)
        self.wait(done.done, 'no answer')
        return done.result()

    def used(self, unit=KNEE, calibration='torque_zero'):
        """What the node says that a value uses: whether it is calibrated, and its file."""
        return next(
            (one.calibrated, one.file)
            for one in self.state.calibrations
            if (one.calibration, one.unit) == (calibration, unit)
        )

    def assert_value(self, expected, name=KNEE, interface='effort'):
        self.wait(
            lambda: abs(self.value.get((name, interface), 1e9) - expected) < 0.02,
            f'{name}/{interface} is not {expected}',
            3.0,
        )

    def assert_no_value(self, name=KNEE, interface='effort'):
        before = self.messages
        self.wait(lambda: self.messages > before + 2, 'the node does not publish')
        self.assertNotIn((name, interface), self.value)

    def test_each_calibration_has_the_values_of_its_interface_and_no_other(self):
        self.new_subject()
        units = sorted((one.calibration, one.unit) for one in self.state.calibrations)
        expected = [('interaction_zero', THIGH), ('torque_zero', HIP), ('torque_zero', KNEE)]
        self.assertEqual(units, expected)
        self.wait(lambda: self.report.message == '0 of 3 values calibrated', 'no report')

    def test_a_joint_is_zeroed_and_saved_and_the_others_are_not_touched(self):
        subject = self.new_subject()
        self.assert_no_value()  # not calibrated: there is no corrected value to give

        status, result = self.calibrated(KNEE)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(result.summary, f'{KNEE}: offset -0.800')
        self.assert_value(0.0)
        self.assertEqual(list(self.value), [(KNEE, 'effort')])  # no position, no other value
        file = DATA / result.files[0]
        folder = DATA / f'subjects/{subject}/calibrations{NODE}/torque_zero/{KNEE}'
        self.assertEqual(file.parent, folder)
        self.wait(lambda: self.used() == (True, result.files[0]), 'the node does not say the file')
        self.wait(lambda: self.report.message == '1 of 3 values calibrated', 'no report')

        self.load[KNEE, 'effort'] = 2.0  # a load: the corrected torque is the load alone
        self.assert_value(2.0)

    def test_a_sensor_that_is_no_joint_is_calibrated_by_its_name(self):
        self.new_subject()
        status, result = self.calibrated()  # every unit of the torques: the two joints
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assert_value(0.0, KNEE)
        self.assert_value(0.0, HIP)
        self.assertNotIn((THIGH, 'torque'), self.value)
        self.assertEqual(self.used(THIGH, 'interaction_zero'), (False, ''))

        status, result = self.calibrated(calibration='interaction_zero')
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(result.summary, f'{THIGH}: offset 0.700')
        self.assert_value(0.0, THIGH, 'torque')
        self.load[THIGH, 'torque'] = -1.2
        self.assert_value(-1.2, THIGH, 'torque')
        self.wait(lambda: self.report.message == '3 of 3 values calibrated', 'no report')

        before = self.used(THIGH, 'interaction_zero')
        type(self).noise = 1.0  # the sensor is loaded while it collects
        status, result = self.calibrated(calibration='interaction_zero')
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('not at rest', result.message)
        self.assertEqual(self.used(THIGH, 'interaction_zero'), before)

    def test_a_node_that_starts_again_and_another_subject(self):
        first = self.new_subject()
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)
        self.assert_value(0.0)

        for transition in (
            Transition.TRANSITION_DEACTIVATE,
            Transition.TRANSITION_CLEANUP,
            Transition.TRANSITION_CONFIGURE,
            Transition.TRANSITION_ACTIVATE,
        ):
            request = ChangeState.Request(transition=Transition(id=transition))
            self.assertTrue(self.call(self.switch, request).success)
        self.load[KNEE, 'effort'] = 1.0
        self.assert_value(1.0)  # with the saved offset, not with a new one

        self.new_subject()  # nothing of the subject before stays in use
        self.assert_no_value()
        self.assertEqual(self.used(), (False, ''))
        self.select(first)
        self.assert_value(1.0)

    def test_the_raw_data_of_the_collection_is_next_to_each_result(self):
        self.new_subject()
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        before = self.node.get_clock().now().nanoseconds
        status, result = self.calibrated()  # both joints
        after = self.node.get_clock().now().nanoseconds
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(len(result.files), 2)
        for file in result.files:
            raw = (DATA / file).with_suffix('.mcap')
            reader = rosbag2_py.SequentialReader()
            reader.open(
                rosbag2_py.StorageOptions(uri=str(raw), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''),
            )
            count = 0
            while reader.has_next():
                topic, data, stamp = reader.read_next()
                self.assertEqual(topic, '/devices/test/dynamic_joint_states')
                self.assertTrue(before < stamp < after)
                message = deserialize_message(data, DynamicJointState)
                self.assertEqual(message.joint_names, [KNEE, HIP, THIGH])  # as it arrived
                self.assertAlmostEqual(message.interface_values[0].values[1], RAW[KNEE, 'effort'])
                count += 1
            self.assertGreater(count, 10)
            folder = sorted(path.name for path in raw.parent.iterdir())
            self.assertEqual(folder, [raw.name, Path(file).name])  # and nothing half written

    def test_a_calibration_without_its_interface_is_refused(self):
        switch = self.node.create_client(ChangeState, '/devices/broken/calibration/change_state')
        configure = ChangeState.Request(transition=Transition(id=Transition.TRANSITION_CONFIGURE))
        self.assertFalse(self.call(switch, configure).success)

    def test_nothing_changes_while_a_protocol_runs(self):
        self.new_subject()
        self.assertEqual(self.calibrated(KNEE)[0], GoalStatus.STATUS_SUCCEEDED)
        older = self.used()[1]
        self.load[KNEE, 'effort'] = 0.5
        self.assertEqual(self.calibrated(KNEE)[0], GoalStatus.STATUS_SUCCEEDED)
        newer = self.used()[1]
        self.assertNotEqual(older, newer)
        self.load[KNEE, 'effort'] = 0.0
        self.assert_value(-0.5)

        use = LoadCalibration.Request(calibration='torque_zero', unit=KNEE, file=older)
        for mode in (SupervisorState.MODE_RUN, SupervisorState.MODE_RECOVERY):
            type(self).mode = mode
            time.sleep(0.3)
            status, result = self.calibrated(KNEE)
            self.assertEqual(status, GoalStatus.STATUS_ABORTED)
            self.assertIn('a protocol runs', result.message)
            self.assertIn('a protocol runs', self.call(self.loader, use).message)
            self.assertEqual(self.used()[1], newer)
        self.assert_value(-0.5)

        # a protocol that moves only another device: the same, the data of a trial must not change
        type(self).moves = 'other'
        time.sleep(0.3)
        self.assertEqual(self.calibrated(KNEE)[0], GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', self.call(self.loader, use).message)
        self.assertEqual(self.used()[1], newer)
        self.assert_value(-0.5)
        type(self).moves = 'test'

        # in standby, after the protocol, it is allowed again
        type(self).mode = SupervisorState.MODE_STANDBY
        time.sleep(0.3)
        self.assertEqual(self.call(self.loader, use).message, '')
        self.assert_value(0.0)
        asked = ListCalibrations.Request(calibration='torque_zero', unit=KNEE)
        listed = self.call(self.lister, asked)
        self.assertEqual((list(listed.files), listed.in_use), ([newer, older], older))

    def test_a_calibration_ends_when_a_protocol_starts(self):
        self.new_subject()
        self.assertEqual(self.calibrated(KNEE)[0], GoalStatus.STATUS_SUCCEEDED)
        before = self.used()

        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration='torque_zero', unit=KNEE, duration=5.0)
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        done = sent.result().get_result_async()
        time.sleep(0.5)  # it collects
        self.assertFalse(done.done())
        type(self).mode = SupervisorState.MODE_RUN  # a protocol starts meanwhile
        self.wait(done.done, 'the calibration goes on during the protocol', 2.0)
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', done.result().result.message)
        self.assertEqual(self.used(), before)
        self.assert_value(0.0)


@launch_testing.post_shutdown_test()
class TestAfterTheEnd(unittest.TestCase):
    def test_the_plugins_go_before_their_loader(self, proc_output):
        """Else class_loader cannot unload their library, and says so at every end of a node."""
        for line in proc_output:
            self.assertNotIn(b'will NOT be unloaded', line.text)
