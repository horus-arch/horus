"""The IMU node with sensors on two topics. The test is the operator, the session and the robot."""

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
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Quaternion, Vector3
from human_msgs.msg import InertialSensor, InertialSensorArray, Segment
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import rosbag2_py
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState, SessionState

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
SEGMENTS = ['pelvis', 'right_upper_leg', 'right_lower_leg', 'right_foot']
SHANK = 'right_lower_leg'
FOOT = 'left_foot'  # on the second topic
MORE = '/test/more'  # the second topic, which the test gives
JOINTS = '/test/joint_states'
GRAVITY = 9.81
# How each simulated sensor is strapped: roll, pitch, yaw [rad] on its segment, as a body model
STRAPPING = {
    'pelvis': (0.0, -1.5708, 0.0),
    'right_upper_leg': (1.5708, -1.5708, 0.0),
    'right_lower_leg': (3.1416, -1.5708, 0.0),
    'right_foot': (0.0, 0.0, 0.0),
}


def generate_test_description():
    sensors = LifecycleNode(
        package='horus_sim',
        executable='imus',
        name='imus',
        namespace='/sensors',
        # the last sensor is not on the body, and the one before is on a segment that has one
        parameters=[{'segments': [*SEGMENTS, SHANK, ''], 'joint_states': JOINTS}],
        autostart=True,
    )
    imus = LifecycleNode(
        package='horus_human',
        executable='imu',
        name='imus',
        namespace='/human',
        parameters=[
            {
                'sources': ['/sensors/imus/inertial', MORE],
                'calibrations': ['pose'],
                'pose.type': 'horus_human/ImuStaticPose',
                'pose.duration': 1.0,
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    # the frames of the body model that the calibration reads: one sensor on each segment
    frames = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                *('--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw)),
                *('--frame-id', f'human_{segment}', '--child-frame-id', f'imus_{segment}'),
            ],
        )
        for segment, (roll, pitch, yaw) in STRAPPING.items()
    ]
    frames.append(  # the sensor of the second topic, flat on the foot
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--frame-id', f'human_{FOOT}', '--child-frame-id', f'extra_{FOOT}'],
        )
    )
    return LaunchDescription([sensors, imus, *frames, launch_testing.actions.ReadyToTest()])


def pitch(sensor):
    """Angle of a sensor about the axis to the left [rad], when it is turned about nothing else."""
    q = sensor.orientation
    return 2.0 * math.atan2(q.y, q.w)


class TestImuNode(unittest.TestCase):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_imus')
        cls.raw = {}  # by segment, of the last message of the sensors
        cls.segments = {}  # by segment, of the last message of the node
        cls.messages = 0
        cls.state = CalibrationState()
        cls.joints = {}  # where the test holds the robot [rad]
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(InertialSensorArray, '/sensors/imus/inertial', cls.on_raw, 10)
        node.create_subscription(InertialSensorArray, '/human/imus/inertial', cls.on_segments, 10)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.robot = node.create_publisher(JointState, JOINTS, 10)
        cls.more = node.create_publisher(InertialSensorArray, MORE, 10)
        cls.more_on = True  # the second topic speaks
        cls.foot_on = True  # and has its sensor on the foot
        cls.foot_measures = True  # which gives numbers
        cls.foot_stamped = True  # and say when it measured
        cls.foot_heading = 0.0  # that it chose at its start [rad]
        cls.start_again = False  # the second topic: another driver, as after a restart
        cls.change = node.create_client(ChangeState, '/human/imus/change_state')
        cls.calibrate = ActionClient(node, Calibrate, '/human/imus/calibrate')
        node.create_timer(0.02, cls.move)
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
    def move(cls):
        """Be the robot: say where its joints are."""
        names = [f'right_{joint}_sagittal' for joint in cls.joints]
        cls.robot.publish(JointState(name=names, position=list(cls.joints.values())))
        if cls.start_again:
            cls.node.destroy_publisher(cls.more)
            cls.more = cls.node.create_publisher(InertialSensorArray, MORE, 10)
            cls.foot_heading += 1.0
            cls.start_again = False
        if cls.more_on:  # and a second topic, with a sensor on the left foot, and one on the shank
            stamp = cls.node.get_clock().now().to_msg()
            sensors = [
                InertialSensor(
                    header=Header(
                        stamp=stamp if cls.foot_stamped else Time(), frame_id=f'extra_{segment}'
                    ),
                    name=f'extra_{segment}',
                    segment=Segment(name=segment),
                    orientation=Quaternion(
                        z=math.sin(0.5 * cls.foot_heading),
                        w=math.cos(0.5 * cls.foot_heading) if cls.foot_measures else math.nan,
                    ),
                    linear_acceleration=Vector3(z=GRAVITY if cls.foot_measures else math.nan),
                )
                for segment in ((FOOT, SHANK) if cls.foot_on else (SHANK,))
            ]
            cls.more.publish(InertialSensorArray(header=Header(stamp=stamp), sensors=sensors))

    @classmethod
    def on_raw(cls, msg):
        cls.raw = {sensor.name: sensor for sensor in msg.sensors}

    @classmethod
    def on_segments(cls, msg):
        cls.segments = {sensor.segment.name: sensor for sensor in msg.sensors}
        cls.messages += 1

    @classmethod
    def on_state(cls, msg):
        if msg.node == '/human/imus':
            cls.state = msg

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {list(self.segments)}; {self.state}')

    def pose(self, hip=0.0, knee=0.0, ankle=0.0):
        """Hold the robot in a pose, and wait until the sensors show it."""
        type(self).joints = {'hip': hip, 'knee': knee, 'ankle': ankle}
        time.sleep(0.3)

    def new_subject(self):
        """Be the session: select a subject that nobody has used yet."""
        type(self).count += 1
        subject = f'S{self.count:02d}'
        self.session.publish(SessionState(subject=subject))
        self.wait(
            lambda: self.state.subject == subject and len(self.state.calibrations) == 5,
            f'the node does not follow subject {subject!r}',
            30.0,
        )
        return subject

    def calibrated(self, unit=''):
        """Press the button and wait for the end. Return how it ended, and the result."""
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        sent = self.calibrate.send_goal_async(Calibrate.Goal(calibration='pose', unit=unit))
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted, 'the calibration was refused')
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        return done.result().status, done.result().result

    def latest(self):
        """Wait for a new message of the node, and return its segments."""
        before = self.messages
        self.wait(lambda: self.messages > before + 2, 'the node does not publish')
        return self.segments

    def setUp(self):
        type(self).more_on = type(self).foot_on = type(self).foot_measures = True
        type(self).foot_stamped = True
        self.wait(lambda: self.messages > 0 and len(self.raw) == 6, 'no data', 30.0)
        self.pose()

    def test_only_sensors_on_the_body_are_units_and_one_for_each_segment(self):
        self.new_subject()
        self.assertEqual(
            sorted(one.unit for one in self.state.calibrations), sorted([*SEGMENTS, FOOT])
        )
        self.assertEqual(self.latest(), {})  # nothing is calibrated yet

    def test_after_the_pose_the_sensors_give_what_the_segments_do(self):
        subject = self.new_subject()
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(len(result.files), 5)
        folder = DATA / 'subjects' / subject / 'calibrations' / 'human' / 'imus' / 'pose'
        self.assertEqual(sorted(path.name for path in folder.iterdir()), sorted([*SEGMENTS, FOOT]))

        segments = self.latest()
        self.assertEqual(sorted(segments), sorted([*SEGMENTS, FOOT]))
        for sensor in segments.values():  # in the pose of the calibration every segment is at zero
            self.assertAlmostEqual(abs(sensor.orientation.w), 1.0, delta=1e-6)
            self.assertAlmostEqual(sensor.linear_acceleration.z, GRAVITY, delta=1e-4)

        self.pose(hip=0.2, knee=0.7, ankle=0.1)
        segments = self.latest()
        expected = {
            'pelvis': 0.0,
            'right_upper_leg': -0.2,
            SHANK: -0.2 + 0.7,
            'right_foot': -0.2 + 0.7 - 0.1,
        }
        for segment, angle in expected.items():
            sensor = segments[segment]
            self.assertAlmostEqual(pitch(sensor), angle, delta=1e-4, msg=segment)
            self.assertAlmostEqual(sensor.orientation.x, 0.0, delta=1e-4)  # the strapping is gone
            self.assertAlmostEqual(sensor.orientation.z, 0.0, delta=1e-4)  # and the heading
            self.assertAlmostEqual(
                sensor.linear_acceleration.x, -GRAVITY * math.sin(angle), delta=1e-3
            )
        # without the calibration the same sensor is turned about every axis
        raw = self.raw[SHANK].orientation
        self.assertGreater(abs(raw.x), 0.1)
        self.assertGreater(abs(raw.z), 0.1)

    def test_the_raw_data_of_both_topics_is_next_to_each_result(self):
        self.new_subject()
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(len(result.files), 5)
        for file in result.files:
            reader = rosbag2_py.SequentialReader()
            reader.open(
                rosbag2_py.StorageOptions(
                    uri=str((DATA / file).with_suffix('.mcap')), storage_id='mcap'
                ),
                rosbag2_py.ConverterOptions('', ''),
            )
            topics = []
            while reader.has_next():
                topics.append(reader.read_next()[0])
            self.assertEqual(set(topics), {'/sensors/imus/inertial', MORE})
            self.assertGreater(topics.count(MORE), 20)

    def test_a_sensor_without_a_time_gets_the_one_of_its_message(self):
        """Else nobody can see that it measured again."""
        self.new_subject()
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)
        type(self).foot_stamped = False
        time.sleep(0.2)
        before = self.latest()[FOOT].header
        after = self.latest()[FOOT].header
        self.assertGreater(before.stamp.sec, 0)
        self.assertNotEqual(before.stamp, after.stamp)
        self.assertEqual(after.frame_id, before.frame_id)

    def test_one_segment_can_be_calibrated_alone(self):
        self.new_subject()
        status, result = self.calibrated(unit=SHANK)
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(list(self.latest()), [SHANK])

    def test_a_person_who_moves_gets_no_calibration(self):
        self.new_subject()
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        sent = self.calibrate.send_goal_async(Calibrate.Goal(calibration='pose', unit=''))
        self.wait(sent.done, 'no answer')
        self.pose(knee=0.5)  # while it collects
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn('the sensor moved', done.result().result.message)
        self.assertEqual(done.result().result.files, [])
        self.assertEqual(self.latest(), {})  # also not the segments that stood still

    def test_a_sensor_that_stops_measuring_gets_no_calibration(self):
        self.new_subject()
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        sent = self.calibrate.send_goal_async(Calibrate.Goal(calibration='pose', unit=FOOT))
        self.wait(sent.done, 'no answer')
        time.sleep(0.1)  # a few good samples, and then only "not a number"
        type(self).foot_measures = False
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{FOOT}: no data for', done.result().result.message)

    def test_a_sensor_that_its_topic_lost_is_gone_at_once(self):
        """Its last data beside the new data of the others would be a pose that never was."""
        self.new_subject()
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.wait(lambda: FOOT in self.segments, 'the foot is not there')
        type(self).foot_on = False  # the other sensor of its topic goes on
        self.wait(lambda: FOOT not in self.segments, 'the old data of the foot stays', 0.2)
        self.assertEqual(sorted(self.latest()), sorted(SEGMENTS))
        type(self).foot_on = True
        self.wait(lambda: FOOT in self.segments, 'the foot does not come back', 1.0)

    def test_a_driver_that_starts_again_needs_a_new_pose(self):
        """Its sensors chose another heading: with the old pose the foot would be turned."""
        subject = self.new_subject()
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)
        self.wait(lambda: FOOT in self.segments, 'the foot is not there')

        def calibrated():
            return sorted(one.unit for one in self.state.calibrations if one.calibrated)

        type(self).start_again = True
        self.wait(lambda: calibrated() == sorted(SEGMENTS), 'the old pose still counts', 2.0)
        self.assertEqual(sorted(self.latest()), sorted(SEGMENTS))
        # also not when the subject is selected again: its file is of the start before
        self.new_subject()
        self.session.publish(SessionState(subject=subject))
        self.wait(lambda: self.state.subject == subject, 'the subject does not come back')
        self.wait(lambda: calibrated() == sorted(SEGMENTS), 'not the files of this start', 2.0)

        self.assertEqual(self.calibrated(unit=FOOT)[0], GoalStatus.STATUS_SUCCEEDED)
        self.wait(lambda: FOOT in self.segments, 'the foot does not come back')
        self.assertAlmostEqual(abs(self.segments[FOOT].orientation.w), 1.0, delta=1e-6)

        # the node itself starts again, and the sensors go on: every pose still counts
        for step in (
            Transition.TRANSITION_DEACTIVATE,
            Transition.TRANSITION_CLEANUP,
            Transition.TRANSITION_CONFIGURE,
            Transition.TRANSITION_ACTIVATE,
        ):
            change = ChangeState.Request(transition=Transition(id=step))
            done = self.change.call_async(change)
            self.wait(done.done, 'no answer')
            self.assertTrue(done.result().success)
        body = sorted([*SEGMENTS, FOOT])
        self.wait(lambda: calibrated() == body, 'the node lost the poses')
        self.wait(lambda: sorted(self.segments) == body, 'not every segment')

    def test_two_topics_give_one_body(self):
        self.new_subject()
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        body = sorted([*SEGMENTS, FOOT])
        # one topic can speak before the other has said anything since the calibration
        self.wait(lambda: sorted(self.segments) == body, 'not the segments of both topics', 5.0)
        before = self.messages
        seen = []
        while self.messages < before + 20:  # from then on every message has them all
            seen.append(sorted(self.segments))
            time.sleep(0.005)
        self.assertEqual([one for one in seen if one != body], [])
        # the shank is on both topics: the one that comes first in the list gives it
        self.assertEqual(self.segments[SHANK].name, SHANK)
        self.assertAlmostEqual(abs(self.segments[FOOT].orientation.w), 1.0, delta=1e-6)

        type(self).more_on = False  # the second topic is silent: its segment goes after a while
        self.wait(lambda: FOOT not in self.latest(), 'the old data of the foot stays', 5.0)
        self.assertEqual(sorted(self.latest()), sorted(SEGMENTS))
