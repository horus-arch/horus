"""The estimator of the joint angles. The test is the body model and the calibrated sensors."""

import contextlib
import math
import threading
import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Quaternion
from human_msgs.msg import InertialSensor, InertialSensorArray, Segment
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from horus_human_description import body_builder as builder
from horus_human_description import body_model, skeleton

LEG = ['pelvis', 'right_upper_leg', 'right_lower_leg', 'right_foot']
AXIS = (0.36, -0.48, 0.8)  # of length one
TURNED = body_model.about(AXIS, 1.1)  # the person does not look along the axes of the sensors


def generate_test_description():
    estimator = LifecycleNode(
        package='horus_estimators',
        executable='joint_angles',
        name='joint_angles',
        namespace='/human',
        parameters=[{'source': '/human/imus/inertial'}],
        autostart=True,
        output='screen',
    )
    return LaunchDescription([estimator, launch_testing.actions.ReadyToTest()])


def quaternion(rotation):
    """Give a rotation, as three rows, as a quaternion message."""
    w = math.sqrt(max(0.0, 1.0 + rotation[0][0] + rotation[1][1] + rotation[2][2])) / 2.0
    x = math.sqrt(max(0.0, 1.0 + rotation[0][0] - rotation[1][1] - rotation[2][2])) / 2.0
    y = math.sqrt(max(0.0, 1.0 - rotation[0][0] + rotation[1][1] - rotation[2][2])) / 2.0
    z = math.sqrt(max(0.0, 1.0 - rotation[0][0] - rotation[1][1] + rotation[2][2])) / 2.0
    x = math.copysign(x, rotation[2][1] - rotation[1][2])
    y = math.copysign(y, rotation[0][2] - rotation[2][0])
    z = math.copysign(z, rotation[1][0] - rotation[0][1])
    return Quaternion(x=x, y=y, z=z, w=w)


def orientations(angles, base=body_model.IDENTITY):
    """Give the orientation of every segment of a body whose joints are at these angles."""
    found = {}
    for name, (parent, joint, _kind, _side) in skeleton.segments().items():
        rotation = base if parent is None else found[parent]
        for plane in skeleton.PLANES if parent is not None else ():
            turn = body_model.about(
                skeleton.axis(joint, plane), angles.get(f'{joint}_{plane}', 0.0)
            )
            rotation = body_model.product(rotation, turn)
        found[name] = rotation
    return found


class TestJointAngles(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_joint_angles')
        cls.measured = JointState()
        cls.messages = []  # every message of the node
        cls.status = ''
        # What the sensors say now, and how much later than the others a segment was measured [s].
        cls.sensors = InertialSensorArray(), {}
        cls.ticks = 0
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.body = node.create_publisher(String, '/human/robot_description', latched)
        cls.body.publish(String(data=body_model.urdf(builder.build(height=1.75, mass=70.0))))
        cls.inertial = node.create_publisher(InertialSensorArray, '/human/imus/inertial', 10)
        node.create_subscription(JointState, '/human/joint_states', cls.on_angles, 100)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        node.create_timer(0.02, cls.measure)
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
        """Be the sensors: every one of them measures again, and all come in one message."""
        cls.ticks += 1
        msg, later = cls.sensors
        for sensor in msg.sensors:
            seconds = 100.0 + 0.02 * cls.ticks + later.get(sensor.segment.name, 0.0)
            sensor.header.stamp = Time(seconds=seconds).to_msg()
        if msg.sensors:
            cls.inertial.publish(msg)

    @classmethod
    def on_angles(cls, msg):
        cls.measured = msg
        cls.messages.append(msg)

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/human/joint_angles':
                cls.status = status.message

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        got = dict(zip(self.measured.name, self.measured.position, strict=False))
        self.fail(f'{what}; {self.status}; {got}')

    def move(self, angles, segments, base=body_model.IDENTITY, times=None):
        """Be the sensors: the body is in this pose, and these segments have a sensor.

        `times` says how much later than the others a segment was measured [s].
        """
        found = orientations(angles, base)
        msg = InertialSensorArray()
        for name in segments:
            orientation = quaternion(found[name])
            msg.sensors.append(InertialSensor(segment=Segment(name=name), orientation=orientation))
        type(self).sensors = msg, times or {}

    def assert_measured(self, expected):
        """Wait until the measured angles are these, and no others are given."""

        def same():
            got = dict(zip(self.measured.name, self.measured.position, strict=True))
            return sorted(got) == sorted(expected) and all(
                abs(got[name] - expected[name]) < 1e-6 for name in expected
            )

        self.wait(same, f'the measured angles are not {expected}')

    def joint(self, name, **angles):
        """Give the three angles of a joint, zero for a plane that is not named."""
        return {f'{name}_{plane}': angles.get(plane, 0.0) for plane in skeleton.PLANES}

    def test_the_angles_of_a_pose_are_found_and_only_measured_joints_are_given(self):
        pose = {
            'right_hip_sagittal': 0.5,
            'right_hip_frontal': 0.1,
            'right_knee_sagittal': 0.9,
            'right_ankle_transverse': -0.2,
            'left_knee_sagittal': 0.7,  # no sensor there: it is not seen
        }
        self.move(pose, LEG)
        expected = {
            **self.joint('right_hip', sagittal=0.5, frontal=0.1),
            **self.joint('right_knee', sagittal=0.9),
            **self.joint('right_ankle', transverse=-0.2),
        }
        self.assert_measured(expected)
        self.wait(lambda: '3 of 22 joints measured' in self.status, 'no report')

    def test_the_direction_in_which_the_person_looks_does_not_matter(self):
        pose = {'left_hip_sagittal': 0.4, 'left_hip_frontal': 0.2, 'left_knee_sagittal': 1.1}
        self.move(pose, ['pelvis', 'left_upper_leg', 'left_lower_leg'], TURNED)
        self.assert_measured(
            {
                **self.joint('left_hip', sagittal=0.4, frontal=0.2),
                **self.joint('left_knee', sagittal=1.1),
            }
        )

    def test_a_joint_needs_a_sensor_on_both_of_its_segments(self):
        pose = {'right_hip_sagittal': 0.3, 'right_knee_sagittal': 0.6}
        self.move(pose, ['pelvis', 'right_upper_leg', 'right_foot'])  # none on the lower leg
        self.assert_measured(self.joint('right_hip', sagittal=0.3))
        self.wait(lambda: '1 of 22 joints measured' in self.status, 'no report')

    def test_two_segments_of_different_moments_give_no_angle(self):
        """The leg went on in between: their difference is an angle that the knee never had."""
        pose = {'right_hip_sagittal': 0.3, 'right_knee_sagittal': 0.6, 'right_ankle_sagittal': 0.1}
        self.move(pose, LEG)
        every = {
            **self.joint('right_hip', sagittal=0.3),
            **self.joint('right_knee', sagittal=0.6),
            **self.joint('right_ankle', sagittal=0.1),
        }
        self.assert_measured(every)
        self.move(pose, LEG, times={'pelvis': -0.2, 'right_foot': 0.2})  # older, and newer
        self.assert_measured(self.joint('right_knee', sagittal=0.6))
        self.move(pose, LEG, times={'pelvis': -0.05})  # two topics never have the same time
        self.assert_measured(every)

    def test_with_two_sources_each_measurement_is_given_once(self):
        """The foot has a sensor of another source, which is slower.

        The node of the sensors gives the whole body at every message of either source, so a
        message of one repeats what the other said last.
        """
        type(self).sensors = InertialSensorArray(), {}  # the test itself is the sensors
        time.sleep(0.2)
        self.messages.clear()
        body = {}
        statuses = set()

        def measure(segments, angles, seconds):
            found = orientations(angles)
            for name in segments:
                orientation = quaternion(found[name])
                body[name] = InertialSensor(segment=Segment(name=name), orientation=orientation)
                body[name].header.stamp = Time(seconds=seconds).to_msg()
            self.inertial.publish(InertialSensorArray(sensors=list(body.values())))
            time.sleep(0.01)

        rounds = 200  # about 3 s
        for i in range(rounds):
            angles = {'right_knee_sagittal': 0.005 * i, 'right_ankle_sagittal': 0.0}
            measure(LEG[:-1], angles, 500.0 + 0.02 * i)
            if i % 2 == 0:
                measure(LEG[-1:], angles, 500.005 + 0.02 * i)
            if i > 0.6 * rounds:  # it counts what it gave in the last second
                statuses.add(self.status)
        time.sleep(0.2)

        messages = [dict(zip(m.name, m.position, strict=True)) for m in self.messages]
        self.assertTrue(all(messages), 'a message without a joint')
        knee = [round(m['right_knee_sagittal'], 6) for m in messages if 'right_knee_sagittal' in m]
        ankle = [m['right_ankle_sagittal'] for m in messages if 'right_ankle_sagittal' in m]
        self.assertEqual(knee, sorted(set(knee)), 'an angle of the knee is given twice')
        self.assertGreater(len(knee), 0.8 * rounds)
        self.assertLessEqual(len(ankle), rounds / 2)  # as often as the slower source
        self.assertGreater(len(ankle), 0.4 * rounds)
        self.assertTrue(all(abs(angle) < 1e-6 for angle in ankle), ankle)  # of one moment
        stamps = [Time.from_msg(m.header.stamp).nanoseconds for m in self.messages]
        self.assertEqual(stamps, sorted(set(stamps)))
        self.assertEqual(statuses, {'3 of 22 joints measured'})  # it does not jump

    def test_the_trunk_and_the_arms_work_the_same_way(self):
        pose = {
            'l5_s1_sagittal': 0.2,
            't9_t8_transverse': 0.3,
            'right_shoulder_frontal': 0.8,
            'right_elbow_sagittal': 1.0,
        }
        segments = ['pelvis', 'l5', 't12', 't8']
        segments += ['right_shoulder', 'right_upper_arm', 'right_forearm']
        self.move(pose, segments)
        self.assert_measured(
            {
                **self.joint('l5_s1', sagittal=0.2),
                **self.joint('t9_t8', transverse=0.3),
                **self.joint('right_clavicle'),
                **self.joint('right_shoulder', frontal=0.8),
                **self.joint('right_elbow', sagittal=1.0),
            }
        )


@launch_testing.post_shutdown_test()
class TestTheEnd(unittest.TestCase):
    def test_it_ends_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
