"""The node that says where the body is, with the method that fixes the pelvis."""

import contextlib
import threading
import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from horus_human_description import body_builder as builder
from horus_human_description import body_model

SIDE = 0.8  # the body stands this far to the left of the frame that it is placed in [m]
FLOOR = -0.9  # and its floor is this far below that frame [m]


def generate_test_description():
    pose = LifecycleNode(
        package='horus_estimators',
        executable='body_pose',
        name='body_pose',
        namespace='/human',
        parameters=[
            {
                'method.type': 'horus_estimators/NoLevel',
                'method.parent_frame': 'world',
                'method.position': [0.0, SIDE, FLOOR],
            }
        ],
        autostart=True,
        output='screen',
    )
    return LaunchDescription([pose, launch_testing.actions.ReadyToTest()])


class TestBodyPose(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_body_pose')
        cls.placed = None  # the last pose of the pelvis: its frame, and where it is
        cls.status = DiagnosticStatus(level=b'\xff')
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.body = node.create_publisher(String, '/human/robot_description', latched)
        node.create_subscription(TFMessage, '/tf_static', cls.on_frames, latched)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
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
    def on_frames(cls, msg):
        for transform in msg.transforms:
            if transform.child_frame_id == 'human_pelvis':
                cls.placed = (transform.header.frame_id, transform.transform)

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/human/body_pose':
                cls.status = status

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(f'{what}; {self.status.message}; {self.placed}')

    def show(self, height, prefix='human_'):
        """Be the body model: publish the body of a person of this height. Return that body."""
        body = builder.build(height=height, mass=70.0)
        self.body.publish(String(data=body_model.urdf(body, prefix)))
        return body

    def wait_height(self, body):
        """Wait until the pelvis is where this body stands on the floor."""
        expected = FLOOR + body.pelvis_height
        self.wait(
            lambda: self.placed is not None
            and abs(self.placed[1].translation.z - expected) < 1e-4,
            f'the pelvis is not at {expected:.3f} m',
        )

    def test_the_pelvis_is_fixed_where_the_settings_say_at_standing_height(self):
        self.wait_height(self.show(1.70))
        frame, pose = self.placed
        self.assertEqual(frame, 'world')
        self.assertAlmostEqual(pose.translation.x, 0.0)
        self.assertAlmostEqual(pose.translation.y, SIDE)
        self.assertEqual(pose.rotation.w, 1.0)
        self.wait(lambda: self.status.level == DiagnosticStatus.OK, 'no report')
        self.assertIn('in world (horus_estimators/NoLevel)', self.status.message)

    def test_a_taller_body_stands_higher(self):
        small = self.show(1.55)
        self.wait_height(small)
        tall = self.show(1.95)
        self.wait_height(tall)
        self.assertGreater(tall.pelvis_height, small.pelvis_height + 0.2)

    def test_a_model_without_a_floor_has_no_place(self):
        self.wait_height(self.show(1.70))
        self.show(1.70, prefix='other_')  # its floor is not the one of this body
        self.wait(
            lambda: self.status.message == 'the place of the body is not known', 'it is not said'
        )
        self.assertEqual(self.status.level, DiagnosticStatus.WARN)
        self.wait_height(self.show(1.70))  # the next body is placed again
