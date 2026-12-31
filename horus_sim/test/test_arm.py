"""The joint of the arm goes to its target."""

import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing.actions
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ELBOW = 'right_elbow_sagittal'


def generate_test_description():
    share = get_package_share_directory('horus_sim')
    launch = IncludeLaunchDescription(f'{share}/launch/arm.launch.py')
    return LaunchDescription([launch, launch_testing.actions.ReadyToTest()])


class TestArm(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_arm', namespace='/devices/arm')
        cls.states = []
        cls.node.create_subscription(JointState, 'joint_states', cls.states.append, 50)
        cls.command = cls.node.create_publisher(
            Float64MultiArray, 'position_controller/commands', 10
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_arm(self):
        """It has one joint, which follows its command and reports the offset of its sensor."""
        end = time.monotonic() + 20.0
        while time.monotonic() < end:
            # sent again and again: a controller ignores it until it is active
            self.command.publish(Float64MultiArray(data=[1.0]))
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.states and abs(self.states[-1].position[0] - 1.0) < 0.01:
                break
        else:
            self.fail(f'the elbow does not reach its target; last state: {self.states[-1:]}')
        last = self.states[-1]
        self.assertEqual(list(last.name), [ELBOW])
        self.assertAlmostEqual(last.effort[0], 0.9, delta=0.01)
