"""Every joint of the simulated robot goes to its own target."""

import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing.actions
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# In the order of position_controller.
JOINTS = [
    f'{side}_{joint}_sagittal' for side in ('right', 'left') for joint in ('hip', 'knee', 'ankle')
]


def generate_test_description():
    share = get_package_share_directory('horus_sim')
    launch = IncludeLaunchDescription(f'{share}/launch/exo.launch.py')
    return LaunchDescription([launch, launch_testing.actions.ReadyToTest()])


class TestExo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_exo', namespace='/devices/exo')
        cls.states = []
        cls.node.create_subscription(JointState, 'joint_states', cls.states.append, 50)
        cls.command = cls.node.create_publisher(
            Float64MultiArray, 'position_controller/commands', 10
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait(self, done, what, target=None, timeout=20.0):
        """Wait until done(), sending the target: a controller ignores it until it is active."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if target:
                self.command.publish(Float64MultiArray(data=[target[j] for j in JOINTS]))
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if done():
                return
        self.fail(f'{what}; last state: {self.states[-1:] or None}')

    def position(self, joint):
        last = self.states[-1]
        return last.position[last.name.index(joint)]

    def test_robot(self):
        self.wait(lambda: self.states, 'no joint states')
        self.assertEqual(set(self.states[-1].name), set(JOINTS))

        target = {joint: 0.05 * (i + 1) for i, joint in enumerate(JOINTS)}
        self.wait(
            lambda: all(abs(self.position(j) - t) < 1e-3 for j, t in target.items()),
            f'the joints did not reach {target}',
            target,
        )
