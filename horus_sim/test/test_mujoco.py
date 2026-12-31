"""With physics, the legs hold a position against gravity and fall when the torque is zero."""

import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import SwitchController
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing.actions
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# The order of the controllers is hip, knee and ankle, right and then left.
RIGHT_LEG_UP = [0.8, 1.0, 0.1, 0.0, 0.2, 0.0]


def generate_test_description():
    share = get_package_share_directory('horus_sim')
    launch = IncludeLaunchDescription(
        f'{share}/launch/exo.launch.py',
        launch_arguments={'hw': 'mujoco', 'headless': 'true'}.items(),
    )
    return LaunchDescription([launch, launch_testing.actions.ReadyToTest()])


class TestMujoco(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_mujoco', namespace='/devices/exo')
        cls.position = {}
        cls.node.create_subscription(
            JointState,
            'joint_states',
            lambda m: cls.position.update(zip(m.name, m.position, strict=True)),
            10,
        )
        cls.command = cls.node.create_publisher(
            Float64MultiArray, 'position_controller/commands', 10
        )
        cls.switch = cls.node.create_client(
            SwitchController, 'controller_manager/switch_controller'
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait(self, done, what, target=None, timeout=30.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if target:
                self.command.publish(Float64MultiArray(data=target))
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if done():
                return
        self.fail(f'{what}; last position: {self.position}')

    def right_leg_is_up(self):
        return (
            abs(self.position.get('right_hip_sagittal', 0.0) - RIGHT_LEG_UP[0]) < 0.05
            and abs(self.position.get('right_knee_sagittal', 0.0) - RIGHT_LEG_UP[1]) < 0.05
        )

    def test_hold_and_fall(self):
        self.wait(self.right_leg_is_up, 'the leg did not go up', RIGHT_LEG_UP)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(self.right_leg_is_up(), f'the leg did not stay up: {self.position}')

        self.assertTrue(self.switch.wait_for_service(10.0))
        request = SwitchController.Request(
            deactivate_controllers=['position_controller'],
            activate_controllers=['effort_controller'],
            strictness=SwitchController.Request.STRICT,
        )
        future = self.switch.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.result() and future.result().ok, 'no switch to torque')
        self.wait(
            lambda: abs(self.position['right_hip_sagittal']) < 0.3
            and self.position['right_knee_sagittal'] < 0.3,
            'the leg did not fall with zero torque',
        )
