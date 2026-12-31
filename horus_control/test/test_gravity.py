"""A controller above the safety controller carries the weight of a leg.

It needs gravity: hw:=mujoco.
"""

from pathlib import Path
import subprocess
import sys
import time

from control_msgs.msg import MultiDOFCommand
from controller_manager_msgs.srv import SwitchController
import rclpy

sys.path.insert(0, str(Path(__file__).parent))
import safety_robot  # noqa: E402
from safety_robot import RUN  # noqa: E402

CONFIG = Path(__file__).parent / 'gravity.yaml'
MANAGER = '/devices/exo/controller_manager'
HIP = 'left_hip_sagittal'
POSE = {HIP: 0.6, 'left_knee_sagittal': 0.6, 'left_ankle_sagittal': 0.1}  # the thigh forward [rad]
# A weak hold [Nm/rad, Nm s/rad]: if the weight is not carried, the hip stays 0.35 rad low (tried).
# The foot is light: with the numbers of the leg it shakes when this test is a little late.
STIFF = {HIP: 20.0, 'left_knee_sagittal': 20.0, 'left_ankle_sagittal': 5.0}
DAMP = {HIP: 8.0, 'left_knee_sagittal': 8.0, 'left_ankle_sagittal': 2.0}
CLOSE = 0.05  # [rad]


def generate_test_description():
    return safety_robot.describe(CONFIG)


class TestGravity(safety_robot.SafetyRobot):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        topic = 'gravity_compensation/reference'
        cls.extra = cls.node.create_publisher(MultiDOFCommand, topic, 10)
        cls.switch = cls.node.create_client(SwitchController, f'{MANAGER}/switch_controller')

    def push(self, seconds, torque):
        """Be the behavior: the right knee straight, and a torque on top of the left leg."""
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            names = list(reversed(POSE))  # by name, in any order
            self.extra.publish(MultiDOFCommand(dof_names=names, values=[torque(n) for n in names]))
            self.play(0.01, RUN, 0.0)

    def hold(self, joint):
        """Pull the joint to its place in POSE, weakly."""
        way = POSE[joint] - self.position[joint]
        return STIFF[joint] * way - DAMP[joint] * self.velocity[joint]

    def test_the_weight_of_the_leg_is_carried(self):
        command = ['ros2', 'run', 'controller_manager', 'spawner', 'gravity_compensation']
        command += ['-c', MANAGER, '--param-file', str(CONFIG)]
        subprocess.run(command, check=True, timeout=40, capture_output=True)

        # The weak hold brings the leg to the pose: the controller carries its weight.
        self.push(6.0, self.hold)
        self.assertEqual(self.status.message, 'following the reference')
        for joint, place in POSE.items():
            self.assertAlmostEqual(self.position[joint], place, delta=CLOSE, msg=joint)

        # Without a torque of its own the leg stays where it is.
        before = dict(self.position)
        self.push(2.0, lambda joint: 0.0)
        for joint in POSE:
            self.assertAlmostEqual(self.position[joint], before[joint], delta=CLOSE, msg=joint)

        # Without the controller, nothing carries the leg, and it falls.
        off = ['gravity_compensation']
        strict = SwitchController.Request.STRICT
        request = SwitchController.Request(deactivate_controllers=off, strictness=strict)
        future = self.switch.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.done() and future.result().ok)
        self.play(1.5, RUN, 0.0)
        self.assertLess(self.position[HIP], POSE[HIP] - 0.3)
