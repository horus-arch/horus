"""Joints in torque next to joints in position. It needs gravity: hw:=mujoco."""

from pathlib import Path
import sys

from horus_msgs.msg import EmergencyStop

sys.path.insert(0, str(Path(__file__).parent))
import safety_robot  # noqa: E402
from safety_robot import KNEE, RUN, STANDBY  # noqa: E402

ANKLE = 'right_ankle_sagittal'
UP = 0.3  # the toes are up [rad]
DOWN = -0.4  # the foot hangs [rad]


def generate_test_description():
    return safety_robot.describe(Path(__file__).parent / 'ankles_in_torque.yaml')


class TestTorque(safety_robot.SafetyRobot):
    def torque(self, seconds, value, mode=RUN):
        self.play(seconds, mode, value, quantity='effort', joint=ANKLE)

    def lift(self):
        self.torque(2.0, 3.0)
        self.assertEqual(self.status.message, 'following the reference')
        self.assertAlmostEqual(self.effort[ANKLE], 3.0, delta=0.1)
        self.assertGreater(self.position[ANKLE], UP)

    def assert_free(self):
        """No torque: the foot falls, and the knee, in position, stays."""
        self.assertAlmostEqual(self.effort[ANKLE], 0.0, delta=0.01)
        self.assertLess(self.position[ANKLE], DOWN)
        self.assertAlmostEqual(self.position[KNEE], 0.0, delta=0.1)

    def test_end_of_a_behavior(self):
        self.lift()
        self.end()
        self.play(2.0, RUN)
        self.assertEqual(self.status.message, 'idle')
        self.assert_free()

    def test_emergency_stop(self):
        self.lift()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.torque(2.0, 3.0)  # the behavior does not know yet
        self.assertEqual(self.status.message, 'stopped: emergency stop')
        self.assert_free()

    def test_lost_reference(self):
        self.lift()
        self.play(2.0, RUN)
        self.assertEqual(self.status.message, 'stopped: the reference was lost')
        self.assert_free()

    def test_standby(self):
        self.torque(1.0, 3.0, mode=STANDBY)
        self.assert_free()

    def test_torque_limit(self):
        # The most that the ankle takes is 60 Nm. On a free foot that is too much: the ankle leaves
        # its range, or goes too fast, and the device stops.
        self.peak.clear()
        self.torque(0.5, 500.0)
        self.assertAlmostEqual(self.peak[ANKLE], 60.0, delta=0.5)
        stopped = f'^stopped: {ANKLE} (left its range|moved too fast)$'
        self.assertRegex(self.status.message, stopped)
        self.play(2.0, RUN)
        self.assert_free()

    def test_position_is_refused(self):
        self.play(1.0, RUN, 0.3, quantity='position', joint=ANKLE)
        self.assertEqual(self.status.message, 'idle')
        self.assert_free()
