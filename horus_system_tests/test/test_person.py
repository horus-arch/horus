"""The device on a simulated person, whose legs are bodies of their own: the setup `demo_sim`.

The device moves the person only through its straps, and the sensors on the person say what the
legs do. So this checks the whole way: actuators, straps, inertial sensors, calibration, joint
angles.
"""

from bisect import bisect_left
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from control_msgs.msg import DynamicJointState
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState

from horus_msgs.action import Calibrate

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import KNEE, Command  # noqa: E402

HIP = 'right_hip_sagittal'
SIDES, JOINTS = ('right', 'left'), ('hip', 'knee', 'ankle')
STRAIGHT = 0.01  # a joint counts as straight [rad]
LAG = 0.08  # farthest the leg of the person may be from the device, in soft straps [rad]
CELL = 'right_shank_load_cell'
DEVICE = '/devices/exo/calibration'


def generate_test_description():
    return system.describe('demo_sim')


def seconds(msg):
    """Give the time at which a message was measured [s]."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class TestPerson(system.System):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.device_at, cls.person_at = [], []  # when [s] and where [rad] each of them was
        cls.force = None  # of the strap, as the calibrated load cell gives it [N]
        cls.forces = []
        cls.node.create_subscription(JointState, '/human/joint_states', cls.on_angles, 10)
        cls.node.create_subscription(DynamicJointState, f'{DEVICE}/values', cls.on_values, 10)

    @classmethod
    def on_joints(cls, msg):
        super().on_joints(msg)
        cls.device_at.append((seconds(msg), dict(zip(msg.name, msg.position, strict=True))))

    @classmethod
    def on_angles(cls, msg):
        before = cls.person_at[-1][1] if cls.person_at else {}  # a message can have some of them
        now = dict(zip(msg.name, msg.position, strict=True))
        cls.person_at.append((seconds(msg), {**before, **now}))

    @classmethod
    def on_values(cls, msg):
        for name, values in zip(msg.joint_names, msg.interface_values, strict=True):
            if name == CELL:
                cls.force = values.values[0]
                cls.forces.append(cls.force)

    def calibrate(self, node, name):
        client = ActionClient(self.node, Calibrate, f'{node}/calibrate')
        self.assertTrue(client.wait_for_server(10.0))
        goal = client.send_goal_async(Calibrate.Goal(calibration=name))
        self.wait(goal.done, 'no answer')
        self.assertTrue(goal.result().accepted)
        result = goal.result().get_result_async()
        self.wait(result.done, f'{name} does not end', 20.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED, result.result())

    def stand_straight(self):
        """Bring every joint to zero, the pose of the calibration: at home the knees are bent."""
        joints = [f'{side}_{joint}_sagittal' for side in SIDES for joint in JOINTS]
        self.assertEqual(self.ask(Command.COMMAND_START, 'Manual'), '')
        self.by_hand({f'{joint}/position': 0.0 for joint in joints}, duration=1.0)
        self.wait(lambda: all(abs(self.position[joint]) < STRAIGHT for joint in joints), 'bent')
        time.sleep(0.5)
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')

    def test_the_person_moves_with_the_device_through_the_straps(self):
        self.stand_straight()
        self.calibrate('/human/imus', 'pose')
        self.calibrate(DEVICE, 'load_zero')  # until then the cell gives no force
        self.wait(lambda: self.person_at, 'the sensors on the person give no angles')
        self.assertEqual(self.ask(Command.COMMAND_START, 'Walk'), '')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.device_at.clear()
        self.person_at.clear()
        self.forces.clear()
        time.sleep(6.0)
        device_at, person_at = list(self.device_at), list(self.person_at)
        times = [at for at, _ in device_at]
        # each measurement of the person with the one of the device at that moment
        both = [
            (device_at[bisect_left(times, at)][1], angles)
            for at, angles in person_at
            if times[0] < at < times[-1]
        ]
        self.assertGreater(len(both), 300)
        for joint in (HIP, KNEE):
            person = [angles[joint] for _, angles in both]
            self.assertGreater(max(person) - min(person), 0.5)  # its leg swings
            worst = max(abs(device[joint] - angles[joint]) for device, angles in both)
            self.assertLess(worst, LAG)
            self.assertGreater(worst, 0.005)  # it is a leg of its own, not the one of the device
        # the strap pushes the shank forward and pulls it back [N]
        self.assertGreater(max(self.forces), 10.0)
        self.assertLess(min(self.forces), -10.0)
        self.assertEqual(self.mode, 'RUN')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')

    def test_the_load_cell_is_zeroed(self):
        time.sleep(1.0)  # at rest at home; what the strap carries then becomes its zero
        self.calibrate(DEVICE, 'load_zero')
        self.wait(lambda: self.force is not None and abs(self.force) < 0.5, 'it is not zero')
