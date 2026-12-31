"""The actuators of a device are off at the start: it measures, and moves when they are on."""

from pathlib import Path
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

from horus_msgs.action import Calibrate
from horus_msgs.msg import DeviceState, EmergencyStop

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import CLOSE, HOME, Command  # noqa: E402

DATA = Path(tempfile.mkdtemp()) / 'data'
OFF = 'exo: the actuators are off'
AFTER = 2.0  # seconds from a stop until they go off (actuators_off.yaml)


def generate_test_description():
    return system.describe('actuators_off', data_root=DATA)


class TestActuators(system.System):
    said = ''  # by the generator server, why the device is as it is
    first = None  # which devices had their actuators off when it was first ready

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.node.create_subscription(
            DeviceState, '/devices/exo/generator_server/state', cls.on_said, 10
        )

    @classmethod
    def on_said(cls, msg):
        cls.said = msg.reason

    def setUp(self):
        """Bring it to standby with the actuators off."""
        self.wait(lambda: self.mode not in (None, 'INIT'), 'it did not start', 40.0)
        self.wait(lambda: self.state.operator_connected, 'no operator')
        if self.first is None:
            type(self).first = (
                self.mode,
                list(self.state.actuators_off),
                list(self.state.warnings),
            )
        if self.mode == 'EMERGENCY_STOP':
            self.reset()
        self.wait(lambda: 'just' not in self.actuators(on=False), 'not yet', 5.0)
        self.wait(lambda: list(self.state.actuators_off) == ['exo'], 'they do not go off')
        self.modes.clear()

    def actuators(self, on):
        """Press the button of the actuators. Return why it was refused, or nothing."""
        command = Command.COMMAND_ACTUATORS_ON if on else Command.COMMAND_ACTUATORS_OFF
        return self.ask(command, device='exo')

    def switched_on(self):
        self.assertEqual(self.actuators(on=True), '')
        self.wait(lambda: not self.state.actuators_off, 'the actuators do not come on')

    def measures(self):
        """Whether the joint positions still arrive."""
        before = self.joints
        time.sleep(0.5)
        return self.joints - before > 100

    def test_it_starts_with_the_actuators_off_and_measures(self):
        self.assertEqual(self.first[:2], ('STANDBY', ['exo']))  # nothing waited for them
        self.assertTrue(self.measures())
        self.assertEqual(self.ask(Command.COMMAND_START, 'Home'), OFF)
        self.assertEqual(self.said, 'the actuators are off')
        # it is calibrated like this: nothing can move
        zero = ActionClient(self.node, Calibrate, '/devices/exo/calibration/calibrate')
        self.assertTrue(zero.wait_for_server(10.0))
        sent = zero.send_goal_async(Calibrate.Goal(calibration='torque_zero'))
        self.wait(sent.done, 'no answer')
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_SUCCEEDED, done.result().result)

    def test_nothing_moves_when_they_come_on_and_then_it_works(self):
        before = self.knee
        self.switched_on()
        time.sleep(0.5)
        self.assertAlmostEqual(self.knee, before, delta=1e-3)
        self.assertEqual(self.modes, [])
        self.assertEqual(self.ask(Command.COMMAND_START, 'Home'), '')
        self.wait(lambda: self.state.reason == 'Home is done', 'it does not go home')
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)
        self.walk()
        self.assertEqual(self.actuators(on=False), 'not while a protocol runs')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        time.sleep(AFTER + 1.0)
        self.assertEqual(list(self.state.actuators_off), [])  # that was no stop of the device
        self.assertEqual(self.actuators(on=False), '')
        self.wait(lambda: list(self.state.actuators_off) == ['exo'], 'they do not go off')
        self.assertEqual(self.mode, 'STANDBY')
        self.assertTrue(self.measures())

    def test_a_while_after_a_stop_they_go_off_and_a_reset_leaves_them_off(self):
        self.switched_on()
        self.walk()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 4.0)
        since = time.monotonic()
        self.wait(lambda: list(self.state.actuators_off) == ['exo'], 'they stay on', AFTER + 2.0)
        self.assertGreater(time.monotonic() - since, AFTER - 0.5)
        self.assertEqual(self.said, 'the actuators went off 2.0 s after the stop')
        self.assertTrue(self.measures())
        self.reset()
        self.assertEqual(list(self.state.actuators_off), ['exo'])
        self.assertEqual(self.ask(Command.COMMAND_START, 'Home'), OFF)
        self.switched_on()
        self.walk()
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')

    def test_a_reset_soon_after_a_stop_keeps_them_on(self):
        self.switched_on()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 4.0)
        self.reset()
        time.sleep(AFTER + 1.0)
        self.assertEqual(list(self.state.actuators_off), [])
