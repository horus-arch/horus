"""The hardware fails while the whole system runs, and the operator brings it back."""

import atexit
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.msg import State
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import CLOSE, Command  # noqa: E402

DEVICE_FAULT = 1.0  # the device reports a fault
LINK_LOST = 2.0  # the link to the device is lost
STAYS = 10.0  # added: the fault is still there at the first try to start again
REACTION = 1.0  # longest time from a failure to the emergency stop [s]
MANAGER = '/devices/exo/controller_manager'
FAULT = '/devices/exo/fault_broadcaster/device/fault'  # the fault number, on /diagnostics
STRAY = 'knee_assist'  # a stock controller above the safety controller that no behavior names


def generate_test_description():
    return system.describe('faults')


class TestFaults(system.System):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.controllers = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(
            ControllerManagerActivity,
            '/devices/exo/controller_manager/activity',
            cls.on_activity,
            latched,
        )
        cls.hardware = cls.node.create_client(
            SetHardwareComponentState,
            '/devices/exo/controller_manager/set_hardware_component_state',
        )
        cls.injector = cls.node.create_publisher(
            Float64MultiArray, '/devices/exo/fault_injector/commands', 10
        )
        cls.switch = cls.node.create_client(SwitchController, f'{MANAGER}/switch_controller')
        cls.fault = ''
        cls.node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_fault, 10)
        folder = Path(tempfile.mkdtemp())
        atexit.register(shutil.rmtree, folder, ignore_errors=True)
        config = folder / 'stray.yaml'
        config.write_text(f"""
/**/{STRAY}:
  ros__parameters:
    type: forward_command_controller/ForwardCommandController
    joints: [safety_controller/{system.KNEE}]
    interface_name: position
""")
        spawner = ['ros2', 'run', 'controller_manager', 'spawner', STRAY, '-c', MANAGER]
        subprocess.run([*spawner, '--inactive', '--param-file', config], check=True, timeout=60)

    @classmethod
    def on_fault(cls, msg):
        for status in msg.status:
            if status.name == FAULT:
                cls.fault = status.message

    @classmethod
    def on_activity(cls, msg):
        cls.controllers = {item.name: item.state.label for item in msg.controllers}

    def setUp(self):
        super().setUp()
        self.wait(
            lambda: self.controllers.get('fault_injector') == 'active', 'it cannot fail', 30.0
        )

    def fail_with(self, fault, state):
        """Make the hardware fail, and check that everything stops and says why."""
        self.injector.publish(Float64MultiArray(data=[fault]))
        self.assert_stopped_by_hardware(state)

    def assert_stopped_by_hardware(self, state):
        self.wait_mode('EMERGENCY_STOP', REACTION)
        reason = f"exo: the hardware 'exo' is {state}"
        self.wait(lambda: self.state.reason == reason, 'the reason is not the hardware', 2.0)
        self.assertNotEqual(self.ask(Command.COMMAND_START, 'Home'), '')

    def arriving(self, seconds=0.5):
        """How many messages with the joint positions arrive in this time."""
        before = self.joints
        time.sleep(seconds)
        return self.joints - before

    def reset_and_check(self):
        """One reset brings the device back. It moves nothing, and the device works as before."""
        before = self.knee  # the last position that arrived
        self.assertEqual(self.ask(Command.COMMAND_RESET), '')
        self.wait_mode('STANDBY')
        self.assertGreater(self.arriving(), 20)  # of about 250, also on a busy computer
        self.assertAlmostEqual(self.knee, before, delta=CLOSE)
        self.wait(lambda: self.device == 'idle', 'it is not idle', 2.0)
        self.assert_still()
        self.walk()

    def assert_refused(self):
        """A reset fails while the device still has its fault, and says so."""
        self.assertIn("the hardware 'exo' cannot be activated", self.ask(Command.COMMAND_RESET))
        self.wait(
            lambda: 'the reset failed' in self.state.reason, 'the reason is not the reset', 2.0
        )
        self.assertEqual(self.mode, 'EMERGENCY_STOP')

    def test_device_fault_while_it_walks(self):
        self.walk()
        self.fail_with(DEVICE_FAULT, 'inactive')
        self.assertGreater(self.arriving(), 20)  # the link works: the positions are still known
        # the operator reads which fault the device has, and the reset clears it
        self.wait(lambda: self.fault == 'fault 1', 'the fault number is not shown', 2.0)
        self.reset_and_check()
        self.wait(lambda: self.fault == 'no fault', 'the fault number is not cleared', 2.0)

    def test_lost_link_while_it_walks(self):
        self.walk()
        self.fail_with(LINK_LOST, 'unconfigured')
        self.assertEqual(self.arriving(), 0)
        self.reset_and_check()

    def test_lost_link_in_standby(self):
        self.fail_with(LINK_LOST, 'unconfigured')
        self.reset_and_check()

    def test_switched_off_by_hand(self):
        """Somebody stops the driver through the controller manager: no failure, but no device."""
        for target, label in (
            (State.PRIMARY_STATE_INACTIVE, 'inactive'),
            (State.PRIMARY_STATE_UNCONFIGURED, 'unconfigured'),
        ):
            with self.subTest(label):
                request = SetHardwareComponentState.Request(name='exo')
                request.target_state.id = target
                done = self.hardware.call_async(request)
                self.wait(done.done, 'no answer')
                self.assertTrue(done.result().ok)
                self.assert_stopped_by_hardware(label)
                self.reset_and_check()
                self.assertEqual(self.ask(Command.COMMAND_STOP), '')
                self.wait_mode('STANDBY')

    def test_device_fault_that_stays(self):
        self.fail_with(DEVICE_FAULT + STAYS, 'inactive')
        self.assert_refused()
        self.reset_and_check()  # the device is repaired by now

    def test_lost_link_that_stays(self):
        self.fail_with(LINK_LOST + STAYS, 'unconfigured')
        self.assert_refused()
        self.reset_and_check()

    def turn(self, on):
        """Switch the controller that no behavior names on or off, as somebody would by hand."""
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        if on:
            request.activate_controllers = [STRAY]
        else:
            request.deactivate_controllers = [STRAY]
        self.assertTrue(self.switch.wait_for_service(10.0))
        done = self.switch.call_async(request)
        self.wait(done.done, 'no answer')
        self.assertTrue(done.result().ok)
        state = 'active' if on else 'inactive'
        self.wait(lambda: self.controllers.get(STRAY) == state, 'it is not switched')

    def test_a_controller_that_no_behavior_names(self):
        """It is switched on during a walk: the walk ends, the recovery is refused, all stops."""
        self.walk()
        try:
            self.turn(True)
            self.wait_mode('EMERGENCY_STOP', 4.0)
            self.assertIn('RECOVERY', self.modes)
            self.assertIn(f'{STRAY} is active and writes into the safety', self.state.reason)
        finally:
            self.turn(False)
        self.reset()
        self.assertEqual(self.ask(Command.COMMAND_START, 'Home'), '')
        self.wait(lambda: self.state.reason == 'Home is done', 'Home does not run after it is off')
