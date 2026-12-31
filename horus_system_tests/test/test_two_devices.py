"""Two devices in one setup: a protocol moves the devices that it names, and the others hold."""

import contextlib
import os
from pathlib import Path
import signal
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from horus_msgs.action import Calibrate, ExecuteBehavior
from horus_msgs.msg import EmergencyStop
from horus_msgs.srv import SetInputs

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import CLOSE, HOME, MODES, Command  # noqa: E402

DATA = Path(tempfile.mkdtemp()) / 'data'
ELBOW = 'right_elbow_sagittal'
CHANNEL = ('right_biceps_brachii', 'pulse_width')  # a command of the arm that is no joint
LEGS = '/devices/exo'
ARM = '/devices/arm'


def generate_test_description():
    return system.describe('two_devices', data_root=DATA)


class TestTwoDevices(system.SessionSystem):
    elbow = 0.0  # of the arm [rad]
    arm_heard = 0.0  # when its joint states came last [s]
    width = 0.0  # of the pulses of its stimulation channel [s]
    arm = ''  # what the safety controller of the arm says
    allowed = []  # each change of the mode, with the devices that may move in it

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.node.create_subscription(JointState, f'{ARM}/joint_states', cls.on_arm, 10)
        cls.node.create_subscription(
            DynamicJointState, f'{ARM}/dynamic_joint_states', cls.on_arm_values, 10
        )
        cls.behaviors = ActionClient(
            cls.node, ExecuteBehavior, f'{ARM}/generator_server/execute_behavior'
        )
        cls.arm_slider = ActionClient(
            cls.node, FollowJointTrajectory, f'{ARM}/generator_server/follow_joint_trajectory'
        )
        cls.arm_setter = cls.node.create_client(SetInputs, f'{ARM}/generator_server/set_inputs')

    @classmethod
    def on_arm(cls, msg):
        cls.elbow = msg.position[msg.name.index(ELBOW)]
        cls.arm_heard = time.monotonic()

    @classmethod
    def on_arm_values(cls, msg):
        index = list(msg.joint_names).index(CHANNEL[0])
        given = msg.interface_values[index]
        cls.width = given.values[list(given.interface_names).index(CHANNEL[1])]

    @classmethod
    def on_state(cls, msg):
        if msg.mode != cls.state.mode:
            cls.allowed.append((MODES[msg.mode], list(msg.may_move)))
        super().on_state(msg)

    @classmethod
    def on_diagnostics(cls, msg):
        super().on_diagnostics(msg)
        for status in msg.status:
            if status.name == f'{ARM}/safety_controller':
                cls.arm = status.message

    def setUp(self):
        """Both devices at home, in standby."""
        super().setUp()
        self.assertAlmostEqual(self.elbow, HOME, delta=CLOSE)
        self.allowed.clear()

    def start_protocol(self, protocol, devices):
        """Start a protocol, and check which devices it may move."""
        self.assertEqual(self.ask_start(protocol), '')
        self.wait_mode('RUN')
        self.assertEqual(list(self.state.may_move), devices)

    def move_elbow(self, angle, seconds=1):
        """Move the slider of the arm, and return the status and the reason of its end."""
        self.assertTrue(self.arm_slider.wait_for_server(10.0))
        point = JointTrajectoryPoint(positions=[angle])
        point.time_from_start.sec = seconds
        trajectory = JointTrajectory(joint_names=[ELBOW], points=[point])
        goal = self.arm_slider.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory))
        self.wait(goal.done, 'no answer')
        self.assertTrue(goal.result().accepted)
        return self.ended(goal.result().get_result_async())

    def ended(self, done):
        """Wait for the end of a movement, and return its status and the reason."""
        self.wait(done.done, 'no result')
        return done.result().status, done.result().result.error_string

    def calibrated(self, device, joint):
        """Press the button that zeroes the torque of a joint: the status and the reason."""
        button = ActionClient(self.node, Calibrate, f'{device}/calibration/calibrate')
        self.assertTrue(button.wait_for_server(10.0))
        sent = button.send_goal_async(Calibrate.Goal(calibration='torque_zero', unit=joint))
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted)
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        return done.result().status, done.result().result.message

    # -- Protocols ------------------------------------------------------------------------------

    def test_a_protocol_moves_only_the_devices_that_it_names(self):
        self.start_protocol('KeepWalking', ['exo'])
        self.wait(lambda: self.knee > 0.5, 'the legs do not walk')
        status, why = self.move_elbow(1.0)  # another program tries to move the arm
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('does not let it reach the device: it is idle', why)
        self.assertAlmostEqual(self.elbow, HOME, delta=CLOSE)
        self.assertEqual(self.arm, 'idle')
        self.assertEqual(self.mode, 'RUN')  # and the protocol of the legs goes on
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        self.assertEqual(list(self.state.may_move), [])
        at = self.knee

        self.start_protocol('KeepCurling', ['arm'])
        self.wait(lambda: self.elbow > 0.8, 'the arm does not curl')
        status, why = self.ended(self.move_knee(0.8, 1))
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('does not let it reach the device: it is idle', why)
        self.assertAlmostEqual(self.knee, at, delta=CLOSE)
        self.assertEqual(self.device, 'idle')
        self.assertEqual(self.mode, 'RUN')

    def test_a_protocol_that_names_both_moves_both(self):
        self.start_protocol('Both', ['arm', 'exo'])
        knees, elbows = [], []
        while self.mode == 'RUN':
            knees.append(self.knee)
            elbows.append(self.elbow)
            time.sleep(0.02)
            self.assertLess(len(knees), 1000, self.state)
        self.assertEqual(self.state.reason, 'Both is done')
        self.assertGreater(max(knees), 0.5)
        self.assertGreater(max(elbows), 0.8)

    def test_recovery_may_move_the_devices_of_its_own_tree(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'LegsFail'), '')
        self.wait(lambda: self.modes == ['RUN', 'RECOVERY', 'STANDBY'], 'no recovery', 20.0)
        self.assertEqual(
            self.allowed,
            [('RUN', ['exo']), ('RECOVERY', ['arm', 'exo']), ('STANDBY', [])],
        )
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)

    # -- The operator ---------------------------------------------------------------------------

    def test_a_protocol_by_hand_moves_only_its_device(self):
        self.assertEqual(self.move_elbow(1.0)[0], GoalStatus.STATUS_ABORTED)  # not in standby
        self.start_protocol('ManualArm', ['arm'])
        self.by_hand({f'{ELBOW}/position': 1.0}, client=self.arm_setter)
        self.wait(lambda: abs(self.elbow - 1.0) < CLOSE, 'the elbow does not follow')
        at = self.knee
        self.assertEqual(self.ended(self.move_knee(0.8, 1))[0], GoalStatus.STATUS_ABORTED)
        self.assertAlmostEqual(self.knee, at, delta=CLOSE)
        self.assertEqual(self.device, 'idle')

    def hold(self, width):
        """Hold the pulse width of the arm, as a program does: with the behavior by hand."""
        self.assertTrue(self.behaviors.wait_for_server(10.0))
        goal = ExecuteBehavior.Goal(behavior='manual', inputs=['/'.join(CHANNEL)], values=[width])
        sent = self.behaviors.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted)
        return sent.result().get_result_async()

    def test_a_value_set_by_hand_is_held_until_the_protocol_ends(self):
        self.start_protocol('ManualArm', ['arm'])
        self.by_hand({'/'.join(CHANNEL): 0.0002}, client=self.arm_setter)
        self.wait(lambda: abs(self.width - 0.0002) < 2e-6, 'the channel does not follow')
        time.sleep(1.0)
        self.assertAlmostEqual(self.width, 0.0002, delta=2e-6)  # it is held
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')  # the operator ends the protocol
        self.wait(lambda: self.width == 0.0, 'the channel still stimulates')

    def test_a_value_set_by_hand_moves_nothing_while_a_protocol_moves_the_other_device(self):
        self.start_protocol('KeepWalking', ['exo'])
        done = self.hold(0.0002)
        time.sleep(1.0)
        self.assertEqual(self.width, 0.0)
        self.assertEqual(self.arm, 'idle')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')  # which also gives the value up
        self.wait(done.done, 'the value is still asked for', 2.0)

    def test_the_emergency_stop_is_for_every_device(self):
        self.start_protocol('BothOn', ['arm', 'exo'])
        self.wait(lambda: self.knee > 0.5 and self.elbow > 0.5, 'they do not move')
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 4.0)
        self.assertEqual(list(self.state.may_move), [])
        time.sleep(0.3)
        knee, elbow = self.knee, self.elbow
        time.sleep(1.0)
        self.assertAlmostEqual(self.knee, knee, delta=CLOSE)
        self.assertAlmostEqual(self.elbow, elbow, delta=CLOSE)
        self.assertIn('stopped', self.device)
        self.assertIn('stopped', self.arm)
        self.reset()
        self.start_protocol('Both', ['arm', 'exo'])  # and both work again

    # -- A device switched off by the operator ---------------------------------------------------

    def test_a_device_switched_off_stops_nothing_and_comes_back_on(self):
        """The arm is switched off in standby: no fault, its protocols are refused, the legs walk.

        A reset leaves it off, and switched on it works again.
        """
        self.start_protocol('KeepWalking', ['exo'])
        self.assertEqual(
            self.ask(Command.COMMAND_SWITCH_OFF, device='arm'), 'not while a protocol runs'
        )
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        self.assertIn('no device', self.ask(Command.COMMAND_SWITCH_OFF, device='nothing'))

        self.assertEqual(self.ask(Command.COMMAND_SWITCH_OFF, device='arm'), '')
        self.wait(lambda: list(self.state.switched_off) == ['arm'], 'it is not listed as off')
        self.wait(lambda: time.monotonic() - self.arm_heard > 1.0, 'the arm is not off', 10.0)
        time.sleep(3.0)  # longer than the time after which a silent part counts as lost
        self.assertEqual(self.mode, 'STANDBY')
        self.assertEqual(list(self.state.faults), [])
        self.assertEqual(self.ask(Command.COMMAND_START, 'KeepCurling'), 'arm is switched off')
        # this one moves only the legs, but not when it fails
        self.assertIn('its recovery Recovery', self.ask(Command.COMMAND_START, 'Walk'))
        self.start_protocol('KeepWalking', ['exo'])  # the legs work without it
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')

        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 4.0)
        self.reset()
        # a reset does not switch it on
        self.assertEqual(list(self.state.switched_off), ['arm'])

        self.assertEqual(self.ask(Command.COMMAND_SWITCH_ON, device='arm'), '')
        self.wait(lambda: list(self.state.switched_off) == [], 'it does not come on', 15.0)
        self.assertEqual(self.mode, 'STANDBY')
        self.start_protocol('KeepCurling', ['arm'])
        self.wait(lambda: self.elbow > 0.8, 'the arm does not curl after it is on')

    def test_a_supervisor_that_starts_while_a_device_is_off_can_switch_it_on(self):
        self.assertEqual(self.ask(Command.COMMAND_SWITCH_OFF, device='arm'), '')
        self.wait(lambda: time.monotonic() - self.arm_heard > 1.0, 'the arm is not off', 10.0)
        before = self.state.started
        os.kill(system.process('supervisor'), signal.SIGKILL)
        self.wait(lambda: self.state.started != before, 'it does not start again', 15.0)
        self.wait_mode('STANDBY', 10.0)
        self.assertEqual(list(self.state.switched_off), ['arm'])  # the arm says it itself
        self.assertEqual(self.ask(Command.COMMAND_SWITCH_ON, device='arm'), '')
        self.wait(lambda: not self.state.switched_off, 'it does not come on', 15.0)
        self.start_protocol('KeepCurling', ['arm'])
        self.wait(lambda: self.elbow > 0.8, 'the arm does not curl after it is on')

    def test_z_the_driver_of_one_device_ends(self):
        """Last (by name): both devices stop, the trial is closed, and the legs still measure."""
        folder = self.start('BothOn')
        self.wait(lambda: self.knee > 0.5 and self.elbow > 0.5, 'they do not move')
        os.kill(self.driver('arm'), signal.SIGKILL)
        self.wait_mode('EMERGENCY_STOP', 5.0)
        why = 'arm: its program (ros2_control_node) ended: start the setup again'
        self.wait(lambda: why in '; '.join([self.state.reason, *self.state.faults]), 'no reason')
        self.assertIn('stopped', self.device)
        before = self.joints
        time.sleep(0.5)
        self.assertGreater(self.joints - before, 100)
        self.assertIn(why, self.ask(Command.COMMAND_RESET))
        self.assertEqual(self.mode, 'EMERGENCY_STOP')
        self.assertEqual(self.closed(folder)['outcome'], 'emergency_stop')

    def driver(self, device):
        """Give the pid of the program with the driver of a device."""
        for entry in Path('/proc').glob('[0-9]*'):
            with contextlib.suppress(OSError):
                words = (entry / 'cmdline').read_bytes().decode().split('\0')
                own = int((entry / 'stat').read_text().rsplit(')', 1)[1].split()[1]) == os.getpid()
                if own and 'ros2_control_node' in words[0] and f'__ns:=/devices/{device}' in words:
                    return int(entry.name)
        self.fail(f'{device} has no driver')

    # -- Calibration ----------------------------------------------------------------------------

    def test_no_device_is_calibrated_while_a_protocol_moves_only_the_other(self):
        self.assertEqual(self.select('T01', create=True), '')
        self.start_protocol('KeepWalking', ['exo'])
        time.sleep(0.3)  # the nodes that calibrate hear the supervisor on their own
        status, why = self.calibrated(LEGS, system.KNEE)
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', why)
        status, why = self.calibrated(ARM, ELBOW)  # the data of the trial stay as they were
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', why)
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait(lambda: self.mode == 'STANDBY', 'it does not stop')
        status, why = self.calibrated(ARM, ELBOW)
        self.assertEqual((status, why), (GoalStatus.STATUS_SUCCEEDED, ''))

    def test_a_limit_that_the_safety_controller_refuses_keeps_the_device_still(self):
        self.assertEqual(self.select('T02', create=True), '')
        node, unit = f'{ARM}/calibration', CHANNEL[0]
        type_it = ActionClient(self.node, Calibrate, f'{node}/calibrate')
        self.assertTrue(type_it.wait_for_server(10.0))

        def typed(maximum):
            goal = Calibrate.Goal(calibration=CHANNEL[1], unit=unit, values=[0.0, maximum])
            sent = type_it.send_goal_async(goal)
            self.wait(sent.done, 'no answer')
            done = sent.result().get_result_async()
            self.wait(done.done, 'it does not end')
            return done.result().status, done.result().result.message

        status, why = typed(1.0)  # one second: much more than the device can do
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('safety_controller does not take it', why)
        refused = f'{unit}/pulse_width is not applied: safety_controller does not take it'
        self.wait(
            lambda: refused in self.ask(Command.COMMAND_START, 'KeepCurling'), 'it starts', 2.0
        )
        self.start_protocol('KeepWalking', ['exo'])  # the other device has nothing to do with it
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        self.assertEqual(typed(0.0002)[0], GoalStatus.STATUS_SUCCEEDED)
        self.wait(
            lambda: self.ask(Command.COMMAND_START, 'KeepCurling') == '', 'it stays refused', 2.0
        )
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        self.wait(lambda: self.select('') == '', 'the trial is not closed', 5.0)
