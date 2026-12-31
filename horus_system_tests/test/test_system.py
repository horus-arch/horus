"""The whole system with the simulated robot. The test is the operator, and breaks things."""

import os
from pathlib import Path
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticStatus
from std_srvs.srv import Trigger

from horus_msgs.msg import EmergencyStop

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import CLOSE, HOME, KNEE, SENSOR, Command, State  # noqa: E402

# The demo checks every case. In MuJoCo and in torque only these run again: there a leg has weight.
WITH_WEIGHT = {
    'test_trial',
    'test_stop',
    'test_failed_protocol_recovers',
    'test_failed_protocol_without_recovery_holds',
    'test_failed_recovery_stops',
    'test_by_hand',
    'test_emergency_stop',
    'test_robot_freezes',
    'test_supervisor_dies',
    'test_generator_server_dies',
}


def generate_test_description():
    return system.describe()


class TestSystem(system.System):
    def setUp(self, test_args):
        if test_args['base'] != 'demo' and self._testMethodName not in WITH_WEIGHT:
            self.skipTest('the demo checks it')
        super().setUp()

    # -- Protocols ----------------------------------------------------------------------------

    def test_trial(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'Walk'), '')
        knees = []
        while self.mode != 'STANDBY' or len(knees) < 100:
            knees.append(self.knee)
            time.sleep(0.02)
            self.assertLess(len(knees), 2000, self.state)
        self.assertEqual(self.modes, ['RUN', 'STANDBY'])
        self.assertEqual(self.state.reason, 'Walk is done')
        self.assertGreater(max(knees), 0.9)
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)
        self.wait(lambda: self.device == 'idle', 'it is not idle', 1.0)

    def test_stop(self):
        self.walk()
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        time.sleep(0.3)
        self.assert_still()
        self.assertEqual(self.device, 'idle')
        self.walk()  # and it needs no reset

    def test_finish_ends_the_walk_and_the_protocol_goes_on(self):
        finish = self.node.create_client(Trigger, '/devices/exo/generator_server/finish')
        self.assertTrue(finish.wait_for_service(10.0))

        def asked():
            answer = finish.call_async(Trigger.Request())
            self.wait(answer.done, 'no answer')
            return answer.result().success, answer.result().message

        self.assertEqual(asked(), (False, 'no behavior runs'))
        self.assertEqual(self.ask(Command.COMMAND_START, 'Walk'), '')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(asked(), (True, 'it ends by itself'))
        self.wait(lambda: self.mode == 'STANDBY', 'the walk goes on', 9.0)  # it takes 10 s alone
        self.assertEqual(self.state.reason, 'Walk is done')
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)

    def test_failed_protocol_recovers(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'SitAndFail'), '')
        self.wait(lambda: self.modes == ['RUN', 'RECOVERY', 'STANDBY'], 'no recovery', 20.0)
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)

    def test_failed_protocol_without_recovery_holds(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'SitFailAndHold'), '')
        self.wait(lambda: self.modes == ['RUN', 'STANDBY'], 'it is not in standby', 20.0)
        self.assertEqual(self.state.cause, State.CAUSE_TREE_FAILED)
        self.assertIn('SitFailAndHold failed', self.state.reason)
        time.sleep(0.3)
        if not self.in_torque:
            self.assertGreater(self.knee, 0.5)  # it was sitting down
        self.assert_still()
        self.walk()  # and it needs no reset

    def test_failed_recovery_stops(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'SitAndFail'), '')
        self.wait_mode('RECOVERY', 10.0)
        before = self.knee
        self.wait(lambda: self.knee < before - 0.05, 'the recovery does not move')
        self.move_knee(0.5, 3)  # another program disturbs it
        self.assert_stopped('replaced by trajectory')

    def test_requests_that_are_refused(self):
        self.assertIn('no protocol', self.ask(Command.COMMAND_START, 'Fly'))
        self.assertIn('not possible', self.ask(Command.COMMAND_RESET))
        self.walk()
        self.assertIn('not possible', self.ask(Command.COMMAND_START, 'Home'))
        self.assertIn('no such command', self.ask(2))  # a number that no command has
        self.assertEqual(self.mode, 'RUN')

    # -- The operator -------------------------------------------------------------------------

    def test_by_hand(self):
        done = self.move_knee(0.8, 1)  # in standby nothing moves
        self.wait(done.done, 'no result')
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertLess(self.knee, HOME + CLOSE)

        self.assertEqual(self.ask(Command.COMMAND_START, 'Manual'), '')
        self.by_hand({f'{KNEE}/position': 0.8})
        self.wait(lambda: abs(self.knee - 0.8) < CLOSE, 'the knee does not follow')

        self.by_hand({f'{KNEE}/position': 0.1}, duration=5.0)
        time.sleep(1.5)
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')  # the movement ends where it is
        self.wait_mode('STANDBY')
        self.assertEqual(self.state.cause, State.CAUSE_STOP)
        self.assert_still()

    def test_emergency_stop(self):
        self.walk()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.assert_stopped('emergency stop')
        self.reset()
        # INIT ends by itself: nothing is missing
        self.assertEqual(self.modes[-2:], ['INIT', 'STANDBY'])
        self.assertEqual(self.state.cause, State.CAUSE_READY)
        self.assert_still()  # a reset moves nothing

    def test_lost_operator(self):
        """It stops. A reset without the page waits in INIT, as at the start, until it is back."""
        self.walk()
        type(self).page = False
        self.assert_stopped('the operator was lost')
        self.assertEqual(self.ask(Command.COMMAND_RESET), '')
        self.wait_mode('INIT')
        self.wait(
            lambda: 'the operator is not connected' in self.state.waiting,
            'it does not wait for the page',
            2.0,
        )
        self.assertIn('operator', self.ask(Command.COMMAND_START, 'Home'))
        type(self).page = True
        self.wait_mode('STANDBY')

    def test_the_operator_who_started_counts(self):
        """A second page that somebody forgot does not keep a protocol alive."""
        why = self.ask(Command.COMMAND_START, 'KeepWalking', requester='tablet')
        self.assertIn("'tablet' sends no heartbeat", why)
        type(self).other = 'tablet'
        self.wait(
            lambda: self.ask(Command.COMMAND_START, 'KeepWalking', requester='tablet') == '', 'no'
        )
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.state.requester, 'tablet')
        type(self).other = ''  # it is gone, and the other operator is still there
        self.assert_stopped('the operator was lost')
        self.reset()

    def test_a_button_that_is_still_pressed_refuses_a_reset(self):
        self.walk()
        type(self).pressed = True
        self.assert_stopped('the emergency stop was pressed (wall)')
        for _ in range(3):
            why = self.ask(Command.COMMAND_RESET)
            self.assertEqual(why, "the emergency stop 'wall' is still pressed")
            time.sleep(0.2)
        type(self).pressed = False
        self.button.publish(EmergencyStop(source='wall', pressed=False))
        self.reset()

    # -- What breaks --------------------------------------------------------------------------

    def test_critical_sensor(self):
        self.walk()
        type(self).sensor = DiagnosticStatus.ERROR
        self.assert_stopped(f'{SENSOR}: test')
        self.assertIn(SENSOR, self.ask(Command.COMMAND_RESET))  # as long as it is broken
        type(self).sensor = None
        time.sleep(2.5)
        self.assertIn('silent', self.ask(Command.COMMAND_RESET))
        type(self).sensor = DiagnosticStatus.WARN
        self.reset()
        self.assertIn(f'{SENSOR}: test', self.state.warnings)

    def test_robot_freezes(self):
        self.walk()
        robot = system.process('ros2_control_node')
        os.kill(robot, signal.SIGSTOP)
        try:
            self.assert_stopped('the robot does not publish joint_states')
            self.assertNotEqual(self.ask(Command.COMMAND_RESET), '')
        finally:
            os.kill(robot, signal.SIGCONT)
        self.reset()
        self.assert_still()

    def test_supervisor_dies(self):
        self.walk()
        os.kill(system.process('supervisor'), signal.SIGKILL)
        self.wait(lambda: 'supervisor was lost' in self.device, 'the robot does not stop', 2.0)
        time.sleep(0.3)
        self.assert_still(0.5)
        self.wait_mode('EMERGENCY_STOP', 15.0)  # the new one finds a robot that stopped
        self.reset()
        self.walk()

    def test_supervisor_dies_in_an_emergency_stop(self):
        """The one that starts again does not release the stop: only the operator does."""
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 4.0)
        time.sleep(0.5)
        before = self.state.started
        os.kill(system.process('supervisor'), signal.SIGKILL)
        self.wait(lambda: self.state.started != before, 'it does not start again', 15.0)
        self.wait_mode('EMERGENCY_STOP', 10.0)
        time.sleep(1.0)
        self.assertEqual(self.mode, 'EMERGENCY_STOP')
        self.assertIn('stopped: emergency stop', self.device)
        self.assertNotEqual(self.ask(Command.COMMAND_START, 'KeepWalking'), '')
        self.reset()
        self.walk()

    def test_generator_server_dies(self):
        """It stops the device. It is started again and brought up, and the operator resets."""
        self.walk()
        os.kill(system.process('generator_server'), signal.SIGKILL)
        self.assert_stopped('the reference was lost')
        time.sleep(5.0)  # it is started again after 1 s, and the lifecycle manager brings it up
        self.assertEqual(self.mode, 'EMERGENCY_STOP')  # nothing goes on by itself
        self.reset()
        self.walk()
