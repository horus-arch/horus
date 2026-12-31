"""The rules of the safety controller on a moving robot, with every joint in position."""

from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, SwitchController
from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray

from horus_msgs.msg import EmergencyStop, SafetyState, SupervisorState

sys.path.insert(0, str(Path(__file__).parent))
import safety_robot  # noqa: E402
from safety_robot import CLOSE, EMERGENCY_STOP, KNEE, RUN, STANDBY  # noqa: E402

SPEED = 0.5  # of the knee, when it moves [rad/s]
MANAGER = '/devices/exo/controller_manager'
# Loopback checks every case. In MuJoCo only these run again: gravity can change them.
IN_PHYSICS = {
    'test_end_of_a_behavior_keeps_the_pose',
    'test_emergency_stop',
    'test_a_new_limit_of_the_subject_brings_the_knee_back_slowly',
    'test_stop_in_the_middle_of_a_jump',
    'test_limits',
    'test_y_controller_above_that_fails',
    'test_z_controller_above',
}


def generate_test_description():
    config = Path(get_package_share_directory('horus_sim')) / 'config'
    return safety_robot.describe(config / 'safety_controller.yaml')


class TestSafetyController(safety_robot.SafetyRobot):
    def setUp(self, test_args):
        if test_args.get('hw') == 'mujoco' and self._testMethodName not in IN_PHYSICS:
            self.skipTest('loopback checks it')
        super().setUp()

    def bend(self):
        """Start to bend the knee, and return while it moves."""
        self.play(1.0, RUN, lambda t: SPEED * t)
        self.assertEqual(self.status.message, 'following the reference')
        self.assertAlmostEqual(self.knee, SPEED, delta=CLOSE)

    def assert_stopped(self, why):
        self.assertEqual(self.status.message, f'stopped: {why}')
        self.assertEqual(self.status.level, DiagnosticStatus.ERROR)
        self.assert_stays(1.0, RUN, 1.5)  # a new reference does not move it
        self.assertLess(self.knee, 1.0)
        self.end()
        self.play(0.2, EMERGENCY_STOP)
        self.assertEqual(self.status.level, DiagnosticStatus.WARN)
        self.play(0.2, STANDBY)  # the reset
        self.assertEqual(self.status.message, 'idle')
        self.play(1.5, RUN, 0.2)  # and it works again
        self.assertAlmostEqual(self.knee, 0.2, delta=CLOSE)

    def test_standby_does_not_move(self):
        self.assert_stays(1.0, STANDBY, 1.0)
        self.assertEqual(self.status.message, 'idle')
        self.assert_stays(1.0, RUN, 1.0)  # it was left behind: the mode does not start it

    def test_another_device_may_move_and_this_one_is_idle(self):
        self.assert_stays(1.0, RUN, 1.0, moves='other')
        self.assertEqual(self.status.message, 'idle')
        self.end()
        self.play(0.2, RUN)  # the supervisor lists it now
        self.play(1.0, RUN, 0.8)  # a new behavior moves it, without a reset
        self.assertAlmostEqual(self.knee, 0.8, delta=CLOSE)
        self.assert_stays(1.0, RUN, 0.2, moves='other')  # taken off the list while it moves
        self.assertEqual(self.status.message, 'idle')

    def test_end_of_a_behavior_keeps_the_pose(self):
        self.bend()
        self.end()
        self.assert_stays(1.0, RUN)
        self.assertEqual(self.status.message, 'idle')
        self.assertEqual(self.status.level, DiagnosticStatus.OK)
        self.play(1.0, RUN, 0.8)  # the next behavior needs no reset
        self.assertAlmostEqual(self.knee, 0.8, delta=CLOSE)

    def test_lost_reference(self):
        self.bend()
        self.assert_stays(1.0, RUN)
        self.assert_stopped('the reference was lost')

    def test_lost_supervisor(self):
        self.bend()
        self.play(1.0, None, SPEED)
        self.assert_stopped('the supervisor was lost')

    def test_emergency_stop(self):
        self.bend()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.assert_stays(0.5, RUN, 1.5)
        self.assert_stopped('emergency stop')

    def switch(self, on):
        """Activate or deactivate it, as the supervisor switches its device on or off."""
        client = self.node.create_client(SwitchController, f'{MANAGER}/switch_controller')
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        request = SwitchController.Request(strictness=SwitchController.Request.BEST_EFFORT)
        names = request.activate_controllers if on else request.deactivate_controllers
        names.append('safety_controller')
        future = client.call_async(request)
        while not future.done():
            self.play(0.05, STANDBY)
        self.assertTrue(future.result().ok)
        self.node.destroy_client(client)

    def test_a_stop_that_was_reset_while_it_was_off_is_over(self):
        """A stop pressed and reset while the device was off is over; an unseen one stays."""
        self.switch(on=False)
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.play(0.3, EMERGENCY_STOP)  # the supervisor shows the stop
        self.play(0.3, STANDBY)  # and is reset
        self.switch(on=True)
        self.play(0.3, STANDBY)
        self.assertEqual(self.status.message, 'idle')
        self.play(1.5, RUN, 0.3)
        self.assertAlmostEqual(self.knee, 0.3, delta=CLOSE)
        self.end()
        self.play(0.2, STANDBY)

        self.switch(on=False)
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.play(0.3, STANDBY)  # the supervisor never showed this one
        self.switch(on=True)
        self.play(0.3, STANDBY)
        self.assertEqual(self.status.message, 'stopped: emergency stop')
        self.play(0.2, EMERGENCY_STOP)
        self.play(0.2, STANDBY)
        self.assertEqual(self.status.message, 'idle')

    def test_a_supervisor_that_starts_again_does_not_release_a_stop(self):
        self.play(0.3, EMERGENCY_STOP)
        self.play(1.0)  # it died
        self.started += 1  # and another one starts, which knows nothing of the stop
        self.play(0.3, SupervisorState.MODE_INIT)
        self.assertEqual(self.status.message, 'stopped: emergency stop')
        self.assertEqual(self.status.level, DiagnosticStatus.ERROR)  # so that one stops too
        self.assert_stays(1.0, RUN, 1.0)
        self.assertEqual(self.state.state, SafetyState.STATE_STOP)
        self.end()
        self.play(0.2, EMERGENCY_STOP)
        self.play(0.2, STANDBY)  # the reset
        self.assertEqual(self.status.message, 'idle')
        self.assertEqual(self.state.state, SafetyState.STATE_IDLE)

    def limit(self, name, value):
        """Set a limit of the subject, as its calibration does, while the knee moves."""
        client = self.node.create_client(SetParameters, 'safety_controller/set_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        parameter = Parameter(f'{KNEE}/position.{name}', value=value).to_parameter_msg()
        future = client.call_async(SetParameters.Request(parameters=[parameter]))
        while not future.done():
            self.play(0.02, RUN, 1.0)
        self.node.destroy_client(client)
        return future.result().results[0].successful

    def test_a_new_limit_of_the_subject_brings_the_knee_back_slowly(self):
        none = float('nan')
        self.addCleanup(self.limit, 'subject_max', none)
        self.play(1.5, RUN, 1.0)
        self.assertFalse(self.limit('subject_min', 5.0))  # not a position of the knee: degrees?
        self.assertTrue(self.limit('subject_max', 0.6))
        before, start = self.knee, self.measured_at
        self.play(0.5, RUN, 1.0)
        speed = (before - self.knee) / (self.measured_at - start)
        self.assertGreater(speed, 0.1)
        self.assertLess(speed, 0.4 * 1.5)  # a tenth of its velocity limit, 4 rad/s
        self.play(1.0, RUN, 1.0)
        self.assertAlmostEqual(self.knee, 0.6, delta=CLOSE)
        self.end()

    def test_stop_in_the_middle_of_a_jump(self):
        self.play(0.1, RUN, 1.5)  # the limits slow it down: it is still on its way
        self.play(0.1, STANDBY, 1.5)
        self.assertLess(self.knee, 1.2)
        self.assert_stays(1.0, STANDBY, 1.5)

    def test_limits(self):
        speed = []
        for _ in range(3):
            before, start = self.knee, self.measured_at
            self.play(0.1, RUN, 10.0)
            speed.append((self.knee - before) / (self.measured_at - start))
        self.assertLess(max(speed), 4.0 * 1.25)  # with gravity the leg follows a little unevenly
        self.play(1.0, RUN, 10.0)
        self.assertAlmostEqual(self.knee, 1.75, delta=CLOSE)

    def test_wrong_references_are_ignored(self):
        self.assert_stays(0.5, RUN, 1.0, quantity='effort')
        self.assert_stays(0.5, RUN, 1.0, joint='knee')
        self.assert_stays(0.5, RUN, float('nan'))
        self.assertEqual(self.status.message, 'idle')

    def spawn(self, controller):
        """Start a controller above the safety controller."""
        config = Path(__file__).parent / 'upper_controller.yaml'
        command = ['ros2', 'run', 'controller_manager', 'spawner', controller]
        command += ['-c', MANAGER, '--param-file', str(config)]
        subprocess.run(command, check=True, timeout=40, capture_output=True)

    def controllers(self):
        """Ask the controller manager for the state of every controller, by name."""
        client = self.node.create_client(ListControllers, f'{MANAGER}/list_controllers')
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        future = client.call_async(ListControllers.Request())
        while not future.done():
            self.play(0.05, RUN)
        self.node.destroy_client(client)
        return {controller.name: controller.state for controller in future.result().controller}

    def test_y_controller_above_that_fails(self):
        """ros2_control switches the whole chain off; the safety controller comes back, stopped."""
        self.spawn('upper_controller')
        self.upper.publish(Float64MultiArray(data=[0.4]))
        self.play(1.0, RUN, 0.0)
        self.assertAlmostEqual(self.knee, 0.4, delta=CLOSE)
        self.upper.publish(Float64MultiArray(data=[0.4, 0.4]))  # not a value per joint: an error
        self.play(0.5, RUN, 0.4)
        state = self.controllers()
        self.assertEqual(state['upper_controller'], 'inactive')
        self.assertEqual(state['safety_controller'], 'active')
        self.assertEqual(self.state.state, SafetyState.STATE_STOP)
        self.assert_stopped(f'the controller above gives no command for {KNEE} any more')

    def test_z_controller_above(self):
        """Last (by name): a controller computes the command, and the same rules hold."""
        self.spawn('upper_controller')
        self.upper.publish(Float64MultiArray(data=[0.7]))
        self.assert_stays(1.0, STANDBY, 0.0)
        self.end()
        self.play(0.1, STANDBY)
        self.upper.publish(Float64MultiArray(data=[0.7]))
        self.play(1.5, RUN, 0.0)  # the reference says 0, the controller above says 0.7
        self.assertAlmostEqual(self.knee, 0.7, delta=CLOSE)
        self.assert_stays(1.0, RUN)  # the reference is lost, the controller above still writes
        self.assertEqual(self.status.message, 'stopped: the reference was lost')
        self.end()
        self.play(0.2, EMERGENCY_STOP)
        self.play(0.2, STANDBY)

        # One that goes silent stops the device: its last command may be wrong by now.
        self.spawn('silent_controller')
        silent = self.node.create_publisher(Float64MultiArray, 'silent_controller/commands', 10)
        self.play(0.5, RUN, 0.0)
        self.assertEqual(self.status.message, 'following the reference')  # it wrote nothing yet
        silent.publish(Float64MultiArray(data=[0.0]))
        self.play(1.0, RUN, 0.0)
        why = 'stopped: the controller above gives no command for right_hip_sagittal any more'
        self.assertEqual(self.status.message, why)
