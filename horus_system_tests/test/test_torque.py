"""The whole system with every joint of the robot in torque: the setup `torque`.

What test_system.py checks for joints in position is checked for these joints too. Here is what is
different: nobody holds a leg in torque, unless somebody does it on purpose.
"""

from pathlib import Path
import sys
import time

from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient

from horus_msgs.action import ExecuteBehavior
from horus_msgs.msg import EmergencyStop

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import CLOSE, KNEE, Command  # noqa: E402

HIP = 'right_hip_sagittal'
SITTING = 1.5  # of the hips and the knees [rad]
STILL = 0.04  # a pose is kept [rad]


def generate_test_description():
    return system.describe()


class TestTorque(system.System):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        manager = '/devices/exo/controller_manager/list_controllers'
        cls.controllers = cls.node.create_client(ListControllers, manager)
        cls.behaviors = ActionClient(
            cls.node, ExecuteBehavior, '/devices/exo/generator_server/execute_behavior'
        )

    def active(self):
        """Return the controllers that are active."""
        self.assertTrue(self.controllers.wait_for_service(10.0))
        future = self.controllers.call_async(ListControllers.Request())
        self.wait(future.done, 'no answer')
        return {one.name for one in future.result().controller if one.state == 'active'}

    def sit(self, protocol='Sit'):
        self.assertEqual(self.ask(Command.COMMAND_START, protocol), '')
        self.wait(lambda: self.position[HIP] > SITTING - CLOSE, 'it does not sit')
        self.wait(lambda: abs(self.knee - SITTING) < CLOSE, 'the knee does not sit')

    def farthest(self, seconds):
        """Return how far a joint of the right leg goes from where it is, within some time."""
        start = {joint: self.position[joint] for joint in (HIP, KNEE)}
        far = 0.0
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            far = max(far, *(abs(self.position[joint] - at) for joint, at in start.items()))
            time.sleep(0.005)
        return far

    def test_between_two_steps_the_controllers_keep_the_pose(self):
        self.sit('SitAndWait')
        self.wait(lambda: 'pid_controller' in self.active(), 'the PID does not run')
        time.sleep(0.5)
        self.assertLess(self.farthest(1.5), STILL)
        self.assertIn('pid_controller', self.active())
        self.assertEqual(self.device, 'following the reference')
        self.wait_mode('STANDBY', 15.0)
        self.assertEqual(self.state.reason, 'SitAndWait is done')

    def test_after_the_protocol_nothing_holds_a_leg(self):
        self.sit()
        self.wait_mode('STANDBY')
        # the torque between two behaviors is 0 in the settings of this device
        self.wait(lambda: self.position[HIP] < 0.4, 'the leg does not come down')
        self.assertEqual(self.device, 'idle')
        above = {'pid_controller', 'gravity_compensation'}
        self.wait(lambda: not above & self.active(), 'the controllers above stay on', 3.0)

    def test_after_the_emergency_stop_nothing_holds_a_leg(self):
        self.sit()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 2.0)
        self.wait(lambda: self.position[HIP] < 0.4, 'the leg does not come down')
        self.assertIn('stopped', self.device)
        self.reset()

    def test_the_help_gets_less_until_the_protocol_ends(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'Assist'), '')
        self.wait(lambda: 'pid_controller' not in self.active(), 'it does not begin to help', 25.0)
        self.assertIn('gravity_compensation', self.active())
        self.wait_mode('STANDBY', 40.0)
        self.assertEqual(self.state.reason, 'Assist is done')

    def test_a_behavior_can_only_help(self):
        # A program walks with help, and gives how much with the behavior.
        request = Command(
            command=Command.COMMAND_PROGRAM, protocol='help', devices=['exo'], requester='test'
        )
        future = self.operator.call_async(request)
        self.wait(future.done, 'no answer')
        self.assertEqual(future.result().message, '')

        def swing():
            """Give how far the knee moves in 3 s, the time of one step."""
            knees = []
            for _ in range(300):
                knees.append(self.knee)
                time.sleep(0.01)
            return max(knees) - min(knees)

        progress = [0.0]

        def assist(level):
            """Ask for the help, and give the goal."""
            goal = ExecuteBehavior.Goal(behavior='assist', inputs=['level'], values=[level])
            sent = self.behaviors.send_goal_async(
                goal, feedback_callback=lambda msg: progress.append(msg.feedback.progress)
            )
            self.wait(sent.done, 'no answer to the goal')
            return sent.result()

        for level in (1.0, 0.0):
            assist(level)
            time.sleep(3.0)
            if level > 0.0:
                self.assertGreater(swing(), 0.5)  # it leads the knee
                # A goal with a wrong value changes nothing: the same help goes on in its cycle.
                self.wait(lambda: 0.3 < progress[-1] < 0.5, 'it does not go on')
                before = len(progress)
                refused = assist(1.5).get_result_async()
                self.wait(refused.done, 'the wrong goal does not end')
                self.assertIn('from 0 to 1', refused.result().result.message)
                self.wait(lambda at=before: len(progress) > at + 10, 'the help ended')
                self.assertGreater(min(progress[before:]), 0.3)
        # it only carries the weight: the leg coasts, and comes to rest
        self.assertTrue(any(swing() < 0.2 for _ in range(4)), 'the knee is still led')
        self.assertEqual(self.mode, 'RUN')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
