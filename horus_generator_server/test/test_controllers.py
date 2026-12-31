"""A behavior switches on the controllers above the safety controller that it needs."""

import atexit
import contextlib
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import LifecycleNode, Node
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from horus_msgs.action import ExecuteBehavior
from horus_msgs.msg import SupervisorState

HIP = 'right_hip_sagittal'
KNEE = 'right_knee_sagittal'
HOME = 0.1  # of the knees, in config/behaviors.yaml of horus_sim [rad]
ABOVE = 'upper_controller'  # a stock controller above the safety controller: it moves the knee
PID = 'pid_controller'  # the stock PID, at the top of a cascade: it takes the values of a behavior
TURN = 'velocity_controller'  # another one, which takes velocities
TOLD = 0.6  # what it is told, all the time [rad]
CLOSE = 0.06  # an angle counts as reached [rad]
MANAGER = '/devices/exo/controller_manager'

FOLDER = Path(tempfile.mkdtemp())
atexit.register(shutil.rmtree, FOLDER, ignore_errors=True)


def generate_test_description():
    share = Path(get_package_share_directory('horus_sim'))
    robot = IncludeLaunchDescription(
        str(share / 'launch' / 'exo.launch.py'),
        launch_arguments={
            'headless': 'true',
            'controller': 'safety_controller',
            'controller_config': str(share / 'config' / 'safety_controller.yaml'),
        }.items(),
    )
    above = FOLDER / 'above.yaml'
    above.write_text(f"""
/**/{ABOVE}:
  ros__parameters:
    type: forward_command_controller/ForwardCommandController
    joints: [safety_controller/{KNEE}]
    interface_name: position
""")
    # Its order is the knee, then the hip: not the order of the behavior. With no gain and most of
    # the reference forward, it commands a little less than the reference, as a soft device does.
    pid = FOLDER / 'pid.yaml'
    pid.write_text(f"""
/**/{PID}:
  ros__parameters:
    type: pid_controller/PidController
    dof_names: [safety_controller/{KNEE}, safety_controller/{HIP}]
    reference_and_state_dof_names: [{KNEE}, {HIP}]
    command_interface: position
    reference_and_state_interfaces: [position]
    enable_feedforward: true
    gains:
      safety_controller/{KNEE}: {{p: 0.0, feedforward_gain: 0.98}}
      safety_controller/{HIP}: {{p: 0.0, feedforward_gain: 1.0}}
/**/{TURN}:
  ros__parameters:
    type: pid_controller/PidController
    dof_names: [safety_controller/{KNEE}, safety_controller/{HIP}]
    reference_and_state_dof_names: [{KNEE}, {HIP}]
    command_interface: position
    reference_and_state_interfaces: [velocity]
    enable_feedforward: true
    gains:
      safety_controller/{KNEE}: {{p: 0.0, feedforward_gain: 1.0}}
      safety_controller/{HIP}: {{p: 0.0, feedforward_gain: 1.0}}
""")
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[ABOVE, '--inactive', '-c', MANAGER, '--param-file', str(above)],
    )
    pid_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[PID, TURN, '--inactive', '-c', MANAGER, '--param-file', str(pid)],
    )
    # the behaviors of the exoskeleton, and those that need a controller
    behaviors = FOLDER / 'behaviors.yaml'
    behaviors.write_text(f"""
/**/generator_server:
  ros__parameters:
    behaviors: [home, sit, walk, lift, ghost, follow, half, turn, turn_half]
    lift:    # the hip moves, and the controller above moves the knee
      generator: horus_generators/Waypoints
      controllers: [{ABOVE}]
      times: [4.0]
      commands: [{HIP}/position]
      {HIP}/position: {{points: [0.4]}}
    ghost:
      generator: horus_generators/Waypoints
      controllers: [not_loaded]
      times: [1.0]
      commands: [{HIP}/position]
      {HIP}/position: {{points: [0.2]}}
    follow:    # every value goes to the PID
      generator: horus_generators/Waypoints
      controllers: [{PID}]
      output: {PID}
      times: [3.0]
      commands: [{HIP}/position, {KNEE}/position]
      {HIP}/position: {{points: [0.4]}}
      {KNEE}/position: {{points: [0.8]}}
    half:      # the PID needs the knee too
      generator: horus_generators/Waypoints
      controllers: [{PID}]
      output: {PID}
      times: [1.0]
      commands: [{HIP}/position]
      {HIP}/position: {{points: [0.2]}}
    turn:      # velocities: they must not go on without it
      generator: horus_generators/Waypoints
      controllers: [{TURN}]
      output: {TURN}
      times: [20.0]
      commands: [{HIP}/velocity, {KNEE}/velocity]
      {HIP}/velocity: {{value: 0.3}}
      {KNEE}/velocity: {{value: 0.3}}
    turn_half:
      generator: horus_generators/Waypoints
      controllers: [{TURN}]
      output: {TURN}
      times: [2.0]
      commands: [{HIP}/velocity]
      {HIP}/velocity: {{value: 0.3}}
""")
    server = LifecycleNode(
        package='horus_generator_server',
        executable='generator_server',
        name='generator_server',
        namespace='/devices/exo',
        parameters=[str(share / 'config' / 'behaviors.yaml'), str(behaviors)],
        autostart=True,
    )
    return LaunchDescription(
        [robot, spawner, pid_spawner, server, launch_testing.actions.ReadyToTest()]
    )


class TestControllers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_controllers', namespace='/devices/exo')
        cls.position = {}
        cls.server = ''  # what the generator server says; nothing until it is ready
        cls.moves = ['exo']  # the devices that may move
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        node.create_subscription(JointState, 'joint_states', cls.on_joints, 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        cls.above = node.create_publisher(Float64MultiArray, f'{ABOVE}/commands', 10)
        node.create_timer(0.05, cls.tell)
        cls.behaviors = ActionClient(node, ExecuteBehavior, 'generator_server/execute_behavior')
        cls.controllers = node.create_client(ListControllers, f'{MANAGER}/list_controllers')
        cls.switch = node.create_client(SwitchController, f'{MANAGER}/switch_controller')
        cls.lifecycle = node.create_client(ChangeState, 'generator_server/change_state')
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tell(cls):
        """Be the supervisor, in a mode that allows motion, and tell the controller its angle."""
        cls.supervisor.publish(SupervisorState(mode=SupervisorState.MODE_RUN, may_move=cls.moves))
        cls.above.publish(Float64MultiArray(data=[TOLD]))

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()
        cls.thread.join()

    @classmethod
    def spin(cls):
        with contextlib.suppress(ExternalShutdownException):
            rclpy.spin(cls.node)

    @classmethod
    def on_joints(cls, msg):
        cls.position.update(zip(msg.name, msg.position, strict=True))

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/devices/exo/generator_server':
                cls.server = status.message

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(f'{what}; {self.position}')

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(10.0))
        future = client.call_async(request)
        self.wait(future.done, 'no answer')
        return future.result()

    def state_of(self, name):
        """The state of a controller, as the controller manager says it."""
        answer = self.call(self.controllers, ListControllers.Request())
        return {one.name: one.state for one in answer.controller}.get(name)

    def send(self, behavior):
        future = self.behaviors.send_goal_async(ExecuteBehavior.Goal(behavior=behavior))
        self.wait(future.done, 'no answer to the goal')
        self.assertTrue(future.result().accepted)
        return future.result()

    def result(self, handle, timeout=20.0):
        future = handle.get_result_async()
        self.wait(future.done, 'no result', timeout)
        return future.result()

    def setUp(self):
        type(self).moves = ['exo']
        self.wait(lambda: self.state_of(ABOVE) is not None, 'the controller is not loaded', 40.0)
        self.assertTrue(self.behaviors.wait_for_server(20.0))
        self.wait(lambda: KNEE in self.position, 'no robot', 20.0)
        self.wait(lambda: self.server, 'the server is not ready', 20.0)
        home = self.result(self.send('home'))
        self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)
        self.wait(lambda: self.state_of(ABOVE) == 'inactive', 'it is still active after home')

    def test_it_is_on_while_its_behavior_runs_and_off_after(self):
        lift = self.send('lift')
        self.wait(lambda: self.state_of(ABOVE) == 'active', 'it is not switched on')
        self.wait(lambda: abs(self.position[KNEE] - TOLD) < CLOSE, 'the knee does not move')
        done = self.result(lift)
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        self.assertAlmostEqual(self.position[HIP], 0.4, delta=CLOSE)
        self.wait(lambda: self.state_of(ABOVE) == 'inactive', 'it is not switched off')

    def test_a_behavior_without_it_moves_what_it_moved(self):
        # As a recovery after a protocol that failed: home replaces the one with the controller.
        self.send('lift')
        self.wait(lambda: abs(self.position[KNEE] - TOLD) < CLOSE, 'the knee does not move')
        home = self.result(self.send('home'))
        self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)
        self.assertAlmostEqual(self.position[KNEE], HOME, delta=CLOSE)
        self.assertEqual(self.state_of(ABOVE), 'inactive')

    def test_the_same_controllers_go_on(self):
        # Both need no controller, while the server manages one: no switch, and no pause.
        walk = self.send('walk')
        time.sleep(1.5)
        home = self.result(self.send('home'))
        self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)
        self.assertEqual(self.result(walk).status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(self.state_of(ABOVE), 'inactive')

    def test_it_is_off_after_a_cancel(self):
        lift = self.send('lift')
        self.wait(lambda: self.state_of(ABOVE) == 'active', 'it is not switched on')
        lift.cancel_goal_async()
        self.assertEqual(self.result(lift).status, GoalStatus.STATUS_CANCELED)
        self.wait(lambda: self.state_of(ABOVE) == 'inactive', 'it is not switched off')

    def test_a_controller_that_is_not_loaded_fails_the_behavior(self):
        ghost = self.result(self.send('ghost'))
        self.assertEqual(ghost.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('not_loaded is not loaded', ghost.result.message)

    def test_a_server_that_starts_again_switches_it_off(self):
        # as if a server died while its behavior ran, and left the controller on
        time.sleep(1.0)  # after the switch of the server at the end of home
        request = SwitchController.Request(activate_controllers=[ABOVE], strictness=2)
        self.assertTrue(self.call(self.switch, request).ok)
        self.assertEqual(self.state_of(ABOVE), 'active')
        for transition in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = transition
            self.assertTrue(self.call(self.lifecycle, request).success)
        self.wait(lambda: self.state_of(ABOVE) == 'inactive', 'it is not switched off')

    def test_a_controller_of_another_behavior_ends_what_runs(self):
        # Somebody switches on the controller of lift while walk runs, which does not name it.
        walk = self.send('walk')
        time.sleep(1.0)
        request = SwitchController.Request(activate_controllers=[ABOVE], strictness=2)
        self.assertTrue(self.call(self.switch, request).ok)
        done = self.result(walk, 5.0)
        self.assertEqual(done.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{ABOVE} became active', done.result.message)
        # the next movement switches it off again, as it is one of the behaviors
        home = self.result(self.send('home'))
        self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)

    def test_a_cascade_takes_the_values_in_its_own_order(self):
        self.wait(lambda: self.state_of(PID) is not None, 'the PID is not loaded', 40.0)
        follow = self.send('follow')
        self.wait(lambda: self.state_of(PID) == 'active', 'it is not switched on')
        done = self.result(follow)
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        self.assertAlmostEqual(self.position[HIP], 0.4, delta=CLOSE)
        self.assertAlmostEqual(self.position[KNEE], 0.8, delta=CLOSE)

    def test_a_cascade_keeps_the_pose_until_the_device_may_not_move(self):
        self.wait(lambda: self.state_of(PID) is not None, 'the PID is not loaded', 40.0)
        done = self.result(self.send('follow'))
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        time.sleep(1.5)
        self.assertEqual(self.state_of(PID), 'active')
        self.assertEqual(self.server, 'it stays where follow ended')
        self.assertAlmostEqual(self.position[KNEE], 0.8, delta=CLOSE)

        # The next behavior with the same controllers goes on from there, without a switch.
        done = self.result(self.send('follow'))
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        self.assertEqual(self.state_of(PID), 'active')

        # The protocol is over: the safety controller keeps the pose by itself.
        type(self).moves = []
        self.wait(lambda: self.state_of(PID) == 'inactive', 'it is not switched off', 3.0)
        self.wait(lambda: self.server == 'ready', 'it still says that it stays', 1.0)
        self.assertAlmostEqual(self.position[KNEE], 0.8, delta=CLOSE)

    def test_a_cascade_needs_every_value_of_its_top(self):
        self.wait(lambda: self.state_of(PID) is not None, 'the PID is not loaded', 40.0)
        half = self.result(self.send('half'))
        self.assertEqual(half.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'gives no {KNEE}/position, which {PID} needs', half.result.message)

    def test_a_cascade_keeps_a_joint_that_the_next_behavior_does_not_name(self):
        self.wait(lambda: self.state_of(PID) is not None, 'the PID is not loaded', 40.0)
        follow = self.send('follow')
        self.wait(lambda: self.position[KNEE] > 0.5, 'the knee does not move')
        half = self.send('half')
        self.assertEqual(self.result(follow).status, GoalStatus.STATUS_ABORTED)
        time.sleep(0.2)
        knee = self.position[KNEE]
        done = self.result(half)
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        self.assertAlmostEqual(self.position[HIP], 0.2, delta=CLOSE)
        self.assertAlmostEqual(self.position[KNEE], knee, delta=0.02)

    def test_a_cascade_keeps_no_velocity_of_the_behavior_before(self):
        self.wait(lambda: self.state_of(TURN) is not None, 'the controller is not loaded', 40.0)
        turn = self.send('turn')
        self.wait(lambda: abs(self.position[KNEE] - 0.3) < CLOSE, 'the knee gets nothing')
        half = self.result(self.send('turn_half'))
        self.assertEqual(self.result(turn).status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(half.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(
            half.result.message, f'turn_half gives no {KNEE}/velocity, which {TURN} needs'
        )
        self.wait(lambda: self.state_of(TURN) == 'inactive', 'the controller stays on')
