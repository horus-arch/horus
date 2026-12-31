"""A controller above the safety controller that no behavior names stops movements."""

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
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import LifecycleNode, Node
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from horus_msgs.action import ExecuteBehavior
from horus_msgs.msg import SupervisorState

KNEE = 'right_knee_sagittal'
STRAY = 'knee_assist'  # a stock controller above the safety controller that no behavior names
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
    stray = FOLDER / 'stray.yaml'
    stray.write_text(f"""
/**/{STRAY}:
  ros__parameters:
    type: forward_command_controller/ForwardCommandController
    joints: [safety_controller/{KNEE}]
    interface_name: position
""")
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[STRAY, '--inactive', '-c', MANAGER, '--param-file', str(stray)],
    )
    # the behaviors of the exoskeleton: none names a controller
    server = LifecycleNode(
        package='horus_generator_server',
        executable='generator_server',
        name='generator_server',
        namespace='/devices/exo',
        parameters=[str(share / 'config' / 'behaviors.yaml')],
        autostart=True,
    )
    return LaunchDescription([robot, spawner, server, launch_testing.actions.ReadyToTest()])


class TestUnnamed(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_unnamed', namespace='/devices/exo')
        cls.position = {}
        node.create_subscription(JointState, 'joint_states', cls.on_joints, 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_timer(0.05, cls.tell)
        cls.behaviors = ActionClient(node, ExecuteBehavior, 'generator_server/execute_behavior')
        cls.trajectories = ActionClient(
            node, FollowJointTrajectory, 'generator_server/follow_joint_trajectory'
        )
        cls.controllers = node.create_client(ListControllers, f'{MANAGER}/list_controllers')
        cls.switch = node.create_client(SwitchController, f'{MANAGER}/switch_controller')
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tell(cls):
        """Be the supervisor, in a mode that allows motion."""
        cls.supervisor.publish(SupervisorState(mode=SupervisorState.MODE_RUN, may_move=['exo']))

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

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(what)

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(10.0))
        future = client.call_async(request)
        self.wait(future.done, 'no answer')
        return future.result()

    def state_of(self, name):
        """The state of a controller, as the controller manager says it."""
        answer = self.call(self.controllers, ListControllers.Request())
        return {one.name: one.state for one in answer.controller}.get(name)

    def turn(self, on):
        """Switch the stray controller on or off, as somebody would by hand."""
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        if on:
            request.activate_controllers = [STRAY]
        else:
            request.deactivate_controllers = [STRAY]
        self.assertTrue(self.call(self.switch, request).ok)

    def send(self, client, goal):
        future = client.send_goal_async(goal)
        self.wait(future.done, 'no answer to the goal')
        self.assertTrue(future.result().accepted)
        return future.result()

    def result(self, handle, timeout=20.0):
        future = handle.get_result_async()
        self.wait(future.done, 'no result', timeout)
        return future.result()

    def behavior(self, name):
        return self.send(self.behaviors, ExecuteBehavior.Goal(behavior=name))

    def setUp(self):
        self.wait(lambda: self.state_of(STRAY) is not None, 'the controller is not loaded', 40.0)
        self.assertTrue(self.behaviors.wait_for_server(20.0))
        self.wait(lambda: KNEE in self.position, 'no robot', 20.0)
        if self.state_of(STRAY) == 'active':
            self.turn(False)
        # the server hears the change and lists the controllers again: home starts once it knows
        self.wait(
            lambda: self.result(self.behavior('home')).status == GoalStatus.STATUS_SUCCEEDED,
            'home does not run without the controller',
            20.0,
        )

    def test_nothing_starts_while_it_is_active(self):
        self.turn(True)
        time.sleep(0.5)  # for the server to hear it
        home = self.result(self.behavior('home'))
        self.assertEqual(home.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{STRAY} is active and writes into the safety', home.result.message)
        # a trajectory of another program neither
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [KNEE]
        second = rclpy.duration.Duration(seconds=1).to_msg()
        goal.trajectory.points = [JointTrajectoryPoint(positions=[0.3], time_from_start=second)]
        trajectory = self.result(self.send(self.trajectories, goal))
        self.assertEqual(trajectory.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(STRAY, trajectory.result.error_string)

    def test_a_movement_ends_when_it_becomes_active(self):
        walk = self.behavior('walk')
        time.sleep(1.0)
        self.turn(True)
        done = self.result(walk, 5.0)
        self.assertEqual(done.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{STRAY} became active', done.result.message)
