"""The generator server moves the robot. The test is the supervisor."""

import contextlib
import math
import os
from pathlib import Path
import signal
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue
import launch_testing.actions
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from horus_msgs.action import ExecuteBehavior
from horus_msgs.msg import SupervisorState

KNEE = 'right_knee_sagittal'
HOME = 0.1  # of the knees, in config/behaviors.yaml of horus_sim [rad]
CLOSE = 0.06  # an angle counts as reached [rad]
LIMIT = 1.75  # of the knee [rad]
# Two behaviors that go where the knee cannot. The second one checks that it arrived.
BEYOND = {'generator': 'horus_generators/Waypoints', 'commands': [f'{KNEE}/position']}
BEYOND |= {'times': [2.0], f'{KNEE}/position.points': [LIMIT + 0.45]}
STRICT = {**BEYOND, 'arrive_tolerance': 0.1, 'arrive_timeout': 0.5}
# Loopback checks every case. In MuJoCo only these run again: gravity can change them.
IN_PHYSICS = {
    'test_home_ends_and_stays',
    'test_walk_until_cancelled',
    'test_new_behavior_replaces_the_old_one',
    'test_trajectory_of_another_program',
    'test_z_server_dies',
}


def generate_test_description():
    hw = LaunchConfiguration('hw')
    share = Path(get_package_share_directory('horus_sim'))
    robot = IncludeLaunchDescription(
        str(share / 'launch' / 'exo.launch.py'),
        launch_arguments={
            'hw': hw,
            'headless': 'true',
            'controller': 'safety_controller',
            'controller_config': str(share / 'config' / 'safety_controller.yaml'),
        }.items(),
    )
    server = LifecycleNode(
        package='horus_generator_server',
        executable='generator_server',
        name='generator_server',
        namespace='/devices/exo',
        parameters=[
            str(share / 'config' / 'behaviors.yaml'),
            {'behaviors': ['home', 'sit', 'walk', 'beyond', 'strict']},
            {f'beyond.{name}': value for name, value in BEYOND.items()},
            {f'strict.{name}': value for name, value in STRICT.items()},
            {'use_sim_time': ParameterValue(EqualsSubstitution(hw, 'mujoco'), value_type=bool)},
        ],
        autostart=True,
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('hw', default_value='loopback'),
            robot,
            server,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {'server': server}


class TestGeneratorServer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_server', namespace='/devices/exo')
        cls.mode = SupervisorState.MODE_RUN
        cls.position = {}
        cls.track = []  # time and both knees
        cls.status = ''
        cls.server = ''
        node.create_subscription(JointState, 'joint_states', cls.on_joints, 10)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_timer(0.05, cls.supervise)
        cls.behaviors = ActionClient(node, ExecuteBehavior, 'generator_server/execute_behavior')
        cls.trajectories = ActionClient(
            node, FollowJointTrajectory, 'generator_server/follow_joint_trajectory'
        )
        cls.settings = node.create_client(SetParameters, 'generator_server/set_parameters')
        cls.finisher = node.create_client(Trigger, 'generator_server/finish')
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def supervise(cls):
        """Be the supervisor: say the mode, in which the device may move."""
        cls.supervisor.publish(SupervisorState(mode=cls.mode, may_move=['exo']))

    def say(self, mode):
        """Change the mode, and say it at once, as the supervisor does."""
        type(self).mode = mode
        self.supervise()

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
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        cls.track.append((stamp, cls.position[KNEE], cls.position['left_knee_sagittal']))

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/devices/exo/safety_controller':
                cls.status = status.message
            if status.name == '/devices/exo/generator_server':
                cls.server = status.message

    @property
    def knee(self):
        return self.position[KNEE]

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(f'{what}; {self.status}; {self.position}')

    def setUp(self, test_args):
        if test_args.get('hw') == 'mujoco' and self._testMethodName not in IN_PHYSICS:
            self.skipTest('loopback checks it')
        self.wait(lambda: self.status in ('idle', 'following the reference'), 'no robot', 40.0)
        self.assertTrue(self.behaviors.wait_for_server(20.0))
        type(self).mode = SupervisorState.MODE_RUN
        time.sleep(0.2)
        self.wait(lambda: self.server == 'ready', 'the server is not ready', 20.0)
        home = self.run_to_end('home')
        self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)

    def send(self, goal):
        """Send a goal and return its handle."""
        if isinstance(goal, str):
            goal = ExecuteBehavior.Goal(behavior=goal)
        client = self.behaviors
        if isinstance(goal, FollowJointTrajectory.Goal):
            client = self.trajectories
        future = client.send_goal_async(goal)
        self.wait(future.done, 'no answer to the goal')
        return future.result()

    def result(self, handle, timeout=20.0):
        future = handle.get_result_async()
        self.wait(future.done, 'no result', timeout)
        return future.result()

    def run_to_end(self, goal):
        handle = self.send(goal)
        self.assertTrue(handle.accepted)
        return self.result(handle)

    def knee_to(self, angle, seconds):
        """Make a trajectory with one point, as a slider does."""
        point = JointTrajectoryPoint(positions=[angle])
        point.time_from_start.sec = int(seconds)
        return FollowJointTrajectory.Goal(
            trajectory=JointTrajectory(joint_names=[KNEE], points=[point])
        )

    def assert_still(self, seconds=0.7):
        before = self.knee
        time.sleep(seconds)
        self.assertAlmostEqual(self.knee, before, delta=CLOSE)

    def test_home_ends_and_stays(self):
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)
        self.wait(lambda: self.status == 'idle', 'it is not idle', 1.0)

    def test_walk_until_cancelled(self):
        handle = self.send('walk')
        self.track.clear()
        time.sleep(8.0)
        track = list(self.track)
        self.assertEqual(self.status, 'following the reference')
        walking = [sample for sample in track if sample[0] > track[0][0] + 4.0]
        for knee in (1, 2):
            self.assertGreater(max(sample[knee] for sample in walking), 0.9)  # it swings
            self.assertLess(min(sample[knee] for sample in walking), 0.25)
            speeds = [
                abs(b[knee] - a[knee]) / (b[0] - a[0])
                for a, b in zip(track, track[10:], strict=False)
            ]
            self.assertLess(max(speeds), 4.2)  # never faster than the limit: no jumps [rad/s]
        handle.cancel_goal_async()
        self.assertEqual(self.result(handle).status, GoalStatus.STATUS_CANCELED)
        self.wait(lambda: self.status == 'idle', 'it is not idle', 1.0)
        self.assert_still()

    def test_new_behavior_replaces_the_old_one(self):
        walk = self.send('walk')
        time.sleep(3.0)
        before = self.knee
        self.wait(lambda: self.knee - before > 0.1 and self.knee > 0.5, 'the knee does not bend')
        start = self.knee
        handle = self.send('home')
        highest = start
        result = handle.get_result_async()
        while not result.done():
            highest = max(highest, self.knee)
            time.sleep(0.01)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        self.assertLess(highest, start + 0.35)  # it stops soon, and does not swing on
        old = self.result(walk)
        self.assertEqual(old.status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(old.result.message, 'replaced by home')

    def test_a_movement_ends_with_its_permission(self):
        """A stop and a start at once: the movement that starts works, whatever ended before it."""
        for gap, cancel in ((0.003, False), (0.03, True), (0.03, False)):
            with self.subTest(gap=gap, cancel=cancel):
                walk = self.send('walk')
                self.wait(lambda: self.status == 'following the reference', 'it does not walk')
                self.say(SupervisorState.MODE_STANDBY)
                time.sleep(gap)
                self.say(SupervisorState.MODE_RUN)
                home = self.send('home')
                if cancel:  # it can come late
                    walk.cancel_goal_async()
                home = self.result(home)
                self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)
                why = self.result(walk).result.message
                self.assertEqual(why, 'the supervisor does not let it move any more')

    def test_a_position_that_is_missing_for_a_moment_stops_nothing(self):
        """The device says nothing itself meanwhile: the server hears only what the test sends."""
        switch = self.node.create_client(SwitchController, 'controller_manager/switch_controller')
        out = self.node.create_publisher(JointState, 'joint_states', 10)
        self.assertTrue(switch.wait_for_service(10.0))

        def broadcast(on):
            names = ['joint_state_broadcaster']
            key = 'activate_controllers' if on else 'deactivate_controllers'
            future = switch.call_async(SwitchController.Request(**{key: names}))
            self.wait(future.done, 'no answer')
            self.assertTrue(future.result().ok)

        read = [True]  # whether the driver can read the knee in some of its cycles
        pose = dict(self.position)

        def say():
            for angle in [pose[KNEE], math.nan] if read[0] else [math.nan]:
                values = {**pose, KNEE: angle}
                out.publish(JointState(name=list(values), position=list(values.values())))

        broadcast(False)
        timer = self.node.create_timer(0.01, say)
        try:
            time.sleep(0.2)
            self.assertTrue(self.send('home').accepted)
            walk = self.send('walk')
            self.assertTrue(walk.accepted)
            time.sleep(0.5)
            self.assertEqual(self.status, 'following the reference')
            walk.cancel_goal_async()
            self.assertEqual(self.result(walk).status, GoalStatus.STATUS_CANCELED)
            read[0] = False
            time.sleep(0.2)
            result = self.run_to_end('home')
            self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
            self.assertIn(f'the position of {KNEE} is not known', result.result.message)
        finally:
            self.node.destroy_timer(timer)
            broadcast(True)

    def test_unknown_behavior_is_rejected(self):
        self.assertFalse(self.send('fly').accepted)

    def test_trajectory_of_another_program(self):
        result = self.run_to_end(self.knee_to(0.8, 2))
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertAlmostEqual(self.knee, 0.8, delta=CLOSE)

    def test_trajectory_with_velocities(self):
        """Like those of MoveIt: the first point is the start, and every point has a velocity."""
        goal = self.knee_to(HOME, 0)
        for seconds, position, velocity in ((1, 0.4, 0.4), (2, 0.8, 0.0)):
            point = JointTrajectoryPoint(positions=[position], velocities=[velocity])
            point.time_from_start.sec = seconds
            goal.trajectory.points.append(point)
        goal.trajectory.points[0].velocities = [0.0]
        self.assertEqual(self.run_to_end(goal).status, GoalStatus.STATUS_SUCCEEDED)
        self.assertAlmostEqual(self.knee, 0.8, delta=CLOSE)

    def test_wrong_trajectory_changes_nothing(self):
        walk = self.send('walk')
        time.sleep(1.0)
        result = self.run_to_end(self.knee_to(0.8, 0))  # no time to get there
        self.assertEqual(result.result.error_code, FollowJointTrajectory.Result.INVALID_GOAL)
        before = self.knee
        self.wait(lambda: abs(self.knee - before) > 0.2, 'it does not walk on')
        walk.cancel_goal_async()
        self.assertEqual(self.result(walk).status, GoalStatus.STATUS_CANCELED)

    def test_a_movement_ends_with_its_time(self):
        """Whether the joint arrived is a matter of the behavior: only one that checks it fails."""
        beyond = self.run_to_end(self.knee_to(LIMIT + 0.45, 2))
        self.assertEqual(beyond.status, GoalStatus.STATUS_SUCCEEDED, beyond.result.error_string)
        self.assertAlmostEqual(self.knee, LIMIT, delta=CLOSE)
        beyond = self.run_to_end('beyond')
        self.assertEqual(beyond.status, GoalStatus.STATUS_SUCCEEDED, beyond.result.message)
        strict = self.run_to_end('strict')
        self.assertEqual(strict.status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{KNEE} did not arrive: it is at 1.7', strict.result.message)

    def finish(self):
        """Ask the behavior that runs to end."""
        future = self.finisher.call_async(Trigger.Request())
        self.wait(future.done, 'no answer')
        return future.result()

    def test_a_walk_completes_its_stride(self):
        walk = self.send('walk')
        time.sleep(4.0)  # in its second stride of 3 s
        self.assertTrue(self.finish().success)
        asked = time.monotonic()
        done = self.result(walk)
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        self.assertAlmostEqual(time.monotonic() - asked, 2.0, delta=0.5)
        self.assertAlmostEqual(self.knee, 0.09, delta=2 * CLOSE)  # the contact of the heel
        refused = self.finish()
        self.assertFalse(refused.success)
        self.assertEqual(refused.message, 'no behavior runs')

    def test_a_behavior_that_does_not_end_by_itself_ends_at_once(self):
        sit = self.send('sit')
        time.sleep(1.0)
        self.assertTrue(self.finish().success)
        self.assertEqual(self.result(sit, 1.0).status, GoalStatus.STATUS_SUCCEEDED)
        self.assert_still()

    def test_a_walk_of_one_stride(self):
        goal = ExecuteBehavior.Goal(behavior='walk', inputs=['cycles'], values=[1.0])
        started = time.monotonic()
        done = self.run_to_end(goal)
        self.assertEqual(done.status, GoalStatus.STATUS_SUCCEEDED, done.result.message)
        self.assertAlmostEqual(time.monotonic() - started, 3.0, delta=0.7)

    def test_standby_does_not_move(self):
        type(self).mode = SupervisorState.MODE_STANDBY
        time.sleep(0.2)
        result = self.run_to_end(self.knee_to(0.8, 1))
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        result = self.run_to_end('walk')  # it does not walk in place for ever
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('does not let it reach the device: it is idle', result.result.message)
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)

    def test_speed_scale(self):
        def scale(value):
            parameter = Parameter('speed_scale', value=value).to_parameter_msg()
            future = self.settings.call_async(SetParameters.Request(parameters=[parameter]))
            self.wait(future.done, 'no answer')
            return future.result().results[0].successful

        self.assertFalse(scale(2.5))
        self.assertFalse(self.send(ExecuteBehavior.Goal(behavior='walk', speed=2.5)).accepted)
        handle = self.send('walk')
        time.sleep(3.0)
        self.assertTrue(scale(0.0))  # it waits where it is, and does not stop
        time.sleep(0.3)
        self.assert_still()
        self.assertEqual(self.status, 'following the reference')
        self.assertTrue(scale(1.0))
        before = self.knee
        self.wait(lambda: abs(self.knee - before) > 0.2, 'it does not go on', 3.0)
        handle.cancel_goal_async()
        self.result(handle)

    def test_z_server_dies(self, server):
        """Last (by name): nothing ends the movement, so the safety controller stops the robot."""
        self.send('walk')
        time.sleep(3.0)
        os.kill(server.process_details['pid'], signal.SIGKILL)
        self.wait(lambda: self.status == 'stopped: the reference was lost', 'no stop', 1.0)
        self.assert_still(1.0)
