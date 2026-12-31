"""The inputs of the behavior that runs are published, and set, on the arm."""

import contextlib
import math
from pathlib import Path
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import DynamicJointState
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from horus_msgs.action import ExecuteBehavior
from horus_msgs.msg import BehaviorInputs, SupervisorState
from horus_msgs.srv import SetInputs

ELBOW = 'right_elbow_sagittal/position'
WIDTH = 'right_biceps_brachii/pulse_width'  # a command that is no joint [s]
CURRENT = 'right_biceps_brachii/current'  # [A]
CLOSE = 0.05  # an angle counts as reached [rad]
NEAR = 2e-6  # a pulse width counts as reached [s]


def generate_test_description():
    share = Path(get_package_share_directory('horus_sim'))
    robot = IncludeLaunchDescription(
        str(share / 'launch' / 'arm.launch.py'),
        launch_arguments={
            'controller': 'safety_controller',
            'controller_config': str(share / 'config' / 'arm_safety_controller.yaml'),
        }.items(),
    )
    server = LifecycleNode(
        package='horus_generator_server',
        executable='generator_server',
        name='generator_server',
        namespace='/devices/arm',
        parameters=[str(share / 'config' / 'arm_behaviors.yaml')],
        autostart=True,
    )
    return LaunchDescription([robot, server, launch_testing.actions.ReadyToTest()])


class TestInputs(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_inputs', namespace='/devices/arm')
        cls.server = ''  # what the generator server says; nothing until it is ready
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.value = {}  # by <name>/<interface>, of the last message
        cls.inputs = None  # the last BehaviorInputs
        node.create_subscription(DynamicJointState, 'dynamic_joint_states', cls.on_values, 10)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(BehaviorInputs, 'generator_server/inputs', cls.on_inputs, latched)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_timer(0.05, cls.supervise)
        cls.behaviors = ActionClient(node, ExecuteBehavior, 'generator_server/execute_behavior')
        cls.setter = node.create_client(SetInputs, 'generator_server/set_inputs')
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()
        cls.thread.join()

    @classmethod
    def spin(cls):
        with contextlib.suppress(ExternalShutdownException):
            rclpy.spin(cls.node)

    @classmethod
    def supervise(cls):
        """Be the supervisor: a mode in which the arm may move."""
        state = SupervisorState(mode=SupervisorState.MODE_RUN, may_move=['arm'])
        cls.supervisor.publish(state)

    @classmethod
    def on_values(cls, msg):
        for name, given in zip(msg.joint_names, msg.interface_values, strict=True):
            for interface, value in zip(given.interface_names, given.values, strict=True):
                cls.value[f'{name}/{interface}'] = value

    @classmethod
    def on_inputs(cls, msg):
        cls.inputs = msg

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name.endswith('/generator_server'):
                cls.server = status.message

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(f'{what}; {self.value}; {self.inputs}')

    def send(self, behavior):
        future = self.behaviors.send_goal_async(ExecuteBehavior.Goal(behavior=behavior))
        self.wait(future.done, 'no answer to the goal')
        self.assertTrue(future.result().accepted)
        return future.result()

    def result(self, handle, timeout=20.0):
        future = handle.get_result_async()
        self.wait(future.done, 'no result', timeout)
        return future.result()

    def set(self, values, duration=0.0):
        """Set inputs, and return the answer."""
        self.assertTrue(self.setter.wait_for_service(10.0))
        request = SetInputs.Request(
            inputs=list(values), values=[float(v) for v in values.values()], duration=duration
        )
        future = self.setter.call_async(request)
        self.wait(future.done, 'no answer')
        return future.result()

    def running(self):
        return self.inputs.behavior if self.inputs else None

    def setUp(self):
        self.assertTrue(self.behaviors.wait_for_server(20.0))
        self.wait(lambda: ELBOW in self.value, 'no robot', 20.0)
        self.wait(lambda: self.server, 'the server is not ready', 20.0)
        home = self.result(self.send('home'))
        self.assertEqual(home.status, GoalStatus.STATUS_SUCCEEDED, home.result.message)
        self.wait(lambda: self.running() == '', 'home has no inputs, yet they are not empty')

    def start_manual(self):
        manual = self.send('manual')
        self.wait(lambda: self.running() == 'manual', 'the inputs of manual are not published')

        def stop():
            manual.cancel_goal_async()
            self.result(manual)

        self.addCleanup(stop)
        return manual

    def test_the_inputs_are_published_and_reached(self):
        self.start_manual()
        self.assertEqual(list(self.inputs.inputs), [ELBOW, WIDTH, CURRENT])
        self.assertTrue(all(math.isnan(target) for target in self.inputs.targets))
        answer = self.set({ELBOW: 0.8, WIDTH: 0.0002}, 1.0)
        self.assertTrue(answer.success, answer.message)
        self.assertEqual(list(self.inputs.targets[:2]), [0.8, 0.0002])
        self.wait(lambda: abs(self.value[ELBOW] - 0.8) < CLOSE, 'the elbow does not get there')
        self.wait(lambda: abs(self.value[WIDTH] - 0.0002) < NEAR, 'the width does not get there')

    def test_a_jump_is_followed_and_does_not_fail(self):
        manual = self.start_manual()
        answer = self.set({ELBOW: 1.4})  # 1.3 rad at once
        self.assertTrue(answer.success, answer.message)
        self.wait(lambda: abs(self.value[ELBOW] - 1.4) < CLOSE, 'the elbow does not get there')
        time.sleep(0.5)
        self.assertEqual(manual.status, GoalStatus.STATUS_EXECUTING)

    def test_a_value_outside_the_range_is_kept_inside(self):
        self.start_manual()
        self.assertTrue(self.set({WIDTH: 0.01}, 0.2).success)
        self.wait(lambda: abs(self.value[WIDTH] - 0.0003) < NEAR, 'it is not at the limit')

    def test_what_cannot_be_done_is_refused_and_nothing_is_set(self):
        answer = self.set({ELBOW: 0.5})
        self.assertFalse(answer.success)
        self.assertIn('no behavior that takes inputs runs', answer.message)
        self.start_manual()
        for values, duration, why in (
            ({}, 0.0, 'it needs inputs'),
            ({ELBOW: 0.5, 'knee/position': 0.1}, 0.0, 'knee/position is not an input of manual'),
            ({ELBOW: 0.5, WIDTH: float('nan')}, 0.0, 'not a number'),
            ({ELBOW: 0.5}, -1.0, 'negative'),
        ):
            answer = self.set(values, duration)
            self.assertFalse(answer.success, values)
            self.assertIn(why, answer.message)
        self.assertTrue(math.isnan(self.inputs.targets[0]))
        time.sleep(0.5)
        self.assertAlmostEqual(self.value[ELBOW], 0.1, delta=CLOSE)

    def test_a_behavior_that_replaces_it_ends_the_values_that_are_no_joint(self):
        manual = self.send('manual')
        self.wait(lambda: self.running() == 'manual', 'the inputs of manual are not published')
        self.assertTrue(self.set({WIDTH: 0.0002}, 0.2).success)
        self.wait(lambda: abs(self.value[WIDTH] - 0.0002) < NEAR, 'the width does not get there')
        flex = self.send('flex')
        self.assertEqual(self.result(manual).status, GoalStatus.STATUS_ABORTED)
        self.wait(lambda: self.running() == '', 'the inputs of manual stay')
        self.wait(lambda: self.value[WIDTH] == 0.0, 'the stimulation goes on')
        self.assertEqual(self.result(flex).status, GoalStatus.STATUS_SUCCEEDED)
