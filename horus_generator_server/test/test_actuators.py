"""The actuators of a device go on and off, after a failure, a stop or a restart of the server."""

import contextlib
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from controller_manager_msgs.srv import (
    ListControllers,
    ListHardwareComponents,
    SetHardwareComponentState,
)
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node, PushROSNamespace
from launch_ros.parameter_descriptions import ParameterValue
import launch_testing.actions
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from horus_msgs.action import ExecuteBehavior
from horus_msgs.msg import DeviceState, SupervisorState
from horus_msgs.srv import SwitchDevice

DEVICE = '/devices/exo'
MANAGER = f'{DEVICE}/controller_manager'
SHARE = Path(get_package_share_directory('horus_sim'))
SAFETY = 'safety_controller'
# as `start` of a setup; the injector makes the device fail, and needs its actuators
START = ['joint_state_broadcaster', SAFETY, 'fault_injector']
AFTER = 1.0  # `off_after_stop` [s]
FAULT, LINK, FAULT_THAT_STAYS = 1.0, 2.0, 11.0  # what the injector does
ACTIVE, INACTIVE, CLOSED = 'active', 'inactive', 'unconfigured'
Order = SwitchDevice.Request


def generate_test_description():
    config = [str(SHARE / 'config' / name) for name in ('controllers.yaml', f'{SAFETY}.yaml')]
    description = Command(['xacro ', str(SHARE / 'urdf' / 'exo.urdf.xacro'), ' hw:=loopback'])

    def spawner(*arguments):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[*arguments, '--param-file', config[0], '--param-file', config[1]],
        )

    manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[config[0], {'hardware_components_initial_state': {'inactive': ['exo']}}],
    )
    return LaunchDescription(
        [
            PushROSNamespace(DEVICE),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
            ),
            manager,
            spawner('joint_state_broadcaster'),
            spawner(SAFETY, 'fault_injector', '--inactive'),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {'manager': manager}


class Server:
    """The generator server as a program of its own, so that it can die and start again."""

    def __init__(self, node):
        self.get = node.create_client(GetState, f'{DEVICE}/generator_server/get_state')
        self.change = node.create_client(ChangeState, f'{DEVICE}/generator_server/change_state')
        self.process = None

    def start(self, after=AFTER, controllers=START):
        """Start it, and make it active, as the lifecycle manager does."""
        folder = Path(get_package_prefix('horus_generator_server'))
        program = folder / 'lib' / 'horus_generator_server' / 'generator_server'
        settings = ['-r', f'__ns:={DEVICE}', '-p', f'off_after_stop:={after}']
        settings += ['-p', f'start_controllers:=[{", ".join(controllers)}]']
        settings += ['--params-file', str(SHARE / 'config' / 'behaviors.yaml')]
        self.process = subprocess.Popen([str(program), '--ros-args', *settings])
        next_step = {
            State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
            State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE,
        }
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            answer = self.ask(self.get, GetState.Request())
            state = answer.current_state.id if answer else State.PRIMARY_STATE_UNKNOWN
            if state == State.PRIMARY_STATE_ACTIVE:
                return
            if state in next_step:
                step = Transition(id=next_step[state])
                self.ask(self.change, ChangeState.Request(transition=step))
        raise AssertionError('the generator server does not start')

    def ask(self, client, request):
        """Ask, or return None: a request to the server that died is lost, so it asks again."""
        future = client.call_async(request)
        end = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        return future.result() if future.done() else None

    def die(self):
        """Kill it: it tells nobody."""
        if self.process:
            self.process.kill()
            self.process.wait(10.0)


class TestActuators(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_actuators', namespace=DEVICE)
        cls.device = DeviceState()
        cls.states = []  # every other state since the last look, with its reason
        cls.joints = 0  # messages with their positions
        cls.mode = SupervisorState.MODE_RUN
        node.create_subscription(DeviceState, 'generator_server/state', cls.on_state, 10)
        node.create_subscription(JointState, 'joint_states', cls.on_joints, 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        cls.injector = node.create_publisher(Float64MultiArray, 'fault_injector/commands', 10)
        node.create_timer(0.05, cls.supervise)
        cls.behaviors = ActionClient(node, ExecuteBehavior, 'generator_server/execute_behavior')
        cls.switch = node.create_client(SwitchDevice, 'generator_server/switch_device')
        cls.controllers = node.create_client(ListControllers, f'{MANAGER}/list_controllers')
        cls.hardware = node.create_client(
            ListHardwareComponents, f'{MANAGER}/list_hardware_components'
        )
        cls.set_hardware = node.create_client(
            SetHardwareComponentState, f'{MANAGER}/set_hardware_component_state'
        )
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()
        cls.server = Server(node)
        cls.addClassCleanup(cls.server.die)  # also when the start fails
        cls.server.start()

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
        """Be the supervisor: say the mode, in which the device may move."""
        cls.supervisor.publish(SupervisorState(mode=cls.mode, may_move=['exo']))

    @classmethod
    def on_state(cls, msg):
        cls.device = msg
        if not cls.states or cls.states[-1] != (msg.state, msg.reason):
            cls.states.append((msg.state, msg.reason))

    @classmethod
    def on_joints(cls, msg):
        cls.joints += 1

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.states[-5:]}')

    def wait_state(self, state, reason=None, timeout=10.0):
        self.wait(
            lambda: self.device.state == state and reason in (None, self.device.reason),
            f'not {state} {reason or ""}',
            timeout,
        )

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(20.0))
        future = client.call_async(request)
        self.wait(future.done, 'no answer', 20.0)
        return future.result()

    def ask(self, command):
        """Ask as the supervisor does, and return why it did not work, and what it changed."""
        answer = self.call(self.switch, Order(command=command))
        self.assertEqual(answer.success, not answer.message)
        return answer.message, answer.changed

    def seen(self):
        """What the controller manager says: the state of the hardware, and what is active."""
        hardware = self.call(self.hardware, ListHardwareComponents.Request()).component
        controllers = self.call(self.controllers, ListControllers.Request()).controller
        return hardware[0].state.label, sorted(c.name for c in controllers if c.state == ACTIVE)

    def run_behavior(self, name='home'):
        """Run a behavior to its end, and return why it failed."""
        self.assertTrue(self.behaviors.wait_for_server(20.0))
        future = self.behaviors.send_goal_async(ExecuteBehavior.Goal(behavior=name))
        self.wait(future.done, 'no answer to the goal')
        self.assertTrue(future.result().accepted)
        future = future.result().get_result_async()
        self.wait(future.done, 'no result', 20.0)
        self.assertEqual(
            future.result().status == GoalStatus.STATUS_SUCCEEDED,
            not future.result().result.message,
        )
        return future.result().result.message

    def assert_measures(self):
        """The positions still arrive."""
        before = self.joints
        self.wait(lambda: self.joints > before + 20, 'the joints are silent', 2.0)

    def assert_without_power(self):
        self.assertEqual(self.seen(), (INACTIVE, ['joint_state_broadcaster']))
        self.assert_measures()

    def fail_with(self, fault, state):
        """Make the hardware fail while its actuators are on."""
        self.injector.publish(Float64MultiArray(data=[fault]))
        self.wait_state(DeviceState.STATE_FAILED, f"the hardware 'exo' is {state}")

    def actuators_on(self):
        """Switch the actuators on, and wait until the device works."""
        self.assertEqual(self.ask(Order.COMMAND_ACTUATORS_ON), ('', True))
        self.wait_state(DeviceState.STATE_READY)
        self.assertEqual(self.seen(), (ACTIVE, sorted(START)))

    def restart(self, after=AFTER):
        """The server dies and starts again. It switches nothing."""
        before = self.seen()
        self.server.die()
        self.states.clear()
        type(self).device = DeviceState()
        self.server.start(after)
        self.wait(lambda: self.device.state != DeviceState.STATE_STARTING, 'it only starts')
        self.assertEqual(self.seen(), before)
        return self.device.state, self.device.reason

    def setUp(self):
        """Every test begins with the actuators off."""
        type(self).mode = SupervisorState.MODE_RUN
        self.wait(
            lambda: self.call(self.controllers, ListControllers.Request()).controller[2:],
            'the controllers are not loaded',
            40.0,
        )
        self.wait(lambda: self.device.state != DeviceState.STATE_STARTING, 'it only starts', 40.0)
        if self.device.state == DeviceState.STATE_OFF:
            self.assertEqual(self.ask(Order.COMMAND_ON)[0], '')
        else:
            self.assertEqual(self.ask(Order.COMMAND_ACTUATORS_OFF)[0], '')
            self.ask(Order.COMMAND_RECOVER)
        self.wait_state(DeviceState.STATE_ACTUATORS_OFF)
        self.states.clear()

    def test_a_without_power_it_measures_and_does_not_move(self):
        self.assertEqual(self.device.reason, 'the actuators are off')
        self.assert_without_power()
        self.assertEqual(self.run_behavior(), 'the actuators are off')
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', False))
        self.assert_without_power()

    def test_it_only_starts_until_its_controllers_are_loaded(self):
        # else the actuators would be switched on without the safety controller, which fails
        self.server.die()
        self.server.start(controllers=[*START, 'late_controller'])
        self.wait_state(
            DeviceState.STATE_STARTING, 'its controller late_controller is not loaded yet'
        )
        self.assertEqual(
            self.restart(), (DeviceState.STATE_ACTUATORS_OFF, 'the actuators are off')
        )

    def test_the_actuators_go_on_and_off(self):
        self.actuators_on()
        self.assertEqual(self.run_behavior(), '')
        self.assertEqual(self.ask(Order.COMMAND_ACTUATORS_ON), ('', False))
        self.assertEqual(self.ask(Order.COMMAND_ACTUATORS_OFF), ('', True))
        self.wait_state(DeviceState.STATE_ACTUATORS_OFF)
        self.assert_without_power()
        failed = [state for state in self.states if state[0] == DeviceState.STATE_FAILED]
        self.assertEqual(failed, [])  # nothing that is switched on purpose looks like a failure

    def test_the_link_goes_off_and_on(self):
        self.actuators_on()
        self.assertEqual(self.ask(Order.COMMAND_OFF), ('', True))
        self.wait_state(DeviceState.STATE_OFF)
        self.assertEqual(self.seen(), (CLOSED, []))
        self.assertEqual(
            self.ask(Order.COMMAND_ACTUATORS_ON), ('the device is switched off', False)
        )
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', False))
        self.assertEqual(self.run_behavior(), 'the device is switched off')
        self.assertEqual(self.ask(Order.COMMAND_ON), ('', True))
        self.wait_state(DeviceState.STATE_ACTUATORS_OFF)
        self.assert_without_power()

    def test_a_failure_with_the_actuators_on(self):
        self.actuators_on()
        for fault, state in ((FAULT, INACTIVE), (LINK, CLOSED)):
            with self.subTest(state=state):
                self.fail_with(fault, state)
                self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', True))
                self.wait_state(DeviceState.STATE_READY)
                self.assertEqual(self.seen(), (ACTIVE, sorted(START)))
                self.assertEqual(self.run_behavior(), '')

    def test_a_reset_that_fails_leaves_the_actuators_off(self):
        self.actuators_on()
        self.fail_with(FAULT_THAT_STAYS, INACTIVE)
        problem, _ = self.ask(Order.COMMAND_RECOVER)
        self.assertEqual(problem, "the hardware 'exo' cannot be activated")
        self.assert_without_power()
        self.wait_state(DeviceState.STATE_FAILED, "the hardware 'exo' is inactive")
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', True))  # it works the second time
        self.wait_state(DeviceState.STATE_READY)

    def test_a_link_lost_without_power_comes_back_without_power(self):
        request = SetHardwareComponentState.Request(name='exo')
        request.target_state = State(id=State.PRIMARY_STATE_UNCONFIGURED)
        self.assertTrue(self.call(self.set_hardware, request).ok)
        self.wait_state(DeviceState.STATE_FAILED, "the hardware 'exo' is unconfigured")
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', True))
        self.wait_state(DeviceState.STATE_ACTUATORS_OFF)
        self.assert_without_power()

    def test_the_server_starts_again_in_each_state(self):
        self.assertEqual(
            self.restart(), (DeviceState.STATE_ACTUATORS_OFF, 'the actuators are off')
        )

        self.assertEqual(self.ask(Order.COMMAND_OFF), ('', True))
        self.assertEqual(self.restart(), (DeviceState.STATE_OFF, 'switched off'))
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', False))

        self.assertEqual(self.ask(Order.COMMAND_ON), ('', True))
        self.actuators_on()
        self.assertEqual(self.restart()[0], DeviceState.STATE_READY)
        self.assertEqual(self.run_behavior(), '')

        # nobody saw these two fail, so a reset gives no power
        self.fail_with(FAULT, INACTIVE)
        self.assertEqual(self.restart()[0], DeviceState.STATE_ACTUATORS_OFF)
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', False))
        self.actuators_on()
        self.fail_with(LINK, CLOSED)
        self.assertEqual(self.restart()[0], DeviceState.STATE_OFF)
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', False))

    def test_the_server_dies_while_the_actuators_go_on(self):
        for delay in (0.0, 0.002, 0.005, 0.01, 0.02, 0.05):
            with self.subTest(delay=delay):
                self.switch.call_async(Order(command=Order.COMMAND_ACTUATORS_ON))
                time.sleep(delay)
                self.server.die()
                time.sleep(0.5)  # for the controller manager to do what it was asked
                self.server.start()
                time.sleep(1.0)
                hardware, _ = self.seen()
                if hardware == ACTIVE:  # it does not say that they are off
                    self.assertNotEqual(self.device.state, DeviceState.STATE_ACTUATORS_OFF)
                self.assertEqual(self.ask(Order.COMMAND_ACTUATORS_OFF)[0], '')
                self.wait_state(DeviceState.STATE_ACTUATORS_OFF)
                self.assert_without_power()

    def test_a_stop_that_lasts_switches_the_actuators_off(self):
        self.actuators_on()
        type(self).mode = SupervisorState.MODE_EMERGENCY_STOP
        self.wait_state(DeviceState.STATE_STOPPED)
        stopped = time.monotonic()
        reason = f'the actuators went off {AFTER} s after the stop'
        self.wait_state(DeviceState.STATE_ACTUATORS_OFF, reason)
        self.assertAlmostEqual(time.monotonic() - stopped, AFTER, delta=0.4)
        self.assert_without_power()

        # the reset gives no power, and says why there is none
        self.assertEqual(self.ask(Order.COMMAND_RECOVER), ('', False))
        type(self).mode = SupervisorState.MODE_STANDBY
        time.sleep(0.5)
        expected = (DeviceState.STATE_ACTUATORS_OFF, reason)
        self.assertEqual((self.device.state, self.device.reason), expected)

        # with power again the stop of before is over
        self.actuators_on()
        time.sleep(AFTER + 1.5)
        self.assertEqual(self.device.state, DeviceState.STATE_READY)
        type(self).mode = SupervisorState.MODE_RUN
        self.assertEqual(self.run_behavior(), '')

    def test_a_stop_from_before_does_not_switch_new_actuators_off(self):
        """As in a reset: the mode changes a moment after the actuators are on."""
        self.addCleanup(self.restart)
        self.restart(after=0.0)
        type(self).mode = SupervisorState.MODE_EMERGENCY_STOP
        self.assertEqual(self.ask(Order.COMMAND_ACTUATORS_ON), ('', True))
        self.wait_state(DeviceState.STATE_STOPPED)
        time.sleep(0.3)
        type(self).mode = SupervisorState.MODE_RUN
        self.wait_state(DeviceState.STATE_READY)
        type(self).mode = SupervisorState.MODE_EMERGENCY_STOP
        self.wait_state(DeviceState.STATE_ACTUATORS_OFF, None, 0.8)
        type(self).mode = SupervisorState.MODE_RUN

    def test_z_its_program_ends(self, manager):
        """Last (by name): the controller manager does not come back."""
        self.actuators_on()
        os.kill(manager.process_details['pid'], signal.SIGTERM)
        self.wait_state(
            DeviceState.STATE_FAILED,
            'its program (ros2_control_node) ended: start the setup again',
            20.0,
        )
        problem, changed = self.ask(Order.COMMAND_RECOVER)
        self.assertIn('ended: start the setup again', problem)
        self.assertFalse(changed)
