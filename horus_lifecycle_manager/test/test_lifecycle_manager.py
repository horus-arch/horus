"""The lifecycle manager with three simulated sensors, one of which is not there at the start."""

import contextlib
import os
from pathlib import Path
import signal
import threading
import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from lifecycle_msgs.msg import TransitionEvent
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter

from horus_msgs.msg import StoppedNodes
from horus_msgs.srv import ManageLifecycleNodes

EMG, IMUS, INSOLES = '/sensors/emg', '/sensors/imus', '/sensors/insoles'
NODES = [EMG, IMUS, INSOLES]  # the order in which they are brought up
MANAGER = '/horus/lifecycle_manager'
GHOSTS = ['/sensors/ghost_1', '/sensors/ghost_2', '/sensors/ghost_3']  # never there
WAIT = 1.0  # service_timeout of the manager of the ghosts [s]
SLOW = '/sensors/slow'  # it needs three times as long to connect as its manager waits
DYING = '/sensors/dying'  # it needs longer than the test, and its program is killed meanwhile
Command = ManageLifecycleNodes.Request


def generate_test_description():
    def sensor(name, **more):
        return Node(
            package='horus_sim',
            executable=name,
            name=name,
            namespace='/sensors',
            **more,
        )

    manager = Node(
        package='horus_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        namespace='/horus',
        parameters=[{'node_names': NODES}],
        output='screen',
    )
    ghosts = Node(
        package='horus_lifecycle_manager',
        executable='lifecycle_manager',
        name='ghost_manager',
        namespace='/horus',
        parameters=[{'node_names': GHOSTS, 'autostart': False, 'service_timeout': WAIT}],
    )
    slow_manager = Node(
        package='horus_lifecycle_manager',
        executable='lifecycle_manager',
        name='slow_manager',
        namespace='/horus',
        parameters=[{'node_names': [SLOW], 'autostart': False, 'transition_timeout': WAIT}],
    )
    slow = Node(
        package='horus_sim',
        executable='emg',
        name='slow',
        namespace='/sensors',
        parameters=[{'connect_time': 3 * WAIT}],
    )
    dying_manager = Node(
        package='horus_lifecycle_manager',
        executable='lifecycle_manager',
        name='dying_manager',
        namespace='/horus',
        parameters=[{'node_names': [DYING], 'autostart': False}],
    )
    dying = Node(
        package='horus_sim',
        executable='emg',
        name='dying',
        namespace='/sensors',
        parameters=[{'connect_time': 100.0}],
        respawn=True,
        respawn_delay=0.5,
    )
    return LaunchDescription(
        [
            slow,
            slow_manager,
            dying,
            dying_manager,
            sensor('emg'),
            ghosts,
            sensor('imus', parameters=[{'present': False}]),  # it is not there at the start
            sensor('insoles', respawn=True, respawn_delay=1.0),  # it starts again when it dies
            manager,
            launch_testing.actions.ReadyToTest(),
        ]
    )


def process(name, node=''):
    """Pid of a program that this test started, for one of its nodes when there are more."""
    for entry in Path('/proc').iterdir():
        with contextlib.suppress(OSError, ValueError, IndexError):
            parent = int((entry / 'stat').read_text().rsplit(')', 1)[1].split()[1])
            program, *given = (entry / 'cmdline').read_bytes().decode().split('\0')
            if parent != os.getpid() or Path(program).name != name:
                continue
            if not node or f'__node:={node}' in given:
                return int(entry.name)
    return None


class TestLifecycleManager(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_lifecycle_manager')
        cls.events = []  # (node, state reached), in the order in which they happened
        cls.timed = []  # the same with the time at which each was sent [ns]
        cls.status = DiagnosticStatus(level=DiagnosticStatus.STALE)
        cls.reports = []  # every message of the manager since a test cleared it
        cls.stopped = None  # what the manager says that the operator stopped
        cls.sensors = {}  # the last report of each sensor, by its name
        for name in NODES:
            node.create_subscription(
                TransitionEvent,
                f'{name}/transition_event',
                lambda msg, info, name=name: cls.on_event(name, msg, info),
                10,
            )
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        node.create_subscription(StoppedNodes, f'{MANAGER}/stopped', cls.on_stopped, 10)
        cls.manager = node.create_client(ManageLifecycleNodes, f'{MANAGER}/manage_nodes')
        cls.ghosts = node.create_client(ManageLifecycleNodes, '/horus/ghost_manager/manage_nodes')
        cls.slow = node.create_client(ManageLifecycleNodes, '/horus/slow_manager/manage_nodes')
        cls.dying = node.create_client(ManageLifecycleNodes, '/horus/dying_manager/manage_nodes')
        cls.states = {
            name: node.create_client(GetState, f'{name}/get_state') for name in [*NODES, SLOW]
        }
        cls.imus = node.create_client(SetParameters, f'{IMUS}/set_parameters')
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
    def on_event(cls, name, msg, info):
        """Note a state that a node reached.

        The events of two nodes come by two topics, and under load they do not always arrive in
        the order in which they happened: they are put in order by the time at which each was
        sent. The time inside the message is not used: nothing fills it.
        """
        if msg.goal_state.label in ('unconfigured', 'inactive', 'active', 'finalized'):
            cls.timed.append((info['source_timestamp'], name, msg.goal_state.label))
            cls.timed.sort(key=lambda event: event[0])
            cls.events[:] = [(node, label) for _, node, label in cls.timed]

    @classmethod
    def on_stopped(cls, msg):
        cls.stopped = list(msg.nodes)

    def forget(self):
        """Begin a new list of events."""
        self.timed.clear()
        self.events.clear()

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == MANAGER:
                cls.status = status
                cls.reports.append(status.message)
            elif status.name in NODES:
                cls.sensors[status.name] = status

    def wait(self, done, what, timeout=20.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(f'{what}; {self.status.message}; {self.events}')

    def call(self, client, request, timeout=30.0):
        self.assertTrue(client.wait_for_service(20.0))
        future = client.call_async(request)
        self.wait(future.done, 'no answer', timeout)
        return future.result()

    def state(self, name):
        """Return the state of a node, as the node says it."""
        return self.call(self.states[name], GetState.Request()).current_state.label

    def manage(self, command, node=''):
        """Ask the manager. Return what it answers that failed, or nothing."""
        answer = self.call(self.manager, Command(command=command, node=node))
        self.assertEqual(answer.success, not answer.message)
        return answer.message

    def plug(self, present):
        """Put the cable of the inertial sensors in, or pull it out."""
        value = Parameter('present', value=present).to_parameter_msg()
        answer = self.call(self.imus, SetParameters.Request(parameters=[value]))
        self.assertTrue(answer.results[0].successful)

    def wait_report(self, level, text=''):
        self.wait(
            lambda: self.status.level == level and text in self.status.message,
            f'the manager does not report {text!r}',
        )

    def test_1_a_sensor_that_is_not_there_does_not_stop_the_others(self):
        self.wait_report(DiagnosticStatus.ERROR, f'{IMUS}: it cannot be configured')
        self.assertEqual(self.state(EMG), 'active')
        self.assertEqual(self.state(IMUS), 'unconfigured')
        self.assertEqual(self.state(INSOLES), 'active')
        values = {value.key: value.value for value in self.status.values}
        self.assertEqual(values, {EMG: 'active', IMUS: 'unconfigured', INSOLES: 'active'})
        # a sensor that sends reports its rate, and one that is not there reports nothing
        self.wait(lambda: EMG in self.sensors and INSOLES in self.sensors, 'no report of a sensor')
        self.assertEqual(self.sensors[EMG].level, DiagnosticStatus.OK)
        self.assertEqual(self.sensors[EMG].message, 'sending 50 messages per second')
        self.assertNotIn(IMUS, self.sensors)

    def test_2_a_new_start_brings_up_only_what_is_missing(self):
        self.wait_report(DiagnosticStatus.ERROR)
        self.assertIn(f'{IMUS}: it cannot be configured', self.manage(Command.STARTUP))
        self.forget()
        self.plug(True)
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.assertEqual(self.state(IMUS), 'active')
        self.wait_report(DiagnosticStatus.OK, '3 of 3 nodes are active')
        # the two that worked were not touched
        self.assertEqual(self.events, [(IMUS, 'inactive'), (IMUS, 'active')])

    def test_3_up_in_the_order_of_the_list_and_down_in_the_reverse(self):
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.forget()
        self.assertEqual(self.manage(Command.RESET), '')
        self.wait(lambda: len(self.events) == 6, 'not every node was reset')
        down = ('inactive', 'unconfigured')
        expected = [(name, state) for name in reversed(NODES) for state in down]
        self.assertTrue(all(stamp > 0 for stamp, _, _ in self.timed), 'an event has no time')
        self.assertEqual(self.events, expected)
        self.wait_report(DiagnosticStatus.WARN, '0 of 3 nodes are active, as the operator asked')

        self.forget()
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.wait(lambda: len(self.events) == 6, 'not every node was started')
        # every node connects before the first one starts to send
        self.assertEqual(
            self.events, [(name, state) for state in ('inactive', 'active') for name in NODES]
        )
        self.wait_report(DiagnosticStatus.OK)

    def test_4_one_node_alone(self):
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.forget()
        self.wait(lambda: self.stopped == [], 'the manager does not say that nothing is stopped')
        self.assertEqual(self.manage(Command.PAUSE, EMG), '')
        self.wait(lambda: self.stopped == [EMG], 'the manager does not say what is stopped', 0.5)
        self.assertEqual(self.state(EMG), 'inactive')
        self.wait_report(DiagnosticStatus.WARN, '2 of 3 nodes are active, as the operator asked')
        self.assertEqual(self.manage(Command.RESUME, EMG), '')
        self.wait(lambda: self.stopped == [], 'the manager still says that it is stopped', 0.5)
        self.assertEqual(self.state(EMG), 'active')
        self.assertEqual(self.events, [(EMG, 'inactive'), (EMG, 'active')])

        self.assertIn('/sensors/x is not a node', self.manage(Command.STARTUP, '/sensors/x'))
        self.assertIn('no command 9', self.manage(9))
        self.assertEqual(self.events, [(EMG, 'inactive'), (EMG, 'active')])

    def test_5_a_node_that_died_and_was_started_again_is_brought_up(self):
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.wait_report(DiagnosticStatus.OK)
        self.forget()
        self.reports.clear()
        os.kill(process('insoles'), signal.SIGKILL)
        missed = f'{INSOLES}: it does not answer'
        self.wait(lambda: missed in self.reports, 'the manager did not miss the node')
        self.assertEqual(self.stopped, [])  # nobody asked for that
        self.wait_report(DiagnosticStatus.OK, '3 of 3 nodes are active')
        self.assertEqual(self.state(INSOLES), 'active')
        self.assertEqual(self.events, [(INSOLES, 'inactive'), (INSOLES, 'active')])

    def test_5_b_a_node_that_lost_its_sensor_closes_and_waits_for_the_operator(self):
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.wait_report(DiagnosticStatus.OK)
        self.forget()
        self.plug(False)
        self.wait(lambda: self.events, 'the node did not see that its sensor is gone')
        self.assertEqual(self.events[0], (IMUS, 'unconfigured'))  # through on_error, in one step
        gone = 'the sensor is gone'
        self.wait(lambda: self.sensors[IMUS].message == gone, 'the node does not say it')
        # the manager tries once, says what happened and leaves the rest to the operator
        lost = f'{IMUS}: it stopped without a request, and it cannot be configured'
        self.wait_report(DiagnosticStatus.ERROR, lost)
        self.assertEqual(self.state(IMUS), 'unconfigured')
        self.assertEqual({name for name, _ in self.events}, {IMUS})  # the others go on
        self.plug(True)
        self.assertEqual(self.manage(Command.STARTUP), '')
        self.wait_report(DiagnosticStatus.OK, '3 of 3 nodes are active')

    def test_6_nodes_that_are_not_there_do_not_wait_one_after_the_other(self):
        start = time.monotonic()
        answer = self.call(self.ghosts, Command(command=Command.STARTUP))
        took = time.monotonic() - start
        self.assertFalse(answer.success)
        for name in GHOSTS:
            self.assertIn(f'{name}: it does not answer', answer.message)
        self.assertLess(took, 2 * WAIT, 'each node waited by itself')

    def test_7_a_sensor_that_connects_too_slowly_is_up_with_the_next_start(self):
        answer = self.call(self.slow, Command(command=Command.STARTUP))
        self.assertIn(
            f'{SLOW}: it cannot be configured within 1 s (transition_timeout)', answer.message
        )
        self.wait(lambda: self.state(SLOW) == 'inactive', 'it did not connect at all')
        self.assertTrue(self.call(self.slow, Command(command=Command.STARTUP)).success)
        self.assertEqual(self.state(SLOW), 'active')

    def test_8_a_sensor_that_dies_while_it_connects_holds_nobody_up(self):
        self.assertTrue(self.dying.wait_for_service(10.0))
        future = self.dying.call_async(Command(command=Command.STARTUP))
        time.sleep(2.0)  # it connects now
        self.assertFalse(future.done())
        os.kill(process('emg', 'dying'), signal.SIGKILL)  # and it is started again
        self.wait(future.done, 'its manager waits for the dead one')
        why = future.result().message
        self.assertIn(f'{DYING}: it cannot be configured: its program ended', why)

    def test_9_shutdown(self):
        self.assertEqual(self.manage(Command.SHUTDOWN), '')
        for name in NODES:
            self.assertEqual(self.state(name), 'finalized')
        self.wait_report(DiagnosticStatus.WARN, '0 of 3 nodes are active, as the operator asked')
