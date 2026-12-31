"""The arm with the safety controller: a joint, and a command that is not a joint.

The arm has a stimulation channel, whose pulse width is a command with a range from the settings.
The test is the supervisor and the generator, and reads back what the device was told.
"""

import atexit
import math
from pathlib import Path
import shutil
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import DynamicJointState, InterfaceValue
from controller_manager_msgs.srv import SwitchController
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing.actions
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter

from horus_msgs.msg import EmergencyStop, SupervisorState

ELBOW = ('right_elbow_sagittal', 'position')
CHANNEL = ('right_biceps_brachii', 'pulse_width')
MOST = 0.0003  # the longest pulse that the settings allow [s]
WIDTH = 0.0002  # a pulse inside the range [s]

STANDBY = SupervisorState.MODE_STANDBY
RUN = SupervisorState.MODE_RUN
EMERGENCY_STOP = SupervisorState.MODE_EMERGENCY_STOP


def describe(on_stop):
    """Start the arm with the safety controller, and this stop setting of its channel.

    The channel is first in the list of commands: a command that has no position to read must not
    shift the positions of the joints that follow it.
    """
    config = Path(tempfile.mkdtemp()) / 'safety.yaml'
    atexit.register(shutil.rmtree, config.parent, ignore_errors=True)
    config.write_text(f"""
/**/safety_controller:
  ros__parameters:
    type: horus_control/SafetyController
    commands: [{'/'.join(CHANNEL)}, {'/'.join(ELBOW)}]
    {'/'.join(CHANNEL)}: {{min: 0.0, max: {MOST}, on_stop: {on_stop}}}
    {'/'.join(ELBOW)}: {{on_stop: keep}}
""")
    share = get_package_share_directory('horus_sim')
    robot = IncludeLaunchDescription(
        f'{share}/launch/arm.launch.py',
        launch_arguments={
            'controller': 'safety_controller',
            'controller_config': str(config),
        }.items(),
    )
    return LaunchDescription([robot, launch_testing.actions.ReadyToTest()])


class Stops(unittest.TestCase):
    """What a command that is no joint does after a stop. A test file sets its setting, `STOP`."""

    STOP = 0.0

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_channel', namespace='/devices/arm')
        cls.value = {}  # by name and interface, of the last message
        cls.first = None  # the pulse width before the test sent anything
        cls.status = None
        node.create_subscription(DynamicJointState, 'dynamic_joint_states', cls.on_values, 10)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.reference = node.create_publisher(DynamicJointState, 'safety_controller/reference', 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        cls.button = node.create_publisher(EmergencyStop, '/horus/supervisor/estop', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_values(cls, msg):
        for name, given in zip(msg.joint_names, msg.interface_values, strict=True):
            for interface, value in zip(given.interface_names, given.values, strict=True):
                cls.value[name, interface] = value
        if cls.first is None and CHANNEL in cls.value:
            cls.first = cls.value[CHANNEL]

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/devices/arm/safety_controller':
                cls.status = status

    @property
    def width(self):
        return self.value[CHANNEL]

    @property
    def elbow(self):
        return self.value[ELBOW]

    def play(self, seconds, mode=None, width=None, elbow=None, moves='arm'):
        """Be the supervisor and the generator at 100 Hz; None is silence, or a value left out."""
        wanted = [(CHANNEL, width), (ELBOW, elbow)]
        wanted = [(name, value) for name, value in wanted if value is not None]
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            if mode is not None:
                self.supervisor.publish(SupervisorState(mode=mode, may_move=[moves]))
            if wanted:
                msg = DynamicJointState()
                for (name, interface), value in wanted:
                    msg.joint_names.append(name)
                    msg.interface_values.append(
                        InterfaceValue(interface_names=[interface], values=[value])
                    )
                self.reference.publish(msg)
            until = time.monotonic() + 0.01
            while time.monotonic() < until:
                rclpy.spin_once(self.node, timeout_sec=0.002)

    def end(self):
        """End the behavior."""
        self.reference.publish(DynamicJointState())

    def setUp(self):
        """Wait for the arm, then bring it to standby with the elbow straight and no pulse."""
        limit = time.monotonic() + 40.0
        while self.status is None or self.status.message.startswith('the control loop'):
            self.play(0.1, EMERGENCY_STOP)
            if time.monotonic() > limit:
                self.fail(f'the arm did not start: {self.status and self.status.message}')
        self.end()
        self.play(0.3, EMERGENCY_STOP)
        self.play(0.2, STANDBY)
        self.play(1.5, RUN, 0.0, 0.0)
        self.end()
        self.play(0.2, STANDBY)
        self.assertEqual(self.status.message, 'idle')
        self.assertAlmostEqual(self.elbow, 0.0, delta=0.01)
        self.assertEqual(self.width, 0.0)

    def stimulate(self):
        """Start a behavior that stimulates, and return while it does."""
        self.play(0.5, RUN, WIDTH)
        self.assertEqual(self.status.message, 'following the reference')
        self.assertAlmostEqual(self.width, WIDTH)

    def assert_stopped_value(self):
        """The channel has what its setting says for a stop: nothing, or what it had."""
        self.assertAlmostEqual(self.width, WIDTH if self.STOP == 'keep' else 0.0)

    def test_end_of_a_behavior(self):
        self.stimulate()
        self.end()
        self.play(0.5, RUN)
        self.assertEqual(self.status.message, 'idle')
        self.assert_stopped_value()
        self.play(0.5, RUN, 0.0001)  # the next behavior needs no reset
        self.assertAlmostEqual(self.width, 0.0001)

    def test_emergency_stop(self):
        self.stimulate()
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.play(0.5, RUN, 0.00025)
        self.assertEqual(self.status.message, 'stopped: emergency stop')
        self.assert_stopped_value()
        self.end()
        self.play(0.2, EMERGENCY_STOP)
        self.play(0.2, STANDBY)  # the reset
        self.assert_stopped_value()  # a reset changes nothing
        self.play(0.5, RUN, 0.0001)  # and it works again
        self.assertAlmostEqual(self.width, 0.0001)

    def test_lost_supervisor(self):
        self.stimulate()
        self.play(1.0, None, WIDTH)
        self.assertEqual(self.status.message, 'stopped: the supervisor was lost')
        self.assert_stopped_value()

    def test_lost_reference(self):
        self.stimulate()
        self.play(1.0, RUN)
        self.assertEqual(self.status.message, 'stopped: the reference was lost')
        self.assert_stopped_value()

    def switch(self, off=(), on=()):
        """Switch controllers off and on through the controller manager."""
        switch = self.node.create_client(SwitchController, 'controller_manager/switch_controller')
        try:
            self.assertTrue(switch.wait_for_service(10.0))
            request = SwitchController.Request(
                deactivate_controllers=list(off),
                activate_controllers=list(on),
                strictness=SwitchController.Request.STRICT,
            )
            done = switch.call_async(request)
            limit = time.monotonic() + 10.0
            while not done.done() and time.monotonic() < limit:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            self.assertTrue(done.done() and done.result().ok, f'the switch {off} {on} failed')
        finally:
            self.node.destroy_client(switch)

    def test_a_controller_that_is_switched_off_leaves_the_stop_value(self):
        self.stimulate()
        self.switch(off=['safety_controller'])
        self.addCleanup(self.switch, on=['safety_controller'])  # also when the test fails
        self.play(0.3, RUN, WIDTH)  # nothing reads it now
        self.assert_stopped_value()


class Channel(Stops):
    """And all that does not depend on its stop setting: one test file is enough."""

    def test_0_before_anything_is_commanded_it_is_zero(self):
        self.assertEqual(self.first, 0.0)

    def test_it_follows_inside_its_range(self):
        self.stimulate()
        self.play(0.3, RUN, 0.001)
        self.assertAlmostEqual(self.width, MOST)
        self.play(0.3, RUN, -0.001)
        self.assertEqual(self.width, 0.0)

    def test_a_mode_without_motion_and_a_device_that_is_not_listed(self):
        self.stimulate()
        self.play(0.5, STANDBY, 0.00025)
        self.assert_stopped_value()
        self.end()
        self.play(0.3, STANDBY)
        self.play(0.5, RUN, 0.00025, moves='other')  # another device may move, not this one
        self.assert_stopped_value()
        self.assertEqual(self.status.message, 'idle')

    def test_a_joint_and_a_channel_in_one_reference(self):
        self.play(1.5, RUN, WIDTH, 0.5)
        self.assertAlmostEqual(self.elbow, 0.5, delta=0.01)
        self.assertAlmostEqual(self.width, WIDTH)
        self.play(0.5, RUN, elbow=0.8)  # nobody gives the channel now: it rests, as in idle
        self.assertAlmostEqual(self.elbow, 0.8, delta=0.01)
        self.assert_stopped_value()
        self.end()
        self.play(0.5, STANDBY)
        self.assertAlmostEqual(self.elbow, 0.8, delta=0.01)  # the joint keeps its pose
        self.assert_stopped_value()

    def test_an_end_right_before_the_next_movement_is_not_lost(self):
        """An end and the reference of the next movement can reach the controller in one cycle."""
        for _ in range(5):  # each try sends both at once
            self.stimulate()
            self.end()
            self.play(0.3, RUN, elbow=0.2)  # the next movement leaves the channel out
            self.assert_stopped_value()

    def limit(self, value, command=CHANNEL, which='subject_max'):
        """Set a limit of the subject of a command, as the calibration of the device does."""
        client = self.node.create_client(SetParameters, 'safety_controller/set_parameters')
        try:
            self.assertTrue(client.wait_for_service(10.0))
            name = '/'.join(command) + '.' + which
            done = client.call_async(
                SetParameters.Request(parameters=[Parameter(name, value=value).to_parameter_msg()])
            )
            limit = time.monotonic() + 10.0
            while not done.done() and time.monotonic() < limit:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            return done.done() and done.result().results[0].successful
        finally:
            self.node.destroy_client(client)

    def test_the_limit_of_the_subject(self):
        try:
            self.assertTrue(self.limit(0.00015))
            self.play(0.5, RUN, WIDTH)
            self.assertAlmostEqual(self.width, 0.00015)  # the subject takes no more
            self.end()  # nothing is sent while the test waits for an answer
            self.play(0.2, STANDBY)
            self.assertFalse(self.limit(-0.0001))  # no range would be left
            self.assertTrue(self.limit(math.nan))  # no limit of a subject
            self.play(0.5, RUN, WIDTH)
            self.assertAlmostEqual(self.width, WIDTH)
        finally:
            self.limit(math.nan)

    def test_the_least_that_the_subject_takes(self):
        try:
            self.assertTrue(self.limit(0.3, ELBOW, 'subject_min'))
            self.play(2.0, RUN, elbow=0.1)  # it comes into the range slowly
            self.assertAlmostEqual(self.elbow, 0.3, delta=0.01)  # it bends no less
            self.end()
            self.play(0.2, STANDBY)
            self.assertFalse(self.limit(0.2, ELBOW))  # the most below the least: no range
            self.assertTrue(self.limit(math.nan, ELBOW, 'subject_min'))
            self.play(0.8, RUN, elbow=0.1)
            self.assertAlmostEqual(self.elbow, 0.1, delta=0.01)
        finally:
            self.limit(math.nan, ELBOW, 'subject_min')

    def test_wrong_references_are_ignored(self):
        self.play(0.3, RUN, float('nan'))
        self.assertEqual(self.width, 0.0)
        msg = DynamicJointState(joint_names=[CHANNEL[0]])
        msg.interface_values = [InterfaceValue(interface_names=['current'], values=[0.02])]
        for _ in range(20):  # a command that the settings do not have
            self.supervisor.publish(SupervisorState(mode=RUN, may_move=['arm']))
            self.reference.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.01)
        self.assertEqual(self.status.message, 'idle')
        self.assertEqual(self.width, 0.0)
