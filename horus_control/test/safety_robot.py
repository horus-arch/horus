"""A robot with the safety controller, and a test that is its supervisor and its generator."""

import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import DynamicJointState, InterfaceValue
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
import launch_testing.actions
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from horus_msgs.msg import EmergencyStop, SafetyState, SupervisorState

KNEE = 'right_knee_sagittal'
CLOSE = 0.06  # an angle counts as reached; in MuJoCo gravity pulls the leg a little [rad]

STANDBY = SupervisorState.MODE_STANDBY
RUN = SupervisorState.MODE_RUN
EMERGENCY_STOP = SupervisorState.MODE_EMERGENCY_STOP


def describe(config):
    """Start the simulated robot with the safety controller and these parameters."""
    share = get_package_share_directory('horus_sim')
    robot = IncludeLaunchDescription(
        f'{share}/launch/exo.launch.py',
        launch_arguments={
            'hw': LaunchConfiguration('hw'),
            'headless': 'true',
            'controller': 'safety_controller',
            'controller_config': str(config),
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('hw', default_value='loopback'),
            robot,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class SafetyRobot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_safety', namespace='/devices/exo')
        cls.position = {}
        cls.measured_at = 0.0  # when the joints were there [s]
        cls.velocity = {}
        cls.effort = {}
        cls.peak = {}  # the largest torque of each joint, without its sign [Nm]
        cls.status = None
        cls.state = None  # as it says on ~/state
        cls.started = 0  # when the supervisor that the test plays started [s]
        node.create_subscription(JointState, 'joint_states', cls.on_joints, 10)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        node.create_subscription(SafetyState, 'safety_controller/state', cls.on_state, 10)
        cls.reference = node.create_publisher(DynamicJointState, 'safety_controller/reference', 10)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        cls.button = node.create_publisher(EmergencyStop, '/horus/supervisor/estop', 10)
        cls.upper = node.create_publisher(Float64MultiArray, 'upper_controller/commands', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_joints(cls, msg):
        cls.position.update(zip(msg.name, msg.position, strict=True))
        cls.measured_at = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        cls.velocity.update(zip(msg.name, msg.velocity, strict=True))
        cls.effort.update(zip(msg.name, msg.effort, strict=True))
        for name, effort in zip(msg.name, msg.effort, strict=True):
            cls.peak[name] = max(cls.peak.get(name, 0.0), abs(effort))

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/devices/exo/safety_controller':
                cls.status = status

    @classmethod
    def on_state(cls, msg):
        cls.state = msg

    def running(self):
        return self.status and self.status.message != 'the control loop is not running'

    @property
    def knee(self):
        return self.position[KNEE]

    def play(self, seconds, mode=None, knee=None, quantity='position', joint=KNEE, moves='exo'):
        """Be the supervisor and the generator at 100 Hz; None is silence.

        `moves` is the device that the supervisor lets move, in a mode with motion.
        """
        start = time.monotonic()
        while (t := time.monotonic() - start) < seconds:
            if mode is not None:
                state = SupervisorState(mode=mode, may_move=[moves])
                state.started.sec = self.started
                self.supervisor.publish(state)
            if knee is not None:
                value = knee(t) if callable(knee) else knee
                self.reference.publish(
                    DynamicJointState(
                        joint_names=[joint],
                        interface_values=[
                            InterfaceValue(interface_names=[quantity], values=[value])
                        ],
                    )
                )
            until = time.monotonic() + 0.01
            while time.monotonic() < until:
                rclpy.spin_once(self.node, timeout_sec=0.002)

    def end(self):
        """End the behavior."""
        self.reference.publish(DynamicJointState())

    def setUp(self):
        """Wait for the robot, then bring it to standby with the knee straight."""
        limit = time.monotonic() + 40.0
        while not self.running() or KNEE not in self.position:
            self.play(0.1, EMERGENCY_STOP)
            if time.monotonic() > limit:
                self.fail(f'the robot did not start: {self.status and self.status.message}')
        self.end()
        self.play(0.3, EMERGENCY_STOP)
        self.play(0.2, STANDBY)
        # At half its speed: a leg that swings faster can go out of its range at the end.
        start = self.knee
        self.play(1.5, RUN, lambda t: max(start - 2.0 * t, 0.0))
        self.end()
        self.play(0.2, STANDBY)
        self.assertEqual(self.status.message, 'idle')
        self.assertAlmostEqual(self.knee, 0.0, delta=CLOSE)

    def assert_stays(self, seconds, *args, **kwargs):
        """Nothing that is played moves the knee."""
        before = self.knee
        self.play(seconds, *args, **kwargs)
        self.assertAlmostEqual(self.knee, before, delta=CLOSE)
