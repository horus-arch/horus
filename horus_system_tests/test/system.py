"""The whole system with the simulated robot, and a test that is its operator."""

import atexit
from collections import deque
import contextlib
import os
from pathlib import Path
import shutil
import signal
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from horus_msgs.msg import EmergencyStop, SessionState
from horus_msgs.msg import SupervisorState as State
from horus_msgs.srv import MarkTrial, SelectSubject, SetInputs, SupervisorCommand

KNEE = 'right_knee_sagittal'
HOME = 0.1  # of the knees [rad]
CLOSE = 0.06  # an angle counts as reached [rad]
SENSOR = 'test_sensor'  # a source that the session needs
THIGH = 'right_rectus_femoris'  # muscles of the simulated EMG sensor
HAMSTRING = 'right_biceps_femoris'
AMPLITUDE = 0.001  # of that sensor at full contraction [V]
# What the session says of every trial in which nobody calibrated the pose of the person.
NO_ANGLES = 'no joint angle of the person: is the pose calibrated?'

Command = SupervisorCommand.Request
MODES = {getattr(State, name): name[5:] for name in dir(State) if name.startswith('MODE_')}


def write(
    base='demo', data_root=None, name='test', session=None, supervisor=None, no_trial=(), **devices
):
    """Write the file of a setup for a test, and return its path.

    It is the setup `base`, a demo or one of `setups` here, with the protocols of the tests,
    calibrations that take 1 s, and a source that the session needs. `data_root` is where the
    trials and the calibrations go, `session` and `supervisor` are more settings of these nodes,
    the protocols in `no_trial` are not recorded, and `devices` is more of each device. A protocol
    does not wait for the recorder here, which takes some seconds after each trial. The file and
    the data are removed when the test ends.
    """
    demos = Path(get_package_share_directory('horus_bringup'))
    own = Path(get_package_share_directory('horus_system_tests'))
    if base == 'two_devices' or 'arm' in devices:
        files = [
            own / 'trees' / name for name in ('two_devices.xml', 'test_protocols_two_devices.xml')
        ]
        names = 'Home Walk KeepWalking KeepCurling Both BothOn LegsFail ManualArm'
        # of both devices: a device of the test alone may not have the behaviors for it
        recovery = 'Recovery' if base == 'two_devices' else ''
        given = {'KeepWalking': {'recovery': 'LegsRecovery'}} if recovery else {}
    elif base == 'demo_sim':
        files = [demos / 'trees' / 'demo.xml']
        names, recovery, given = 'Home Walk Manual', 'Recovery', {}
    else:
        files = [demos / 'trees' / 'demo.xml', own / 'trees' / 'test_protocols.xml']
        if base == 'torque':
            files.append(own / 'trees' / 'torque.xml')
        names = (
            'Home Walk KeepWalking Sit SitAndFail Manual WalkCalibrated CalibrateThenWalk '
            'KneeRangeOfAWalk SitAndWait HomeBetweenTriggers'
        )
        recovery = 'GoHome'
        # the first one stays where it failed, and the other one waits for its calibration
        given = {'SitFailAndHold': {}, 'WalkCalibrated': {'needs': ['/human/emg/mvc']}}
        if base == 'torque':
            given['Assist'] = {'recovery': recovery}
    protocols = {**{name: {'recovery': recovery} for name in names.split()}, **given}
    for one in no_trial:
        protocols[one] = {**protocols[one], 'record': False}
    quick = {'duration': 1.0}
    exo = {
        'arguments': {'headless': True},
        'calibration': {'torque_zero': quick, 'interaction_zero': quick, 'load_zero': quick},
    }
    if base == 'two_devices':
        devices = {'arm': {'calibration': {'torque_zero': quick}}, **devices}
    data = Path(data_root or Path(tempfile.mkdtemp()) / 'data')
    atexit.register(shutil.rmtree, data.parent, ignore_errors=True)  # the trials of a test go
    file = Path(tempfile.mkdtemp()) / f'{name}.yaml'
    atexit.register(shutil.rmtree, file.parent, ignore_errors=True)
    # a driver has its own settings file; the other sensors of the program have their defaults
    driver = file.parent / 'person_settings.yaml'
    emg = {'muscles': [THIGH, HAMSTRING], 'amplitude': AMPLITUDE}
    driver.write_text(yaml.safe_dump({'/sensors/emg': {'ros__parameters': emg}}))
    content = {
        'title': f'Test setup {name}',
        'base': str((demos if base.startswith('demo') else own) / 'setups' / f'{base}.yaml'),
        'devices': {'exo': exo, **devices},
        'sensors': {'person': {'config': str(driver)}},
        'protocols': {
            'files': [str(tree) for tree in files],
            'start': [{name: settings} for name, settings in protocols.items()],
        },
        'settings': {
            '/**': {'data_root': str(data)},
            '/horus/supervisor': {
                'critical': [SENSOR],
                'heartbeat_timeout': 1.5,
                'needs_recording': False,
                **(supervisor or {}),
            },
            '/horus/session': session or {},
            '/human/emg': {'mvc': quick},
            '/human/imus': {'pose': quick},
        },
    }
    if base == 'demo_sim':  # its sensors are in the simulation, and it has no EMG
        del content['sensors'], content['settings']['/human/emg']
    file.write_text(yaml.safe_dump(content, sort_keys=False))
    return file


def describe(base=None, data_root=None, devices=None, more=None, **arguments):
    """Start everything.

    Without `base` it is the argument `base` of the test. `data_root`, `devices` and what is in
    `more` are as for `write`, and the rest are arguments of setup.launch.py. The page of the
    operator is not started, unless `web` asks for it: its ports are the same for every test.
    """

    def start(context):
        chosen = base or LaunchConfiguration('base').perform(context)
        file = write(chosen, data_root, **(more or {}), **(devices or {}))
        return [
            IncludeLaunchDescription(
                f'{get_package_share_directory("horus_bringup")}/launch/setup.launch.py',
                launch_arguments={'setup': str(file), 'web': 'false', **arguments}.items(),
            )
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument('base', default_value='demo'),
            OpaqueFunction(function=start),
            launch_testing.actions.ReadyToTest(),
        ]
    )


def process(name):
    """Pid of a program that this test started."""
    for entry in Path('/proc').iterdir():
        with contextlib.suppress(OSError, ValueError, IndexError):
            parent = int((entry / 'stat').read_text().rsplit(')', 1)[1].split()[1])
            # a Python node is "python3 <its script>"
            programs = (entry / 'cmdline').read_bytes().decode().split('\0')[:2]
            if parent == os.getpid() and name in [Path(program).name for program in programs]:
                return int(entry.name)
    return None


class System(unittest.TestCase):
    """What every test of the system needs: the buttons of the page, and what the robot does."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_system')
        cls.state = State(mode=255)
        cls.modes = []
        cls.position = {}
        cls.joints = 0  # messages with the joint positions
        cls.heard = deque(maxlen=60000)  # when each of them was measured, for two minutes
        cls.device = ''
        cls.page = True  # the page of the operator is open
        cls.other = ''  # the name of a second operator, when there is one
        cls.pressed = False  # a button holds the emergency stop
        cls.sensor = DiagnosticStatus.OK
        node.create_subscription(State, '/horus/supervisor/state', cls.on_state, 10)
        node.create_subscription(JointState, '/devices/exo/joint_states', cls.on_joints, 1000)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.button = node.create_publisher(EmergencyStop, '/horus/supervisor/estop', 10)
        cls.heartbeat = node.create_publisher(String, '/horus/supervisor/heartbeat', 10)
        cls.diagnostics = node.create_publisher(DiagnosticArray, '/diagnostics', 10)
        cls.operator = node.create_client(SupervisorCommand, '/horus/supervisor/command')
        cls.slider = ActionClient(
            node,
            FollowJointTrajectory,
            '/devices/exo/generator_server/follow_joint_trajectory',
        )
        cls.setter = node.create_client(SetInputs, '/devices/exo/generator_server/set_inputs')
        node.create_timer(0.1, cls.live)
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
    def live(cls):
        """Be the page and the sensor."""
        if cls.page:
            cls.heartbeat.publish(String(data='test'))
        if cls.other:
            cls.heartbeat.publish(String(data=cls.other))
        if cls.pressed:
            cls.button.publish(EmergencyStop(source='wall', pressed=True))
        if cls.sensor is not None:
            status = DiagnosticStatus(name=SENSOR, level=cls.sensor, message='test')
            cls.diagnostics.publish(DiagnosticArray(status=[status]))

    @classmethod
    def on_state(cls, msg):
        if msg.mode != cls.state.mode:
            cls.modes.append(MODES[msg.mode])
        cls.state = msg

    @classmethod
    def on_joints(cls, msg):
        cls.position.update(zip(msg.name, msg.position, strict=True))
        cls.joints += 1
        cls.heard.append((msg.header.stamp.sec, msg.header.stamp.nanosec))

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/devices/exo/safety_controller':
                cls.device = status.message

    @property
    def mode(self):
        return MODES.get(self.state.mode)

    @property
    def knee(self):
        return self.position[KNEE]

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.modes[-6:]}; {self.device}; {self.state}')

    def wait_mode(self, mode, timeout=10.0):
        self.wait(lambda: self.mode == mode, f'it is not in {mode}', timeout)

    def ask(self, command, protocol='', device='', requester='', devices=()):
        """Press a button of the page. Return why it was refused, or nothing."""
        self.assertTrue(self.operator.wait_for_service(10.0))
        request = Command(
            command=command,
            protocol=protocol,
            device=device,
            requester=requester,
            devices=list(devices),  # of a program
        )
        future = self.operator.call_async(request)
        self.wait(future.done, 'no answer')
        self.assertEqual(future.result().success, not future.result().message)
        return future.result().message

    def reset(self):
        """Reset as an operator does: again, if the device has not reported yet."""
        end = time.monotonic() + 10.0
        while problem := self.ask(Command.COMMAND_RESET):
            self.assertLess(time.monotonic(), end, problem)
            time.sleep(0.2)
        self.wait_mode('STANDBY')

    def setUp(self):
        """Bring it to standby, at home."""
        type(self).page = True
        type(self).other = ''
        type(self).pressed = False
        type(self).sensor = DiagnosticStatus.OK
        self.wait(lambda: self.mode not in (None, 'INIT'), 'it did not start', 40.0)
        self.ask(Command.COMMAND_STOP)
        if self.mode == 'EMERGENCY_STOP':
            self.reset()
        self.wait(lambda: self.state.operator_connected, 'no operator')
        self.start_soon('Home')
        self.wait(lambda: self.state.reason == 'Home is done', 'it is not at home')
        self.assertAlmostEqual(self.knee, HOME, delta=CLOSE)
        self.modes.clear()

    def start_soon(self, protocol):
        """Start a protocol, which may be refused for a moment after something else started."""
        self.wait(self.legs_rest, 'the legs swing', 20.0)
        end = time.monotonic() + 5.0
        while problem := self.ask(Command.COMMAND_START, protocol):
            self.assertLess(time.monotonic(), end, problem)
            time.sleep(0.1)

    @property
    def in_torque(self):
        """No controller holds a leg between two protocols: it falls, and swings out."""
        return self.test_args.get('base') == 'torque'

    def legs_rest(self):
        """Whether no leg swings: one that falls fast is stopped as soon as something starts."""
        before = dict(self.position)
        time.sleep(0.2 if self.in_torque else 0.0)
        return all(abs(self.position[joint] - at) < 0.05 for joint, at in before.items())

    def walk(self):
        self.start_soon('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.mode, 'RUN')

    def move_knee(self, angle, seconds):
        """Move the knee as a program does, with a trajectory."""
        self.assertTrue(self.slider.wait_for_server(10.0))
        point = JointTrajectoryPoint(positions=[angle])
        point.time_from_start.sec = seconds
        trajectory = JointTrajectory(joint_names=[KNEE], points=[point])
        goal = self.slider.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory))
        self.wait(goal.done, 'no answer')
        self.assertTrue(goal.result().accepted)
        return goal.result().get_result_async()

    def by_hand(self, values, duration=0.0, client=None):
        """Set values of the behavior that runs, as the card `By hand` of the page does.

        They are asked again until the behavior has started and takes them. `client` is the service
        of another device than the exoskeleton.
        """
        client = client or self.setter
        self.assertTrue(client.wait_for_service(10.0))
        request = SetInputs.Request(
            inputs=list(values), values=[float(v) for v in values.values()], duration=duration
        )
        end = time.monotonic() + 5.0
        while True:
            future = client.call_async(request)
            self.wait(future.done, 'no answer')
            if future.result().success:
                return
            self.assertLess(time.monotonic(), end, future.result().message)
            time.sleep(0.1)

    def assert_still(self, seconds=1.0):
        before = self.knee
        time.sleep(seconds)
        if not self.in_torque:
            self.assertAlmostEqual(self.knee, before, delta=CLOSE)

    def assert_stopped(self, reason):
        self.wait_mode('EMERGENCY_STOP', 4.0)
        # first that something is silent, and a moment later why
        self.wait(lambda: reason in self.state.reason, f'the reason is not "{reason}"', 2.0)
        time.sleep(0.3)  # in MuJoCo the leg needs a moment to settle
        self.assert_still()
        self.assertNotEqual(self.ask(Command.COMMAND_START, 'Home'), '')


class SessionSystem(System):
    """A system test that also uses the session: subjects, marks, and what a trial leaves."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.session = SessionState()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(SessionState, '/horus/session/state', cls.on_session, latched)
        cls.subjects = cls.node.create_client(SelectSubject, '/horus/session/select_subject')
        cls.marks = cls.node.create_client(MarkTrial, '/horus/session/mark')

    @classmethod
    def on_session(cls, msg):
        cls.session = msg

    def setUp(self):
        super().setUp()
        self.wait_recorder()

    def new_subject(self, name):
        """Select a new subject, and wait until every node has the data of this one."""
        self.assertEqual(self.select(name, create=True), '')
        self.wait(lambda: self.session.subject == name, 'the session has another subject')
        self.wait_recorder()

    def wait_recorder(self):
        self.wait(lambda: self.session.ready, 'the recorder is not ready', 20.0)

    def kill_recorder(self):
        """End the recorder that the session started, as if it crashed."""
        session = process('session')
        recorder = Path(f'/proc/{session}/task/{session}/children').read_text().split()
        self.assertEqual(len(recorder), 1)
        os.kill(int(recorder[0]), signal.SIGKILL)

    def call(self, client, request):
        """Call a service of the session. Return why it was refused, or nothing."""
        self.assertTrue(client.wait_for_service(20.0))
        future = client.call_async(request)
        self.wait(future.done, 'no answer')
        self.assertEqual(future.result().success, not future.result().message)
        return future.result().message

    def select(self, subject, create=False):
        return self.call(self.subjects, SelectSubject.Request(subject=subject, create=create))

    def mark(self, text='', number=0):
        return self.call(self.marks, MarkTrial.Request(text=text, number=number))

    def ask_start(self, protocol):
        """Ask for a start, again while the limits of a new subject are on their way."""
        end = time.monotonic() + 5.0
        while (why := self.ask(Command.COMMAND_START, protocol)) and time.monotonic() < end:
            if 'are not known yet' not in why and 'it still has the calibrations' not in why:
                break
            time.sleep(0.05)
        return why

    def start(self, protocol):
        self.assertEqual(self.ask_start(protocol), '')
        self.wait(lambda: self.session.trial, 'no trial started', 2.0)
        return Path(self.session.folder)

    def closed(self, folder):
        """Wait until a trial is closed, and return its file."""
        self.wait(lambda: not self.session.trial, 'the trial does not end', 30.0)
        trial = yaml.safe_load((folder / 'trial.yaml').read_text())
        self.assertTrue(trial['stop'] >= trial['start'])
        return trial

    def recording(self, folder, file='recording.mcap'):
        """What a recording holds: the messages of each topic, its start and its length."""
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(folder / file), storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''),
        )
        bag = reader.get_metadata()
        count = {
            topic.topic_metadata.name: topic.message_count
            for topic in bag.topics_with_message_count
        }
        start = bag.starting_time.nanoseconds / 1e9
        return count, start, bag.duration.nanoseconds / 1e9

    def recorded(self, folder, topic, kind):
        """The messages of one topic in the recording of a trial, each with its time [s]."""
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(folder / 'recording.mcap'), storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''),
        )
        reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
        messages = []
        while reader.has_next():
            _, data, stamp = reader.read_next()
            messages.append((stamp / 1e9, deserialize_message(data, kind)))
        return messages

    def assert_every_joint(self, folder):
        """Check that a recording has every message of the joints that this test heard."""
        messages = self.recorded(folder, '/devices/exo/joint_states', JointState)
        times = {(msg.header.stamp.sec, msg.header.stamp.nanosec) for _, msg in messages}
        heard = {time for time in list(self.heard) if min(times) <= time <= max(times)}
        self.assertGreater(len(heard), 200)
        self.assertEqual(len(heard - times), 0, f'of {len(heard)} messages are not recorded')

    def events(self, trial):
        return [event['text'] for event in trial['events'] if event['text'] != NO_ANGLES]
