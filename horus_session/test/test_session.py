"""The node of the session with its real recorder, and other nodes that stand for a system."""

import contextlib
import json
import os
from pathlib import Path
import resource
import signal
import subprocess
import threading
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
import rosbag2_py
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from horus_human_description import body_builder as builder
from horus_human_description import body_model, subject_file
from horus_msgs.msg import Calibration, CalibrationState, SessionState, SupervisorState
from horus_msgs.srv import SelectSubject
from horus_session import session_node as module
from horus_session.recorder import has_messages

LATCHED = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RESULT = 'subjects/S01/calibrations/human/emg/mvc/right_soleus/2026-12-31_10-00-00-123'
SETTINGS = {
    '/**': {'data_root': 'x', 'nobody_has_it': 1},
    '/horus/supervisor': {'critcal': ['/sensors/imus'], 'timeout': 0.5},
    '/horus/lifecycle_manager': {'node_names': ['/human/emg']},
    '/human/emg': {'mvc': {'duration': 5.0, 'hnit': 'Pull'}},
}


class Emg(LifecycleNode):
    """A node that calibrates. It declares the settings of its plugin when it is configured."""

    def __init__(self, **options):
        super().__init__('emg', namespace='/human', **options)
        self.declare_parameter('window', 0.1)
        self.said = self.create_publisher(CalibrationState, '/horus/calibrations', LATCHED)
        self.subject = 'S01'
        self.create_timer(0.5, self.say)

    def on_configure(self, _state):
        self.declare_parameter('mvc.duration', 5.0)
        return TransitionCallbackReturn.SUCCESS

    def say(self):
        one = Calibration(calibration='mvc', unit='right_soleus', calibrated=True)
        one.file = f'{RESULT}.yaml'
        self.said.publish(
            CalibrationState(node='/human/emg', subject=self.subject, calibrations=[one]),
        )


class System:
    """What stands around the session: a supervisor, a node that calibrates, and the angles."""

    def __init__(self, context):
        self.supervisor = Node('supervisor', namespace='/horus', context=context)
        self.supervisor.declare_parameter('timeout', 0.5)
        self.supervisor.declare_parameter('robot_description', '<robot name="long"/>')
        self.emg = Emg(context=context)
        self.angles = Node('joint_angles', namespace='/human', context=context)
        self.driver = Node('emg', namespace='/sensors', context=context)
        self.nodes = [self.supervisor, self.emg, self.angles, self.driver]
        self.executor = SingleThreadedExecutor(context=context)
        for node in self.nodes:
            self.executor.add_node(node)
        self.mode, self.sent = SupervisorState.MODE_STANDBY, 0
        self.measured = []  # the joints that have an angle
        self.not_recorded = ['Home']  # protocols that leave no trial
        self.state, self.said = SessionState(), DiagnosticStatus()
        self.states = self.supervisor.create_publisher(
            SupervisorState, '/horus/supervisor/state', 10
        )
        self.joints = self.angles.create_publisher(JointState, '/human/joint_states', 10)
        self.supervisor.create_timer(0.05, self.say)
        self.angles.create_timer(0.01, self.measure)
        self.supervisor.create_subscription(SessionState, '/horus/session/state', self.on, LATCHED)
        self.supervisor.create_subscription(DiagnosticArray, '/diagnostics', self.on_words, 10)

    def on(self, msg):
        self.state = msg

    def on_words(self, msg):
        self.said = next((one for one in msg.status if one.name == '/horus/session'), self.said)

    def say(self):
        runs = self.mode == SupervisorState.MODE_RUN
        self.states.publish(
            SupervisorState(
                mode=self.mode,
                may_move=['exo'] if runs else [],
                tree='Walk' if runs else '',
                reason='a test',
                cause=SupervisorState.CAUSE_TREE_DONE,
                not_recorded=self.not_recorded,
            )
        )

    def measure(self):
        msg = JointState(name=self.measured, position=[0.1] * len(self.measured))
        msg.header.stamp = self.angles.get_clock().now().to_msg()
        self.joints.publish(msg)

    def ask(self, kind, name, request):
        client = self.supervisor.create_client(kind, name)
        self.wait(client.service_is_ready, name)
        future = client.call_async(request)
        self.wait(future.done, name)
        return future.result()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)

    def wait(self, condition, what, seconds=20.0):
        end = time.monotonic() + seconds
        while not condition():
            assert time.monotonic() < end, f'{what}: {self.state} {self.said}'
            self.executor.spin_once(timeout_sec=0.01)

    def start(self):
        """Start a protocol. Give the folder of its trial, and when it was started."""
        self.wait(lambda: self.state.ready, 'the recorder is not ready')
        self.mode = SupervisorState.MODE_RUN
        self.say()  # at once
        started = time.time()
        self.wait(lambda: self.state.trial, 'no trial')
        return Path(self.state.folder), started

    def stop(self):
        self.mode = SupervisorState.MODE_STANDBY
        self.wait(lambda: self.state.outcome and not self.state.trial, 'the trial does not end')


@pytest.fixture
def data(tmp_path):
    """Give a data folder with a calibration, and the file of a setup as the launcher keeps it."""
    used = tmp_path / 'setup' / 'used'
    used.mkdir(parents=True)
    content = {node: {'ros__parameters': values} for node, values in SETTINGS.items()}
    (used / 'settings.yaml').write_text(yaml.safe_dump(content))
    (tmp_path / 'setup' / 'test.yaml').write_text('sensors: {}\n')
    root = tmp_path / 'data'
    (root / RESULT).parent.mkdir(parents=True)
    (root / f'{RESULT}.yaml').write_text('result: {maximum: 0.5}\n')
    (root / f'{RESULT}.mcap').write_bytes(b'raw')
    (root / '.subject').write_text('S01\n')
    return SimpleNamespace(root=root, setup=tmp_path / 'setup' / 'test.yaml')


@pytest.fixture
def system():
    """Give the nodes around the session, in a context of their own."""
    context = rclpy.Context()
    rclpy.init(context=context)
    system = System(context)
    yield system
    system.executor.shutdown()
    for node in system.nodes:
        node.destroy_node()
    rclpy.shutdown(context=context)


@pytest.fixture
def session(data, system):
    """Give the session in the program of the test, where the test can look into it."""
    given = {'data_root': data.root, 'setup': data.setup}
    arguments = ['--ros-args', '-r', '__ns:=/horus']
    for name, value in given.items():
        arguments += ['-p', f'{name}:={value}']
    rclpy.init(args=arguments)
    node = module.SessionNode()
    inner = SingleThreadedExecutor()
    inner.add_node(node)
    thread = threading.Thread(target=inner.spin)
    thread.start()
    yield node
    inner.shutdown()
    thread.join()
    node.end()
    node.destroy_node()
    rclpy.shutdown()


def events(folder):
    return [
        event['text'] for event in yaml.safe_load((folder / 'trial.yaml').read_text())['events']
    ]


def test_a_trial_has_all_that_was_in_use(data, system, session):
    system.wait(lambda: session.settings.text.keys() >= {'/human/emg'}, 'nobody was asked')
    # before it is configured nobody can say that it does not know a setting of its plugin
    system.wait(lambda: 'critcal' in system.said.message, 'the wrong setting is not said')
    assert system.said.message == '/horus/supervisor has no setting critcal'
    assert system.said.level == DiagnosticStatus.WARN
    system.emg.trigger_configure()
    system.wait(lambda: 'hnit' in system.said.message, 'the settings of the plugin are not asked')
    assert 'duration' not in system.said.message and 'nobody_has_it' not in system.said.message
    changed = Parameter('window', value=0.2).to_parameter_msg()
    system.ask(
        SetParameters, '/human/emg/set_parameters', SetParameters.Request(parameters=[changed])
    )

    folder, started = system.start()
    system.spin(1.5)
    system.stop()
    assert folder.parent == data.root / 'subjects' / 'S01' / 'trials'
    copies = folder / 'calibrations' / 'mvc'
    assert (copies / 'right_soleus.yaml').read_text() == 'result: {maximum: 0.5}\n'
    assert (copies / 'right_soleus.mcap').read_bytes() == b'raw'
    trial = yaml.safe_load((folder / 'trial.yaml').read_text())
    assert trial['calibrations']['/human/emg']['mvc']['right_soleus'] == f'{RESULT}.yaml'

    kept = yaml.safe_load((folder / 'parameters.yaml').read_text())
    assert not [node for node in kept if node.startswith('/sensors')]  # HORUS does not read them
    kept = {node: part['ros__parameters'] for node, part in kept.items()}
    assert (kept['/human/emg']['window'], kept['/human/emg']['mvc.duration']) == (0.1, 5.0)
    assert trial['changed_settings'] == {'/human/emg': {'window': 0.2}}
    assert kept['/horus/supervisor']['timeout'] == 0.5  # its default too
    assert 'robot_description' not in kept['/horus/supervisor']  # a file of the trial
    assert kept['/horus/session']['record_after_stop'] == 10.0
    assert not [event for event in events(folder) if 'complete' in event]

    # it is recorded from its first moment, whatever it keeps
    recording = rosbag2_py.SequentialReader()
    recording.open_uri(str(folder / 'recording.mcap'))
    assert recording.read_next()[2] * 1e-9 - started < 0.1


def test_a_trial_says_what_arrived_too_late_to_be_kept(system, session):
    folder, _ = system.start()
    system.stop()
    assert not [event for event in events(folder) if 'once.mcap' in event]
    kept = rosbag2_py.SequentialReader()
    kept.open_uri(str(folder / 'once.mcap'))
    fields = {one.name: one.type_description_hash for one in kept.get_all_topics_and_types()}
    file = Path(get_package_share_directory('horus_msgs')) / 'msg' / 'CalibrationState.json'
    now = json.loads(file.read_text())['type_hashes'][0]['hash_string']
    assert fields['/horus/calibrations'] == now  # so a reader sees when they are other ones

    system.wait(lambda: system.state.ready, 'the recorder is not ready')
    session.once.look = lambda: None  # the trial starts before the session looks again
    late = system.supervisor.create_publisher(String, '/sensors/late', LATCHED)
    late.publish(String(data='where the cells are'))
    system.wait(lambda: session.count_publishers('/sensors/late'), 'the topic is not there')
    folder, _ = system.start()
    system.stop()
    said = 'once.mcap is not complete: /sensors/late had not arrived yet'
    assert said in events(folder) and said in system.state.problem

    def fail(*_):
        raise StopIteration  # nothing was written; it has no text

    session.once.write = fail
    folder, _ = system.start()
    system.stop()
    assert 'once.mcap is not complete: StopIteration()' in events(folder)


def test_a_trial_without_any_joint_angle_says_so(system, session):
    folder, _ = system.start()
    system.spin(0.5)
    system.stop()
    assert 'no joint angle' in system.state.problem
    assert [event for event in events(folder) if 'no joint angle' in event]
    system.measured = ['right_knee_sagittal']
    folder, _ = system.start()
    system.spin(0.5)
    system.stop()
    assert system.state.problem == ''
    system.measured = []  # what was measured before the trial does not count
    system.start()
    system.spin(0.5)
    system.stop()
    assert 'no joint angle' in system.state.problem


def test_a_protocol_that_is_not_recorded_leaves_no_trial(data, system, session):
    system.wait(lambda: system.state.ready, 'the recorder is not ready')
    system.not_recorded = ['Home', 'Walk']
    system.mode = SupervisorState.MODE_RUN
    system.spin(0.5)
    system.mode = SupervisorState.MODE_STANDBY
    system.spin(0.5)
    assert (system.state.trial, system.state.folder, system.state.outcome) == ('', '', '')
    assert not list(data.root.glob('subjects/*/trials/*'))
    system.not_recorded = ['Home']
    system.start()
    system.stop()


def test_nothing_is_copied_before_the_recorder_records(data, system, session):
    system.wait(lambda: session.hosts, 'the calibrations are not known')
    assert not system.state.ready  # it takes seconds to start
    system.mode = SupervisorState.MODE_RUN
    system.wait(lambda: system.state.trial, 'no trial')
    folder, recording = Path(system.state.folder), session.recording
    copies, early = folder / 'calibrations', False
    while recording.waiting_since is not None:
        system.spin(0.02)
        early = early or (recording.waiting_since is not None and copies.exists())
    assert not early
    system.wait((copies / 'mvc' / 'right_soleus.mcap').is_file, 'they are never copied')
    system.stop()
    assert any('s after the trial' in event for event in events(folder))


def test_a_node_that_starts_again_is_asked_again(system, session):
    system.wait(lambda: '/human/joint_angles' in session.settings.text, 'nobody was asked')
    session.settings.changed['/human/joint_angles'] = {'window': 0.2}
    system.executor.remove_node(system.angles)
    system.nodes.remove(system.angles)
    system.angles.destroy_node()
    again = Node('joint_angles', namespace='/human', context=system.supervisor.context)
    again.declare_parameter('fresh', 7)
    system.executor.add_node(again)
    system.nodes.append(again)
    text = session.settings.text
    system.wait(lambda: 'fresh: 7' in text.get('/human/joint_angles', ''), 'it is not asked')
    system.wait(  # it has what the setup says again
        lambda: '/human/joint_angles' not in session.settings.changed, 'its changes stay'
    )


def test_a_trial_waits_for_the_data_of_its_own_subject(data, system, session, monkeypatch):
    monkeypatch.setattr(module, 'FOLLOW', 60.0)
    said = system.supervisor.create_publisher(String, '/human/robot_description', LATCHED)

    def body(name):
        whose = name, subject_file.version(data.root / 'subjects' / name)
        said.publish(String(data=body_model.urdf(builder.build(), whose=whose)))

    def select(name):
        request = SelectSubject.Request(subject=name, create=True)
        assert system.ask(SelectSubject, '/horus/session/select_subject', request).success
        system.wait(lambda: system.state.subject == name, 'it is not selected')

    body('S01')
    system.wait(lambda: system.state.ready, 'the recorder is not ready')
    select('S02')
    assert not system.state.ready  # at once: no start can come before it
    system.wait(lambda: '/human/emg, /human/model' in system.said.message, 'nobody says why')
    system.emg.subject = 'S02'
    system.wait(lambda: '; /human/model: not' in system.said.message, 'it still waits')
    assert not system.state.ready
    body('S02')
    folder, _ = system.start()
    assert body_model.whose((folder / 'human.urdf').read_text())[0] == 'S02'
    system.stop()

    system.emg.subject = 'S03'
    system.wait(lambda: system.state.ready, 'the recorder is not ready')
    select('S03')  # and the body never follows: no trial waits for ever, and it says what it lacks
    system.wait(lambda: '; /human/model: not' in system.said.message, 'it does not wait')
    monkeypatch.setattr(module, 'FOLLOW', 3.0)
    folder, _ = system.start()
    assert not (folder / 'human.urdf').exists()
    assert 'the body is not the one of S03' in system.state.problem
    system.stop()


def test_little_space_is_a_warning_and_no_space_starts_nothing(system, session, monkeypatch):
    system.wait(lambda: system.state.ready, 'the recorder is not ready')

    def free(space):
        usage = SimpleNamespace(free=space)
        monkeypatch.setattr(module.shutil, 'disk_usage', lambda _folder: usage)

    free(1.5e9)
    system.wait(lambda: 'only 1500 MB are free' in system.said.message, 'nobody says it')
    assert system.said.level == DiagnosticStatus.WARN and system.state.ready
    folder, _ = system.start()
    system.wait(lambda: any('1500 MB' in event for event in events(folder)), 'not in the trial')
    assert system.state.problem == ''
    free(1e8)
    system.wait(lambda: 'may be cut' in system.state.problem, 'nobody says it during the trial')
    system.stop()
    assert len([event for event in events(folder) if 'may be cut' in event]) == 1
    system.wait(lambda: 'not ready' in system.said.message, 'the reason is not said')
    assert system.said.level == DiagnosticStatus.ERROR
    system.spin(1.0)
    assert not system.state.ready
    free(1e10)
    system.wait(lambda: system.state.ready, 'it is not ready again')


@contextlib.contextmanager
def full_disk():
    """Refuse every write into a file, as a full disk does."""
    soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
    resource.setrlimit(resource.RLIMIT_FSIZE, (0, hard))
    try:
        yield
    finally:
        resource.setrlimit(resource.RLIMIT_FSIZE, (soft, hard))


def test_a_full_disk_does_not_end_the_session(system, session):
    system.wait(lambda: system.state.ready, 'the recorder is not ready')
    with full_disk():
        folder, _ = system.start()
        system.spin(1.5)
        assert 'cannot be written' in system.said.message
        system.stop()
        request = SelectSubject.Request(subject='S02', create=True)
        answer = system.ask(SelectSubject, '/horus/session/select_subject', request)
        assert not answer.success and 'cannot be written' in answer.message
    system.wait(lambda: 'cannot be written' not in system.said.message, 'it is not written')
    trial = yaml.safe_load((folder / 'trial.yaml').read_text())
    assert trial['outcome'] == 'completed'


def test_many_presses_of_ctrl_c_leave_the_trial_its_recording(data, system):
    session = Path(get_package_prefix('horus_session')) / 'lib' / 'horus_session' / 'session'
    options = ['--ros-args', '-r', '__ns:=/horus', '-p', f'data_root:={data.root}']
    program = subprocess.Popen([session, *options], start_new_session=True)
    try:
        folder, _ = system.start()
        system.spin(1.5)
        end = time.monotonic() + 15.0
        while program.poll() is None and time.monotonic() < end:
            program.send_signal(signal.SIGINT)
            system.spin(0.1)
    finally:
        if program.poll() is None:
            os.killpg(program.pid, signal.SIGKILL)
            program.wait()
    recording = folder / 'recording.mcap'
    assert recording.is_file() and has_messages(recording)
    trial = yaml.safe_load((folder / 'trial.yaml').read_text())
    assert trial['outcome'] == 'interrupted'
    assert not (data.root / 'unassigned').exists()
