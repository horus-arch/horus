"""The node that keeps the subject and records every trial.

It follows the mode of the supervisor: a trial starts when a protocol starts, and ends when the
system is back in standby. It never commands anything, and the system goes on without it. The
supervisor starts no trial while it is not ready, unless its settings say otherwise.

The first thing of a trial is that the recorder records. What else a trial keeps is written after
that, and what takes longer is copied by a thread.
"""

from concurrent.futures import ThreadPoolExecutor
import copy
from pathlib import Path
import re
import shutil
import signal
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.msg import ParameterEvent
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_parameter_events,
)
from std_msgs.msg import String
import yaml

from horus_human_description import body_model
from horus_human_description import subject_file as file
from horus_msgs.msg import (
    CalibrationState,
    Mark,
    Sensor,
    SensorButton,
    SessionState,
    SupervisorState,
)
from horus_msgs.srv import ListSubjects, MarkTrial, SelectSubject
from horus_session import joint_angle_check
from horus_session.data_storage import (
    INTERRUPTED,
    NOT_SAVED,
    PARAMETERS,
    PARTS,
    SENT_ONCE,
    DataStorage,
    valid,
)
from horus_session.latched_messages import LatchedMessages
from horus_session.node_settings import NodeSettings
from horus_session.recorder import Recorder, newest
from horus_session.session_parameters import session
from horus_session.trial_recording import TrialRecording

MODES = {
    getattr(SupervisorState, name): name[5:]
    for name in dir(SupervisorState)
    if name.startswith('MODE_')
}
SILENCE = 10.0  # a trial ends, and no device moves, when the supervisor is silent this long [s]
HOST_SILENT = 3.0  # a node that calibrates is gone when it says nothing for this long [s]
FOLLOW = 5.0  # a node that has the data of another subject for longer does not follow [s]
LOW = 2e9  # with less free space on the disk than this there is a warning [bytes]
FULL = 2e8  # and with less than this no trial can start [bytes]


def latched(depth=1):
    """Give the settings of a topic whose last message is kept for who comes later."""
    return QoSProfile(
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def drivers(setup):
    """Give the drivers of a setup, from its file as the launcher keeps it: one for each node.

    A button of a program with several nodes belongs to the node whose service it calls.
    """
    if not setup or not Path(setup).is_file():
        return []
    given = yaml.safe_load(Path(setup).read_text()).get('sensors', {})
    found = []
    for name, sensor in given.items():
        for one in sensor['nodes'] or [name]:
            node = f'/sensors/{one}'
            buttons = [
                SensorButton(name=what, **button)
                for what, button in sensor['buttons'].items()
                if not sensor['nodes'] or button['service'].startswith(f'{node}/')
            ]
            found.append(Sensor(node=node, lifecycle=sensor['lifecycle'], buttons=buttons))
    return found


def names(given):
    """Give the names of a parameter that is a list. A list cannot be empty in a file: [''] is."""
    return [name for name in given if name]


class SessionNode(Node):
    """Keeps the subject, and records a trial for each protocol and each program that runs."""

    def __init__(self):
        """Read the parameters, close what an earlier session left open, and start to listen."""
        super().__init__('session')
        params = session.ParamListener(self).get_params()
        self.devices = names(params.devices)
        self.after_stop = params.record_after_stop
        self.setup = params.setup  # its file, among all it uses
        self.parts = self.read_parts()  # what of the setup a subject can replace
        self.sensors = drivers(self.setup)  # of the setup, for whoever shows or calls them

        self.folder = ''  # of the trial that is recorded, or of the last one
        self.ended = ''  # how the last trial ended
        self.store = DataStorage(params.data_root)
        topics, not_recorded = names(params.topics), names(params.not_recorded)
        recorder = Recorder(self.store.staging, topics, not_recorded)
        self.recording = TrialRecording(self, recorder, self.publish, params.max_gap)  # of each
        folders, problems = self.store.close_leftovers(newest(recorder.bag), recorder.held())
        recorder.hold()
        for folder in folders:
            self.get_logger().warning(f'{folder} was left open: it is closed as interrupted')
            self.folder, self.ended = str(folder), INTERRUPTED
            self.recording.problems = ['the session ended during it']
        for problem in problems:  # it is left as it is: somebody may repair it
            self.get_logger().error(problem)

        self.subject = self.store.selected()  # the one before a restart, if any
        if self.subject:
            self.get_logger().info(f"subject: '{self.subject}', as before")
        self.trial = None  # the trial that is recorded
        self.marked = None  # the same, or the last one: its marks can still get a text
        self.marks = []  # of that trial, as they are published
        self.mode = None  # the last mode of the supervisor
        self.may_move = []  # the devices that the supervisor lets move now
        self.was_quiet = False  # nothing could move when we checked last
        self.heard = time.monotonic()  # when the supervisor spoke last
        self.problems = set()  # faults and warnings that are written into the trial already
        self.recovered = False  # the protocol of the trial failed, and the recovery ran
        self.stopped = False  # the trial had an emergency stop
        self.stop_at = None  # when a trial with an emergency stop ends [s]
        self.descriptions = {}  # robot description of each device, and of the person as `human`
        self.hosts = {}  # by node that calibrates: when it spoke last, its subject, what it uses
        self.behind_since = None  # since when a node has the data of another subject [s]
        self.ready = False  # as it was published last
        self.used = {}  # by node: what the trial says that it uses
        self.opened = []  # the trials of this session
        self.copier = ThreadPoolExecutor(1)  # copies the calibrations: raw data can be large
        self.to_copy = []  # trials whose calibrations are copied when they are recorded
        self.copied = []  # the trials that are being copied, each with the result to come
        self.disk = ''  # what is wrong with the disk of the data, empty when nothing
        self.room = True  # there is enough space on it for a trial
        self.look_at_disk()

        self.once = LatchedMessages(self, recorder.records)
        self.angles = joint_angle_check.JointAngleCheck(self)
        self.settings = NodeSettings(self, self.setup, self.event)
        self.create_subscription(
            ParameterEvent,
            '/parameter_events',
            self.settings.on_event,
            qos_profile_parameter_events,
        )
        self.state_pub = self.create_publisher(SessionState, '~/state', latched())
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_subscription(
            SupervisorState, '/horus/supervisor/state', self.on_supervisor, 20
        )
        for device in self.devices:
            self.create_subscription(
                String,
                f'/devices/{device}/robot_description',
                lambda msg, device=device: self.descriptions.update({device: msg.data}),
                latched(),
            )
        self.create_subscription(
            CalibrationState, '/horus/calibrations', self.on_calibrations, latched(20)
        )
        self.create_subscription(
            String,
            '/human/robot_description',
            lambda msg: self.descriptions.update({'human': msg.data}),
            latched(),
        )
        self.create_service(SelectSubject, '~/select_subject', self.select_subject)
        self.create_service(ListSubjects, '~/list_subjects', self.list_subjects)
        self.create_service(MarkTrial, '~/mark', self.mark)
        self.create_timer(0.05, self.check)
        self.create_timer(1.0, self.publish)
        self.create_timer(1.0, self.look)
        self.create_timer(0.5, self.report)
        self.get_logger().info(f'the data is kept in {self.store.root}')

    def protocol(self, msg):
        """Give the name of the trial that starts with this mode, or nothing when it is not one."""
        if msg.mode != SupervisorState.MODE_RUN:
            return ''
        return '' if msg.tree in msg.not_recorded else msg.tree

    # -- What arrives ---------------------------------------------------------------------------

    def on_supervisor(self, msg):
        """Start and end trials with the mode, and write what happens into the trial."""
        before, self.mode = self.mode, msg.mode
        self.may_move = list(msg.may_move)
        self.heard = time.monotonic()
        if self.trial is None:
            entered = before is not None and before != msg.mode
            protocol = self.protocol(msg) if entered else ''
            if protocol:
                self.open(msg, protocol)
            return
        if msg.mode != before:
            self.trial.event(f'{MODES.get(msg.mode, msg.mode)}: {msg.reason}')
        for problem in [*msg.faults, *msg.warnings]:
            if problem.startswith(f'{self.get_fully_qualified_name()}:'):
                continue  # its own words, perhaps about the trial before: this one has them
            # a value that changes is not another problem
            kind = re.sub(r'\d+(\.\d+)?', '#', problem)
            if kind not in self.problems:
                self.problems.add(kind)
                self.trial.event(problem)
        if msg.mode == SupervisorState.MODE_RECOVERY:
            self.recovered = True
        elif msg.mode == SupervisorState.MODE_STANDBY:
            self.close(self.outcome(msg.cause))
        elif msg.mode in (SupervisorState.MODE_EMERGENCY_STOP, SupervisorState.MODE_INIT):
            self.stopped = True
            if self.stop_at is None:  # what follows a stop is worth recording
                self.stop_at = time.monotonic() + self.after_stop

    def event(self, text):
        """Write something that happened into the trial, if there is one."""
        if self.trial is not None:
            self.trial.event(text)

    def on_calibrations(self, msg):
        """Remember what a node uses, and write into the trial what changes during it."""
        used = {}
        for one in msg.calibrations:
            file = one.file or NOT_SAVED if one.calibrated else None
            used.setdefault(one.calibration, {})[one.unit] = file
        self.hosts[msg.node] = (time.monotonic(), msg.subject, used)
        if self.trial is None or msg.subject != self.subject:
            return
        before = self.used.get(msg.node, {})
        for calibration, units in used.items():
            for unit, file in units.items():
                if file != before.get(calibration, {}).get(unit):
                    self.trial.event(
                        f'calibration {calibration} of {unit} in {msg.node}: {file or "none"}'
                    )
        self.used[msg.node] = used

    def calibrations(self):
        """Give what every node uses now: {node: {calibration: {unit: file}}}.

        A node that is silent is left out, and so is one that still has the files of another
        subject: what it loads after that is written into the trial as an event.
        """
        now = time.monotonic()
        return {
            node: used
            for node, (heard, subject, used) in sorted(self.hosts.items())
            if now - heard < HOST_SILENT and subject == self.subject
        }

    def own_body(self):
        """Whether the description of the body is of the subject, from its file as it is now."""
        if 'human' not in self.descriptions:
            return True  # the setup has no body
        folder = self.store.root / 'subjects' / self.subject if self.subject else None
        now = (self.subject, file.version(folder) if folder else '')
        return body_model.whose(self.descriptions['human']) == now

    def behind(self):
        """Give the nodes that still have the data of another subject, for a trial to wait for.

        They follow in a moment. One that does not has a fault of its own, and holds back no trial
        for ever: the trial says then what it lacks.
        """
        now = time.monotonic()
        nodes = [
            node
            for node, (heard, subject, _) in sorted(self.hosts.items())
            if now - heard < HOST_SILENT and subject != self.subject
        ]
        if not self.own_body():
            nodes.append('/human/model')
        if not nodes:
            self.behind_since = None
        elif self.behind_since is None:
            self.behind_since = now
        elif now - self.behind_since > FOLLOW:
            return []
        return nodes

    def is_ready(self):
        """Whether the next trial can start."""
        free = self.trial is None and self.recording.closing is None and self.recording.free()
        return free and self.room and not self.behind()

    def select_subject(self, request, response):
        """Answer the service that selects the subject."""
        if self.trial is not None:
            response.message = 'a trial is recorded'
        elif self.moving():
            response.message = 'a device may move'
        elif request.subject and not valid(request.subject):
            response.message = 'a subject has letters, digits, "_" and "-" only'
        elif request.subject and not self.store.has(request.subject) and not request.create:
            response.message = f"there is no subject '{request.subject}'"
        elif other := self.needs_another_start(request.subject):
            response.message = other
        else:
            try:
                if request.subject:
                    self.store.create(request.subject)
                self.store.select(request.subject)
                self.subject = request.subject
                self.behind_since = None  # everybody has the whole time again
                self.get_logger().info(f"subject: '{self.subject}'")
                self.publish()
            except OSError as problem:
                response.message = f'it cannot be written: {problem}'
        response.success = not response.message
        return response

    def read_parts(self):
        """Read what of the setup a subject can replace, and what it was started with."""
        path = Path(self.setup).parent / 'used' / PARTS
        return yaml.safe_load(path.read_text()) if self.setup and path.is_file() else None

    def needs_another_start(self, subject):
        """Say why the setup must be started again for a subject, or nothing when it fits.

        A driver reads its settings when it starts. With those that were made for somebody else its
        data would be wrong, and nobody would see it. Nobody at all is always possible.
        """
        if not subject or self.parts is None:
            return ''
        try:
            gets = file.gets(self.parts['own'], file.uses(self.store.subjects / subject))
        except ValueError as problem:
            return str(problem)
        other = [name for name, value in gets.items() if value != self.parts['started_with'][name]]
        if not other:
            return ''
        return (
            f'the setup was started with other settings of {", ".join(other)} than {subject} '
            f'uses: stop it, and start it for {subject}'
        )

    def moving(self):
        """Say whether a device may move now: the supervisor said so, and it still speaks."""
        return bool(self.may_move) and time.monotonic() - self.heard < SILENCE

    def list_subjects(self, _request, response):
        """Answer the service that lists the subjects."""
        response.subjects, response.selected = self.store.names(), self.subject
        return response

    def mark(self, request, response):
        """Answer the service that marks this moment of the trial, or writes the text of a mark."""
        text = request.text.strip()
        if request.number:
            written = self.marked and self.marked.write_mark(request.number, text)
            if written:
                response.mark = self.marks[request.number - 1]
                response.mark.text = text
            else:
                response.message = f'there is no mark {request.number}'
        elif self.trial is None:
            response.message = 'no trial is recorded'
        else:
            stamp = self.get_clock().now().to_msg()
            written = self.trial.mark(text)
            response.mark = Mark(
                number=written['number'], stamp=stamp, seconds=written['seconds'], text=text
            )
            self.marks.append(response.mark)
        response.success = not response.message
        if response.success:
            self.publish()  # so that the recording has it, at this moment
        return response

    # -- Trials ---------------------------------------------------------------------------------

    def open(self, msg, protocol):
        """Start a trial for the protocol that started."""
        self.recording.begin()  # before anything else: the device may move already
        self.used = self.calibrations()
        self.trial = self.store.open_trial(
            self.subject,
            protocol,
            self.devices,
            self.recording.recorder.topics,
            self.recording.recorder.not_recorded,
            copy.deepcopy(self.used),  # the trial keeps what was in use at its start
            self.setup,
            {node: dict(new) for node, new in sorted(self.settings.changed.items()) if new},
        )
        self.recording.of(self.trial)
        self.angles.begin()
        self.opened.append(self.trial)
        self.to_copy.append(self.trial)
        self.folder = str(self.trial.folder)
        self.marked, self.marks = self.trial, []
        self.ended = ''
        self.problems = set()
        self.recovered = self.stopped = False
        self.stop_at = None
        self.trial.event(f'{MODES[msg.mode]}: {msg.reason}')
        self.keep_files()
        try:
            late = self.once.write(self.store.staging / 'once', self.trial.folder / SENT_ONCE)
            what = f'{", ".join(late)} had not arrived yet' if late else ''
        except (OSError, RuntimeError, StopIteration) as problem:
            what = repr(problem)  # some have no text
        if what:
            self.recording.lacks(self.trial, f'{SENT_ONCE} is not complete: {what}')
        self.get_logger().info(f'trial {self.trial.name} of {protocol}: {self.folder}')
        self.publish()

    def keep_files(self):
        """Write what the trial keeps of this moment, all of it small."""
        folder = self.trial.folder
        try:
            for device, description in self.descriptions.items():
                if device != 'human' or self.own_body():
                    (folder / f'{device}.urdf').write_text(description)
                else:
                    who = self.subject or 'nobody'
                    what = f'the body is not the one of {who}: /human/model did not follow yet'
                    self.recording.lacks(self.trial, what)
            self.store.keep_measurements(self.subject, folder)
            silent = self.settings.write(folder / PARAMETERS)
        except OSError as problem:
            self.trial.event(f'a file of the trial cannot be written: {problem}')
        else:
            if silent:
                who = ', '.join(silent)
                self.trial.event(f'{PARAMETERS} is not complete: {who} did not answer yet')

    def copy_calibrations(self, recorded):
        """Have the calibrations of a trial copied, once it is recorded, and take the results.

        The thread only copies files. What a trial says is written here, and nowhere else.
        """
        while recorded and self.to_copy:
            trial = self.to_copy.pop(0)
            copies = self.copier.submit(
                self.store.keep_calibrations, trial.data['calibrations'], trial.folder
            )
            self.copied.append((trial, copies))
        while self.copied and self.copied[0][1].done():
            trial, copies = self.copied.pop(0)
            for missing in copies.result():
                trial.event(missing)

    def outcome(self, cause):
        """Say how a trial ended, from what brought the supervisor back to standby."""
        if self.stopped:
            return 'emergency_stop'
        if self.recovered:
            return 'failed'  # also when the operator stopped the recovery: the protocol failed
        if cause == SupervisorState.CAUSE_STOP:
            return 'stopped'
        if cause != SupervisorState.CAUSE_TREE_DONE:
            return 'failed'
        return 'completed'

    def close(self, outcome):
        """End the trial: write its outcome, and end its recording."""
        trial, self.trial = self.trial, None
        trial.close(outcome)
        self.ended = outcome
        self.stop_at = None
        if self.angles.missing():
            self.recording.lacks(trial, 'no joint angle of the person: is the pose calibrated?')
        self.recording.end()
        self.get_logger().info(f'trial {trial.name}: {outcome}')
        self.publish()

    # -- All the time ---------------------------------------------------------------------------

    def quiet(self):
        """Say whether no device may move, by what the supervisor said last."""
        return self.mode is not None and not self.may_move

    def look(self):
        """Look at the disk and, in the moments in which nothing may move, at the other nodes."""
        self.look_at_disk()
        for trial in self.opened:
            if trial.unsaved:  # there may be space again
                trial.save()
        if self.quiet():
            self.once.look()
            self.settings.look()

    def look_at_disk(self):
        """Look at the free space for the data, and write into the trial that there is little."""
        root = self.store.root
        try:
            free = shutil.disk_usage(root).free
            self.disk = f'only {free / 1e6:.0f} MB are free in {root}' if free < LOW else ''
        except OSError as problem:
            free, self.disk = 0, f'{root} cannot be read: {problem.strerror}'
        self.room = free >= FULL
        kind = 'little space' if self.room else 'no space'
        if self.trial is None or not self.disk or kind in self.problems:
            return
        self.problems.add(kind)
        if self.room:
            self.trial.event(self.disk)
        else:
            self.recording.lacks(self.trial, f'{self.disk}: its recording may be cut')

    def check(self):
        """Look at the recorder and at the clock, and go on with what is done in small steps."""
        quiet = self.quiet()
        if quiet and not self.was_quiet:
            self.look()  # not with its timer: the next trial may start before
        self.was_quiet = quiet
        self.recording.check(quiet, self.room)
        if quiet:
            self.settings.step()
        self.copy_calibrations(recorded=self.recording.waiting_since is None)
        if self.trial is None:
            if self.is_ready() != self.ready:
                self.publish()
            return
        self.angles.look()
        now = time.monotonic()
        if self.stop_at is not None and now > self.stop_at:
            self.close('emergency_stop')
        elif now - self.heard > SILENCE:
            self.trial.event('the supervisor is silent')
            self.close('interrupted')

    def publish(self):
        """Publish the state."""
        msg = SessionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.subject = self.subject
        # a trial counts until its recording is in its folder
        trial = self.trial or self.recording.closing
        msg.trial = trial.name if trial else ''
        msg.protocol = trial.data['protocol'] if trial else ''
        msg.recording = self.recording.writes
        msg.folder = self.folder
        msg.outcome = self.ended
        msg.problem = self.recording.problem
        msg.marks = self.marks
        msg.ready = self.ready = self.is_ready()
        msg.sensors = self.sensors
        self.state_pub.publish(msg)

    def wrong(self):
        """Give what is wrong, each with its level for /diagnostics."""
        recording, found = self.recording, []
        for problem in (recording.failed, recording.trouble):
            if problem:
                found.append((DiagnosticStatus.ERROR, problem))
        if self.disk and self.room:
            found.append((DiagnosticStatus.WARN, self.disk))
        elif self.disk:
            found.append((DiagnosticStatus.ERROR, f'{self.disk}: the recorder is not ready'))
        for trial in self.opened:
            if trial.unsaved:
                what = f'the file of {trial.name} cannot be written: {trial.unsaved}'
                found.append((DiagnosticStatus.ERROR, what))
        if self.trial is not None and recording.waiting_since is not None:
            what = f'{self.trial.name} is not recorded: the recorder is not ready'
            found.append((DiagnosticStatus.WARN, what))
        elif self.trial is None and recording.problem:
            what = f'{Path(self.folder).name}: {recording.problem}'
            found.append((DiagnosticStatus.WARN, what))
        for problem in self.settings.problems():
            found.append((DiagnosticStatus.WARN, problem))
        return found

    def report(self):
        """Say on /diagnostics how the session is."""
        status = DiagnosticStatus(name=self.get_fully_qualified_name())
        wrong = self.wrong()
        said = [what for _, what in wrong]
        if wrong:
            status.level = max(level for level, _ in wrong)
        if self.trial is None and self.recording.ready() and (nodes := self.behind()):
            said.append(f'{", ".join(nodes)}: not the data of the subject yet')
        if not said and self.trial is not None:
            said = [f'recording {self.trial.name}']
        elif not said:
            said = ['ready' if self.recording.ready() else 'the recorder starts']
        status.message = '; '.join(said)
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics_pub.publish(msg)

    def end(self):
        """Close what is open, when the node ends."""
        if self.trial is not None:
            self.trial.event('the session ended')
            self.trial.close('interrupted')
        self.recording.stop()
        self.copy_calibrations(recorded=True)
        self.copier.shutdown()
        self.copy_calibrations(recorded=True)


def main():
    """Run the node until it is told to end."""
    rclpy.init()
    node = SessionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
        # else it was told to end while it took a message, which rclpy does not expect
    finally:
        # it ends already: a second Ctrl-C would leave the recording without its trial
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.end()
        rclpy.try_shutdown()
