"""HORUS from Python: everything that an operator or a study does, without the page.

    from horus_commander import Horus

    with Horus() as horus:
        horus.select('S01', create=True)
        horus.run('Walk')                                # a protocol of the setup

        with horus.program('exo', name='my_study') as exo:   # or a program of your own
            exo.run('home')
            exo.run('walk', duration=10, speed=0.6)

It uses the same topics, services and actions as every other program, so nothing here is special:
the supervisor decides, the safety controllers limit and stop, and the session records it.

What HORUS refuses, and what fails, is a HorusError with the reason as its text.
"""

import atexit
from contextlib import contextmanager
from copy import deepcopy
from dataclasses import dataclass
import math
import os
from pathlib import Path
import sys
import threading
import time

# A program finds HORUS only with its middleware and its range (see horus_common). They must be set
# before ROS starts, and what is set already stays.
os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
# The setup file of ROS sets the range SUBNET in every terminal. With it, a HORUS that keeps inside
# the computer is heard only after 3 to 8 s, unless a program asks this computer directly too.
_peers = os.environ.get('ROS_STATIC_PEERS', '')
if 'localhost' not in _peers:
    os.environ['ROS_STATIC_PEERS'] = f'localhost;{_peers}'.strip(';')

# ruff: noqa: E402
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.exceptions import InvalidHandle
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from horus_msgs.action import Calibrate, ExecuteBehavior
from horus_msgs.msg import (
    BehaviorInputs,
    BodyState,
    CalibrationState,
    DeviceState,
    EmergencyStop,
    JointLimits,
    SessionState,
    SetupState,
    SupervisorState,
)
from horus_msgs.srv import (
    ListCalibrations,
    ListSubjects,
    LoadCalibration,
    ManageLifecycleNodes,
    MarkTrial,
    SelectSubject,
    SetInputs,
    SetJointLimits,
    SetMeasurements,
    StartSetup,
    SupervisorCommand,
)

MODES = {
    SupervisorState.MODE_INIT: 'INIT',
    SupervisorState.MODE_STANDBY: 'STANDBY',
    SupervisorState.MODE_RUN: 'RUN',
    SupervisorState.MODE_RECOVERY: 'RECOVERY',
    SupervisorState.MODE_EMERGENCY_STOP: 'EMERGENCY_STOP',
}
DOES = {  # what a device does
    DeviceState.STATE_STARTING: 'starting',
    DeviceState.STATE_OFF: 'off',
    DeviceState.STATE_READY: 'ready',
    DeviceState.STATE_MOVING: 'moving',
    DeviceState.STATE_STOPPED: 'stopped',
    DeviceState.STATE_FAILED: 'failed',
    DeviceState.STATE_ACTUATORS_OFF: 'the actuators',  # the reason says the rest: they are off
}
MOVING = (SupervisorState.MODE_RUN, SupervisorState.MODE_RECOVERY)  # a device may move
SILENT = 1.0  # a state older than this is not known any more [s]
SESSION_SILENT = 3.0  # the same for the session, which speaks once per second [s]
BEAT = 0.25  # between two heartbeats [s]
SETTLES = 1.0  # after the first of several nodes was heard, the others are too [s]
CLOSING = 5.0  # longest wait for the recording of a trial that ended [s]
NO_SESSION = 'no session runs: nothing is recorded'
RECORDER = 30.0  # longest wait for a recorder that is made ready for the next trial [s]
# Why a start can be refused for a moment only: it is asked again, so long at most [s].
PASSES = {
    'operator is not connected': 5.0,
    'only just connected': 5.0,
    'no heartbeat': 5.0,
    'it still has the calibrations and limits of': 5.0,  # of the subject before
    'has not taken the limits of the subject': 5.0,  # it only just started
    'its calibration node says nothing': 5.0,  # the same
    'the subject is not known yet': 5.0,  # it only just started
    'the joint limits of the body of': 5.0,  # the subject was only just selected
    'the limit of the subject for': 5.0,  # it is just being written
    'try again': 5.0,  # the device is just being switched
    'the session is silent': 5.0,
    'the recorder is not ready': RECORDER,
}
MANAGER = '/horus/lifecycle_manager'
SESSION = '/horus/session'
MARK = f'{SESSION}/mark'
GONE = 10.0  # a supervisor that is silent for so long does not come back [s]
LOOKS = 0.5  # between two looks whether the node that is waited for is still there [s]
SHORT = 0.2  # longest wait while the devices should stop already [s]
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class HorusError(Exception):
    """HORUS refused something, or it failed. The text says why."""


def _passes(answer):
    """Give how long it is worth asking again after this refusal [s]: 0 when it is not."""
    return next((longest for text, longest in PASSES.items() if text in answer), 0.0)


@dataclass
class Outcome:
    """How a protocol or a program ended."""

    succeeded: bool
    reason: str  # for people, e.g. "Walk is done"
    folder: str = ''  # of its trial, empty when it was none
    problem: str = ''  # what the recording of the trial lacks, empty when nothing


@dataclass
class Saved:
    """A result of a calibration that was saved for the subject, and can be used again."""

    file: str
    time: str  # when it was made
    result: str  # what it holds, for people
    used: bool  # it is the one in use


class Horus:
    """The connection to HORUS. Use it with `with`, so that it ends what it started."""

    # -- Start and end -------------------------------------------------------------------------

    def __init__(self, name='', timeout=5.0):
        """Connect. Nothing is asked of HORUS yet.

        `name` says who you are: HORUS shows it, and a protocol that you start goes on only while
        you are there. `timeout` [s] is the longest wait for an answer.
        """
        self.name = name or f'{Path(sys.argv[0]).stem or "python"} {os.getpid()}'
        self.timeout = timeout
        self._news = threading.Condition()
        self._context = Context()
        rclpy.init(context=self._context)
        self.node = rclpy.create_node(  # for subscriptions of your own
            f'horus_commander_{os.getpid()}_{id(self) % 10000}', context=self._context
        )
        self._supervisor = None
        self._supervisor_at = 0.0
        self._session = None
        self._session_at = 0.0  # when it spoke last [s]
        self._closed = False
        self._folder = ''  # of the trial before the one that runs
        self._waits = False  # a recorder waited when it was started
        self._no_trial = False  # what runs, or ran last, is a protocol that is not recorded
        self._recorder = ''  # what the session says of its recorder
        self._setup = None
        self._body = None
        self._calibrations = {}
        self._calibrations_at = 0.0  # when the first one was heard [s]
        self._nodes = {}
        self._ended = None  # how the protocol that runs ended
        self._clients = {}
        self._read = {}
        self._devices = {}
        self._beating = None  # set to end the heartbeat
        self._beater = None
        self._within = None  # a program must use this object so often, or the heartbeat ends [s]
        self._used = 0.0  # when it did last [s]
        self._inside = 0  # calls of this object that the program is in now
        sub, news = self.node.create_subscription, self._hear
        sub(SupervisorState, '/horus/supervisor/state', self._on_supervisor, 10)
        sub(SessionState, '/horus/session/state', self._on_session, LATCHED)
        sub(SetupState, '/horus/launcher/state', news('_setup'), LATCHED)
        sub(BodyState, '/human/model/state', news('_body'), LATCHED)
        sub(CalibrationState, '/horus/calibrations', self._on_calibrations, QoSProfile(
            depth=50, reliability=LATCHED.reliability, durability=LATCHED.durability))  # fmt: skip
        sub(DiagnosticArray, '/diagnostics', self._on_diagnostics, 50)
        self._stop = self.node.create_publisher(EmergencyStop, '/horus/supervisor/estop', 10)
        self._beat = self.node.create_publisher(String, '/horus/supervisor/heartbeat', 10)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()
        atexit.register(self.close)  # a program that ends without `with` or `close`

    def __enter__(self):
        """Use it with `with`."""
        return self

    def __exit__(self, kind, error, trace):
        """End what was started, and disconnect."""
        self.close()

    def close(self):
        """Stop the protocol that this object started, if it still runs, and disconnect.

        The end of a program does it too.
        """
        if self._closed:
            return
        atexit.unregister(self.close)
        if self._beating and self._supervisor and self._supervisor.requester == self.name:
            try:
                self.stop()
            except HorusError:
                pass  # it ended by itself
        self._closed = True  # first the threads, then what they use
        if self._beating:
            self._beating.set()
            self._beater.join(2.0)
        self._executor.shutdown()
        self._thread.join(2.0)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self._context)

    def _spin(self):
        """Hear HORUS, in a thread of its own: a program may wait without missing anything."""
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass
        except InvalidHandle:
            if not self._closed:  # else what it waited for is gone
                raise

    # -- What HORUS says -----------------------------------------------------------------------

    def _hear(self, name):
        """Make a callback that keeps the last message."""

        def keep(msg):
            with self._news:
                setattr(self, name, msg)
                self._news.notify_all()

        return keep

    def _on_supervisor(self, msg):
        with self._news:
            before, self._supervisor = self._supervisor, msg
            self._supervisor_at = time.monotonic()
            if msg.mode == SupervisorState.MODE_RUN:
                self._no_trial = msg.tree in msg.not_recorded
            if before and before.mode in MOVING and msg.mode != before.mode:
                done = msg.cause == SupervisorState.CAUSE_TREE_DONE
                succeeded = done and before.mode == SupervisorState.MODE_RUN
                if self._ended is None or msg.mode not in MOVING:
                    first = self._ended[1] if self._ended else ''  # why the recovery ran
                    self._ended = (succeeded, first or msg.reason)
            self._news.notify_all()

    def _on_session(self, msg):
        with self._news:
            self._session, self._session_at = msg, time.monotonic()
            self._news.notify_all()

    def _on_calibrations(self, msg):
        with self._news:
            if not self._calibrations:
                self._calibrations_at = time.monotonic()
            self._calibrations[msg.node] = msg
            self._news.notify_all()

    def _on_diagnostics(self, msg):
        for status in msg.status:
            if status.name == MANAGER:
                self._nodes = {one.key: one.value for one in status.values}
            elif status.name == SESSION:
                self._recorder = status.message

    @contextmanager
    def _use(self):
        """Count what is inside as the program that uses this object, see `program`."""
        with self._news:
            self._inside += 1
        try:
            yield
        finally:
            with self._news:
                self._inside -= 1
                self._used = time.monotonic()

    def _wait(self, done, what, timeout=None):
        """Wait until a condition holds; fail with `what` when it does not in time."""
        with self._use(), self._news:
            if not self._news.wait_for(done, self.timeout if timeout is None else timeout):
                raise HorusError(what() if callable(what) else what)

    @property
    def state(self):
        """What the supervisor says now, as horus_msgs/SupervisorState."""
        self._wait(
            lambda: self._supervisor and time.monotonic() - self._supervisor_at < SILENT,
            'the supervisor says nothing: does HORUS run?',
        )
        return self._supervisor

    @property
    def mode(self):
        """The mode: INIT, STANDBY, RUN, RECOVERY or EMERGENCY_STOP."""
        return MODES.get(self.state.mode, '?')

    @property
    def problems(self):
        """What stops HORUS or what it waits for, the worst first; empty when nothing does."""
        return [*self.state.faults, *self.state.waiting]

    @property
    def protocols(self):
        """The protocols of the setup, by name."""
        return list(self.state.protocols)

    def read(self, topic, max_age=None):
        """Give the newest message of any topic, for example of the person.

        The first call subscribes, and waits for a message. With `max_age` [s] an older one is an
        error: a loop must not go on with data that stopped.

            activation = horus.read('/human/emg/muscle_activation', max_age=0.2)
        """
        if topic not in self._read:
            types = []
            end = time.monotonic() + self.timeout
            while not types and time.monotonic() < end:
                types = dict(self.node.get_topic_names_and_types()).get(topic, [])
                time.sleep(0.02)
            if not types:
                raise HorusError(f'nobody publishes {topic}')
            self._read[topic] = (None, 0.0)

            def keep(msg):
                with self._news:
                    self._read[topic] = (msg, time.monotonic())
                    self._news.notify_all()

            quality = qos_profile_sensor_data
            for one in self.node.get_publishers_info_by_topic(topic):
                if one.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL:
                    quality = LATCHED
            self.node.create_subscription(get_message(types[0]), topic, keep, quality)

        def fresh():
            msg, at = self._read[topic]
            return msg is not None and (max_age is None or time.monotonic() - at <= max_age)

        self._wait(fresh, f'no data on {topic}', self.timeout if max_age is None else max_age)
        return self._read[topic][0]

    # -- Ask -----------------------------------------------------------------------------------

    def _client(self, kind, name):
        """Give the client of a service, always the same one."""
        if name not in self._clients:
            self._clients[name] = self.node.create_client(kind, name)
        return self._clients[name]

    def _call(self, kind, name, request, timeout=None):
        """Call a service, and give its answer."""
        client = self._client(kind, name)
        timeout = self.timeout if timeout is None else timeout
        if not client.wait_for_service(timeout):
            raise HorusError(f'{name} is not there')
        return self._answer(client.call_async(request), timeout, f'{name} does not answer')

    def _answer(self, future, timeout, what, there=lambda: True):
        """Wait for a future, from the thread of the program, while `there` holds."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        end = time.monotonic() + timeout
        with self._use():
            while not done.wait(max(0.0, min(LOOKS, end - time.monotonic()))):
                if time.monotonic() >= end:
                    raise HorusError(what)
                if not there():
                    raise HorusError(f'{what}, and its node is gone')
        return future.result()

    def _ask(self, kind, name, request, timeout=None):
        """Call a service that answers with success and message; a refusal is an error."""
        return self._done(name, self._call(kind, name, request, timeout))

    def _work(self, kind, name, request):
        """Do the same with one that works first, and wait as long as its program lives."""
        client = self._client(kind, name)
        if not client.wait_for_service(self.timeout):
            raise HorusError(f'{name} is not there')
        fewest = self.node.count_services(name)

        def lives():
            # One that dies is started again, and the dead one is seen for some seconds more.
            nonlocal fewest
            count = self.node.count_services(name)
            fewest = min(fewest, count)
            return 0 < count <= fewest

        what = f'{name} does not answer'
        answer = self._answer(client.call_async(request), math.inf, what, lives)
        return self._done(name, answer)

    @staticmethod
    def _done(name, answer):
        """Give an answer that says success, and make an error of any other."""
        if not answer.success:
            raise HorusError(answer.message or f'{name} refused')
        return answer

    def _command(self, command, **fields):
        """Ask the supervisor for something."""
        request = SupervisorCommand.Request(command=command, requester=self.name, **fields)
        # a reset first starts devices again, which takes longer than any other answer
        self._ask(SupervisorCommand, '/horus/supervisor/command', request, 30.0)

    # -- The operator --------------------------------------------------------------------------

    def attend(self):
        """Be the operator: from now on HORUS knows that somebody is there. `start` does it too.

        HORUS waits for an operator before anything can move. While your protocol runs, the end of
        your program is an emergency stop.
        """
        if self._beating:
            return
        self._beating = threading.Event()

        def beat():
            while not self._beating.wait(BEAT) and self._context.ok():
                if self._alive():
                    self._beat.publish(String(data=self.name))

        self._beater = threading.Thread(target=beat, daemon=True)
        self._beater.start()

    def _alive(self):
        """Whether the program does what `program` asks of it with `within`."""
        with self._news:
            within = self._within
            return not within or self._inside or time.monotonic() - self._used < within

    def ready(self, timeout=30.0):
        """Be the operator, and wait until a protocol can start: STANDBY, and nothing is missing.

        A sensor that the operator stopped may be missing, or one that was just started again.
        """
        self.attend()
        self._wait(
            lambda: (
                self._supervisor
                and self._supervisor.mode == SupervisorState.MODE_STANDBY
                and not self._supervisor.waiting
            ),
            lambda: (
                f'HORUS is in {self.mode}: {"; ".join(self.problems) or self.state.reason}'
                if self._supervisor
                else 'the supervisor says nothing: does HORUS run?'
            ),
            timeout,
        )

    def _begin(self, command, **fields):
        """Start something that moves devices, and wait for what is only missing for a moment.

        HORUS must have seen this operator, and a trial needs a recorder that is ready.
        """
        self.attend()
        since = time.monotonic()
        while True:
            self._folder = self._session.folder if self._session else ''
            self._waits = bool(self._session and self._session.ready)
            self._ended = None
            try:
                return self._command(command, **fields)
            except HorusError as error:
                longest = _passes(str(error))
                if 'not possible in INIT' in str(error):
                    # it may wait for nothing but an operator, which this object is now
                    missing = [one for one in self._supervisor.waiting if not _passes(one)]
                    if missing:
                        raise HorusError(f'HORUS still starts: {missing[0]}') from error
                    longest = self.timeout
                if time.monotonic() - since > longest:
                    if longest == RECORDER and self._recorder:
                        raise HorusError(f'{error}: {self._recorder}') from error
                    raise
                with self._use():
                    time.sleep(0.1)

    def start(self, protocol):
        """Start a protocol, and go on. `wait` waits for its end, `stop` ends it."""
        self._begin(SupervisorCommand.Request.COMMAND_START, protocol=protocol)

    def wait(self, timeout=None):
        """Wait for the end of what runs, and say how it ended, as an Outcome."""
        end = time.monotonic() + (threading.TIMEOUT_MAX if timeout is None else timeout)
        while True:
            left = max(0.0, end - time.monotonic())
            try:
                self._wait(
                    lambda: self._ended is not None and self._supervisor.mode not in MOVING,
                    'it still runs',
                    min(left, LOOKS),
                )
                break
            except HorusError:
                if time.monotonic() - self._supervisor_at > GONE:
                    raise HorusError('the supervisor is gone: nobody says how it ends') from None
                if left <= LOOKS:
                    raise
        succeeded, reason = self._ended
        return Outcome(succeeded, reason, *self._recorded())

    def _recorded(self):
        """Give the folder of the trial that ended, and what its recording lacks.

        The recorder hands the recording over a moment after the end. A protocol that is not
        recorded has neither.
        """
        if self._no_trial:
            return '', ''
        end = time.monotonic() + CLOSING
        while self._session and self._session.trial and time.monotonic() < end:
            time.sleep(0.02)
        if self._session is None or time.monotonic() - self._session_at > SESSION_SILENT:
            return '', NO_SESSION
        if self._session.folder != self._folder:
            return self._session.folder, self._session.problem
        # else the session missed it
        return '', '' if self._waits else 'no recorder was ready: nothing is recorded'

    def run(self, protocol, timeout=None):
        """Run a protocol to its end. When it does not succeed, that is an error.

        When you stop waiting for it, with Ctrl-C or after `timeout` [s], it is stopped.
        """
        try:
            self.start(protocol)
            outcome = self.wait(timeout)
        except BaseException:
            # a start that was just asked is heard a moment later
            self._quietly(self._wait, self._mine, 'it does not run', SHORT)
            if self._mine():
                self._quietly(self.stop)
            raise
        if not outcome.succeeded:
            raise HorusError(outcome.reason)
        return outcome

    def _mine(self):
        """Whether something runs that this object started."""
        state = self._supervisor
        return bool(state and state.mode in MOVING and state.requester == self.name)

    def finish(self):
        """Ask what moves now to end in its own way: a walk ends its step.

        A protocol goes on with its next step. `stop` ends all of it, where the devices are.
        """
        refused = []
        moving = list(self.state.may_move)
        for name in moving:
            try:
                self.device(name).finish()
            except HorusError as error:
                refused.append(f'{name}: {error}')
        if len(refused) == len(moving):
            raise HorusError('; '.join(refused) or 'nothing runs')

    def stop(self):
        """Stop what runs, and go to STANDBY."""
        self._command(SupervisorCommand.Request.COMMAND_STOP)

    def emergency_stop(self):
        """Stop every device, and wait until HORUS says that it did.

        It does not replace a physical emergency stop.
        """
        since = time.monotonic()
        while time.monotonic() - since < self.timeout:
            self._stop.publish(EmergencyStop(source=self.name, pressed=True))
            time.sleep(0.05)
            mode = self._supervisor.mode if self._supervisor else None
            if mode == SupervisorState.MODE_EMERGENCY_STOP and self._supervisor_at > since:
                self._stop.publish(EmergencyStop(source=self.name, pressed=False))
                return
        raise HorusError('the emergency stop is NOT CONFIRMED: use the button of the device')

    def reset(self):
        """Release an emergency stop, and start devices that failed again."""
        self.attend()  # without an operator it would wait in INIT
        end = time.monotonic() + 1.5  # a stop that nobody releases counts for 1 s
        while True:
            try:
                self._command(SupervisorCommand.Request.COMMAND_RESET)
                break
            except HorusError as error:
                if 'still pressed' not in str(error) or time.monotonic() > end:
                    raise
                time.sleep(0.1)
        self.ready()

    # -- Devices -------------------------------------------------------------------------------

    def device(self, name):
        """Give one device by its name. To move it, use `program`."""
        if name not in self._devices:
            self._devices[name] = Device(self, name)
        return self._devices[name]

    @contextmanager
    def program(self, *devices, name='', within=None):
        """Move devices with a program of your own, under the rules of a protocol.

        Gives the device, or one for each when there are more. The end of the block ends it. An
        error inside stops it, and is written into the trial.

            with horus.program('exo', 'stim', name='hybrid') as (exo, stim):
                walk = exo.start('walk', speed=0.6)
                stim.run('pulse', duration=10)
                walk.finish()

        HORUS stops the devices when your program dies. With `within` [s] also when it hangs: when
        it uses nothing of this object for so long, HORUS hears no operator any more, and stops
        after the time that it gives every operator. To wait in a call of this object is no hang.
        """
        if within is not None and not within > 0.0:
            raise HorusError('`within` must be more than 0 s')
        name = name or Path(sys.argv[0]).stem or 'program'
        request = SupervisorCommand.Request
        self._client(MarkTrial, MARK)  # it is there when an error has to be written
        self._begin(request.COMMAND_PROGRAM, protocol=name, devices=list(devices))
        given = [self.device(one) for one in devices]
        self._used, self._within = time.monotonic(), within
        try:
            yield given[0] if len(given) == 1 else tuple(given)
        except BaseException as error:
            self._within = None
            if self._ended is None:  # HORUS did not stop it already
                self._quietly(self._explain, f'{type(error).__name__}: {error}')
                self._quietly(self.stop)
            raise
        self._within = None
        if self._ended is not None:
            raise HorusError(self._ended[1])
        self._command(request.COMMAND_DONE)

    def _explain(self, error):
        """Mark why a program ended. The devices still move, so it waits for nearly nothing."""
        client = self._client(MarkTrial, MARK)
        if client.service_is_ready():
            request = MarkTrial.Request(text=f'the program ended with {error}')
            self._answer(client.call_async(request), SHORT, 'the session does not answer')

    @staticmethod
    def _quietly(what, *arguments):
        """Do something on the way out of an error, which must stay the one that is seen."""
        try:
            what(*arguments)
        except HorusError:
            pass

    # -- The session ---------------------------------------------------------------------------

    @property
    def subject(self):
        """The selected subject, empty when there is none."""
        return self._kept().subject

    @property
    def trial(self):
        """The folder of the trial that is recorded, or of the last one."""
        return self._kept().folder

    def _kept(self):
        """Give what the session says now."""
        self._wait(
            lambda: self._session and time.monotonic() - self._session_at < SESSION_SILENT,
            NO_SESSION,
        )
        return self._session

    def subjects(self, setup=''):
        """Give the names of all subjects: of the setup that runs, or of one before its start."""
        node = 'launcher' if setup else 'session'
        request = ListSubjects.Request(setup=setup)
        answer = self._call(ListSubjects, f'/horus/{node}/list_subjects', request)
        if answer.message:
            raise HorusError(answer.message)
        return list(answer.subjects)

    def select(self, subject, create=False):
        """Select the subject of the next trials; '' for none. `create` makes a new one."""
        request = SelectSubject.Request(subject=subject, create=create)
        self._ask(SelectSubject, '/horus/session/select_subject', request)
        self._wait(lambda: self._kept().subject == subject, 'the session does not select it')

    def mark(self, text='', number=0):
        """Mark this moment of the trial that is recorded, and give the mark (horus_msgs/Mark).

        The text may come later: with the `number` of a mark its text is written again, also when
        its trial has ended and no other one has started.
        """
        request = MarkTrial.Request(text=text, number=number)
        return self._ask(MarkTrial, MARK, request).mark

    @property
    def marks(self):
        """The marks of the trial that is recorded, or of the last one."""
        return list(self._kept().marks)

    def measure(self, proportions='', **measurements):
        """Write body measurements of the subject, e.g. height=1.75 [m], mass=70.0 [kg].

        The names are the fields of human_msgs/Anthropometrics; those that are left out stay.
        """
        subject = self._measured()
        body = deepcopy(self._body.measurements)
        for name, value in measurements.items():
            if name.startswith('_') or not hasattr(body, name):
                raise HorusError(f'{name} is no measurement: see human_msgs/Anthropometrics')
            setattr(body, name, float(value))
        request = SetMeasurements.Request(proportions=proportions, measurements=body)
        self._ask(SetMeasurements, '/human/model/set_measurements', request)
        with self._news:
            if self._body.subject == subject:
                self._body.measurements = body  # for the next one, before the model says it

    @property
    def limits(self):
        """How far each joint of the subject goes [rad]: {joint: horus_msgs/JointLimits}.

        `min_given` and `max_given` say which sides are of this subject; the others are of a normal
        person. The safety controller of a device keeps its joints within them.
        """
        self._measured()
        return {one.joint: one for one in self._body.limits}

    def limit(self, joint, least=None, most=None):
        """Write how far a joint of the subject goes [rad], e.g. ('right_knee_sagittal', 0.0, 1.6).

        A side that is left out is the one of a normal person again.
        """
        subject = self._measured()
        one = JointLimits(joint=joint, min_given=least is not None, max_given=most is not None)
        one.min = float(least) if one.min_given else math.nan
        one.max = float(most) if one.max_given else math.nan
        request = SetJointLimits.Request(limits=[one])
        self._ask(SetJointLimits, '/human/model/set_joint_limits', request)

        def shown():
            now = {each.joint: each for each in self._body.limits}.get(joint, JointLimits())
            sides = (now.min_given, now.max_given) == (one.min_given, one.max_given)
            return self._body.subject != subject or (
                sides
                and (not one.min_given or abs(now.min - one.min) < 1e-4)
                and (not one.max_given or abs(now.max - one.max) < 1e-4)
            )

        self._wait(shown, 'the body model does not say the new limit')

    def _measured(self):
        """Wait until the body of the selected subject is known, and give the subject."""
        subject = self.subject
        if not subject:
            raise HorusError('no subject is selected')
        # the model follows the session a moment later: until then it has the body of somebody else
        self._wait(
            lambda: self._body and self._body.subject == subject,
            f'the body of {subject} is not known: does /human/model run?',
        )
        return subject

    # -- Calibration ---------------------------------------------------------------------------

    def calibrations(self):
        """Give the calibrations of every node: {node: [horus_msgs/Calibration, ...]}."""
        self._wait(lambda: self._calibrations, 'no node has calibrations')
        # each node says its own, and a new connection hears them one after the other
        time.sleep(max(0.0, self._calibrations_at + SETTLES - time.monotonic()))
        return {node: list(msg.calibrations) for node, msg in sorted(self._calibrations.items())}

    def calibrate(self, node, calibration, unit='', values=(), duration=0.0, wait=True):
        """Run a calibration of a node, e.g. ('/human/emg', 'mvc'), and give its summary.

        Without `unit` all of them. `values` are for one that is typed. Ctrl-C cancels it: nothing
        is saved. With wait=False it gives the Goal: its `finish()` ends one that collects until
        you say that it is done.
        """
        goal = Calibrate.Goal(
            calibration=calibration,
            unit=unit,
            values=[float(value) for value in values],
            duration=float(duration),
        )
        sent = Goal(self, Calibrate, f'{node}/calibrate', goal, f'{node} {calibration}')
        sent.finishes = f'{node}/finish'
        return sent.wait().summary if wait else sent

    def saved_calibrations(self, node, calibration, unit):
        """Give the saved results of one unit for the selected subject: [Saved, ...], newest first.

        horus.saved_calibrations('/human/emg', 'mvc', 'right_rectus_femoris')
        """
        self._follows(node)
        request = ListCalibrations.Request(calibration=calibration, unit=unit)
        answer = self._call(ListCalibrations, f'{node}/list_calibrations', request)
        if answer.message:
            raise HorusError(f'{node} {calibration}: {answer.message}')
        found = zip(answer.files, answer.times, answer.results, strict=True)
        return [Saved(*one, used=one[0] == answer.in_use) for one in found]

    def load_calibration(self, node, calibration, unit, file):
        """Use a saved result again, by its file, until a new calibration of that unit."""
        self._follows(node)
        request = LoadCalibration.Request(calibration=calibration, unit=unit, file=file)
        self._ask(LoadCalibration, f'{node}/load_calibration', request)
        self._wait(
            lambda: file in (one.file for one in self._calibrations[node].calibrations),
            f'{node} does not say that it uses {file}',
        )

    def _follows(self, node):
        """Wait until a node uses the files of the subject that is selected, a moment later."""
        subject = self.subject
        self._wait(
            lambda: node in self._calibrations and self._calibrations[node].subject == subject,
            f'{node} has no calibrations of the subject, or it does not run',
        )

    # -- Sensors -------------------------------------------------------------------------------

    def sensors(self):
        """Give the drivers of the setup, with the buttons that it gives them.

        {node: horus_msgs/Sensor}, in the order of the setup.
        """
        return {one.node: one for one in self._kept().sensors}

    def press(self, sensor, button):
        """Call a service of a driver by the name of its button, and give what the driver says.

            horus.press('imus', 'Calibrate')

        `sensor` is the name in the setup, or the node. It is not done while a protocol runs. It
        does not ask first, also when the button says so (`confirm`): that is for people.
        """
        node = sensor if sensor.startswith('/') else f'/sensors/{sensor}'
        one = self.sensors().get(node)
        if one is None:
            raise HorusError(f'the setup has no sensor {node}')
        buttons = {button.name: button for button in one.buttons}
        if button not in buttons:
            names = ', '.join(buttons) or 'no button'
            raise HorusError(f"{node} has no button '{button}': it has {names}")
        if self.state.mode in MOVING:
            raise HorusError('a protocol runs')
        service = buttons[button].service
        self._offered(service)
        return self._work(Trigger, service, Trigger.Request()).message

    def _offered(self, service):
        """Wait until a service is there, and refuse one that is no std_srvs/Trigger."""
        end = time.monotonic() + self.timeout
        types = []
        while not types and time.monotonic() < end:
            types = dict(self.node.get_service_names_and_types()).get(service, [])
            time.sleep(0.02)
        if not types:
            raise HorusError(f'the driver has no service {service}')
        if 'std_srvs/srv/Trigger' not in types:
            raise HorusError(f'{service} is a {types[0]}, and a button needs std_srvs/srv/Trigger')

    # -- Setups and nodes ----------------------------------------------------------------------

    def setups(self):
        """Give the setups that can be started: {name: what it is}. It needs the launcher."""
        launcher = 'ros2 launch horus_bringup horus.launch.py'
        self._wait(lambda: self._setup, f'no launcher runs: {launcher}')
        return dict(zip(self._setup.setups, self._setup.descriptions, strict=True))

    @property
    def setup(self):
        """The setup that runs, empty when none does."""
        runs = (SetupState.STATUS_STARTING, SetupState.STATUS_RUNNING)
        return self._setup.setup if self._setup and self._setup.status in runs else ''

    def start_setup(self, name, subject=None, create=False, timeout=60.0):
        """Start a setup for a subject, and wait until its supervisor speaks.

        The drivers get what is made for the subject, such as the settings of its insoles. Without
        `subject` it is the one that was selected last, '' is nobody. `create` makes a new one.
        """
        who = '' if subject is None else subject or StartSetup.Request.NO_SUBJECT
        request = StartSetup.Request(setup=name, subject=who, create=create)
        self._ask(StartSetup, '/horus/launcher/start', request)
        states = (SetupState.STATUS_RUNNING, SetupState.STATUS_FAILED)
        self._wait(
            lambda: self._setup and self._setup.setup == name and self._setup.status in states,
            f'{name} does not start',
            timeout,
        )
        if self._setup.status == SetupState.STATUS_FAILED:
            raise HorusError(self._setup.message)

    def stop_setup(self):
        """Stop the setup that runs, and wait until all its programs have ended."""
        self._ask(Trigger, '/horus/launcher/stop', Trigger.Request(), 30.0)
        ended = (SetupState.STATUS_NONE, SetupState.STATUS_FAILED)
        self._wait(lambda: self._setup and self._setup.status in ended, 'it does not end', 60.0)

    def nodes(self):
        """Give the nodes of the setup in their order, with the state of each."""
        end = time.monotonic() + self.timeout
        while not self._nodes and time.monotonic() < end:
            time.sleep(0.05)
        return dict(self._nodes)

    def start_node(self, node):
        """Bring one node of the setup up, for example a sensor that was not there before.

        Its data come a moment later: `ready` waits for a sensor that the setup needs.
        """
        self._manage(ManageLifecycleNodes.Request.STARTUP, node)

    def stop_node(self, node):
        """Bring one node of the setup down: a sensor disconnects."""
        self._manage(ManageLifecycleNodes.Request.RESET, node)

    def _manage(self, command, node):
        request = ManageLifecycleNodes.Request(command=command, node=node)
        self._work(ManageLifecycleNodes, f'{MANAGER}/manage_nodes', request)


class Goal:
    """Something that runs for a while: a behavior or a calibration."""

    def __init__(self, horus, kind, name, goal, what):
        """Send it, and wait until it is accepted."""
        self.what = what
        self.progress = 0.0  # 0 to 1
        self.finishes = ''  # the service that asks it to end in its own way
        self._horus = horus
        client = horus._clients.get(name)
        if client is None:
            client = horus._clients[name] = ActionClient(horus.node, kind, name)
        if not client.wait_for_server(horus.timeout):
            raise HorusError(f'{name} is not there')

        def feedback(msg):
            self.progress = float(msg.feedback.progress)

        sent = client.send_goal_async(goal, feedback)
        self._handle = horus._answer(sent, horus.timeout, f'{name} does not answer')
        if not self._handle.accepted:
            raise HorusError(f'{what}: refused, there is no such thing or it cannot run now')
        self._result = self._handle.get_result_async()
        self._status = f'{name}/_action/status'
        self._from = self._servers()  # the node that runs it

    def _servers(self):
        """Give the nodes that offer it now, each as what no other one has: also not itself later.

        A node that died and was started again has the same name, and knows nothing of this.
        """
        told = self._horus.node.get_publishers_info_by_topic(self._status)
        return {bytes(one.endpoint_gid) for one in told}

    def _there(self):
        """Whether the node that runs it is still there."""
        now = self._servers()
        self._from = self._from or now  # its topic can be heard later than its answer
        return not self._from or bool(self._from & now)

    @property
    def running(self):
        """Whether it still runs."""
        with self._horus._use():
            return not self._result.done()

    def wait(self, timeout=None):
        """Wait for its end, and give its result. When it does not succeed, that is an error.

        Ctrl-C ends it.
        """
        longest = threading.TIMEOUT_MAX if timeout is None else timeout
        try:
            what = f'{self.what} still runs'
            ended = self._horus._answer(self._result, longest, what, self._there)
        except KeyboardInterrupt:
            Horus._quietly(self.cancel)
            raise
        if ended.status == GoalStatus.STATUS_SUCCEEDED:
            return ended.result
        why = ended.result.message or 'cancelled'
        with self._horus._news:  # a stop ends it, and can be heard a moment later than its end
            self._horus._news.wait_for(
                lambda: self._horus._supervisor and self._horus._supervisor.mode not in MOVING, 0.5
            )
            state = self._horus._supervisor
        if state is not None and state.mode == SupervisorState.MODE_EMERGENCY_STOP:
            why = f'{why} ({state.reason})'
        raise HorusError(f'{self.what}: {why}')

    def finish(self):
        """Ask it to end in its own way: a walk ends its step. `wait` waits for the end."""
        self._horus._ask(Trigger, self.finishes, Trigger.Request())

    def cancel(self):
        """End it now, where the device is, and wait until it has ended."""
        self._handle.cancel_goal_async()
        what = f'{self.what} does not end'
        self._horus._answer(self._result, self._horus.timeout, what, self._there)


class Device:
    """One device: an exoskeleton, a stimulator. Made by `Horus.device` and `Horus.program`."""

    def __init__(self, horus, name):
        """Follow the device."""
        self.name = name
        self._horus = horus
        self._server = f'/devices/{name}/generator_server'
        self._positions = {}
        self._inputs = BehaviorInputs()
        self._state = None
        sub, space = horus.node.create_subscription, f'/devices/{name}'
        sub(JointState, f'{space}/joint_states', self._on_joints, qos_profile_sensor_data)
        sub(BehaviorInputs, f'{self._server}/inputs', self._on_inputs, LATCHED)
        sub(DeviceState, f'{self._server}/state', self._on_state, 10)

    def _on_joints(self, msg):
        with self._horus._news:
            self._positions = dict(zip(msg.name, msg.position, strict=False))
            self._horus._news.notify_all()

    def _on_inputs(self, msg):
        with self._horus._news:
            self._inputs = msg
            self._horus._news.notify_all()

    def _on_state(self, msg):
        with self._horus._news:
            self._state = msg
            self._horus._news.notify_all()

    @property
    def positions(self):
        """Where its joints are, by name [rad]."""
        self._horus._wait(lambda: self._positions, f'{self.name} says nothing of its joints')
        return dict(self._positions)

    @property
    def state(self):
        """What it does: ready, moving, stopped, starting, failed or off, and why."""
        self._horus._wait(lambda: self._state, f'the generator server of {self.name} is silent')
        word, reason = DOES[self._state.state], self._state.reason
        return reason if reason.startswith(word) else f'{word}: {reason}'

    @property
    def inputs(self):
        """What the behavior that runs takes while it runs: {input: where it goes}."""
        return dict(zip(self._inputs.inputs, self._inputs.targets, strict=True))

    def start(self, behavior, speed=0.0, inputs=None):
        """Start a behavior, and go on. It replaces the one that runs.

        `speed` is a share of its own speed: 0.5 is half. `inputs` are values that it starts with,
        by name. Gives the Goal, to wait for or to cancel. Only inside `Horus.program`.
        """
        inputs = inputs or {}
        goal = ExecuteBehavior.Goal(
            behavior=behavior,
            speed=float(speed),
            inputs=list(inputs),
            values=[float(value) for value in inputs.values()],
        )
        name = f'{self._server}/execute_behavior'
        sent = Goal(self._horus, ExecuteBehavior, name, goal, f'{self.name} {behavior}')
        sent.finishes = f'{self._server}/finish'
        return sent

    def finish(self):
        """Ask the behavior that runs to end in its own way: a walk ends its step."""
        self._horus._ask(Trigger, f'{self._server}/finish', Trigger.Request())

    def run(self, behavior, duration=None, speed=0.0, inputs=None):
        """Run a behavior to its end.

        One that repeats, such as a walk, is asked to finish after `duration` [s], and then ends
        its step.
        """
        goal = self.start(behavior, speed, inputs)
        if duration is None:
            goal.wait()
            return
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if not goal.running:
                goal.wait()  # it ended before: an error when it failed
                return
            time.sleep(0.005)
        try:
            goal.finish()
        except HorusError:  # it has just ended by itself
            goal.wait(self._horus.timeout)
        else:
            goal.wait()

    def set(self, values, duration=0.0):
        """Set inputs of the behavior that runs, e.g. {'right_knee_sagittal/position': 0.5}.

        With `duration` [s] it goes there slowly.
        """
        request = SetInputs.Request(
            inputs=list(values),
            values=[float(value) for value in values.values()],
            duration=float(duration),
        )
        self._horus._ask(SetInputs, f'{self._server}/set_inputs', request)

    def on(self):
        """Switch its hardware on, and wait until it works."""
        self._switch(
            SupervisorCommand.Request.COMMAND_SWITCH_ON,
            lambda: self.name not in self._horus.state.switched_off,
        )

    def off(self):
        """Switch its hardware off: the link closes. No fault; the other devices go on."""
        self._switch(
            SupervisorCommand.Request.COMMAND_SWITCH_OFF,
            lambda: self.state == 'off: switched off',
        )

    def actuators_on(self):
        """Switch its actuators on, and wait until they are. Nothing moves yet."""
        self._switch(
            SupervisorCommand.Request.COMMAND_ACTUATORS_ON,
            lambda: self.name not in self._horus.state.actuators_off,
        )

    def actuators_off(self):
        """Switch its actuators off, and wait until they are. The device still measures."""
        self._switch(
            SupervisorCommand.Request.COMMAND_ACTUATORS_OFF,
            lambda: self.name in self._horus.state.actuators_off,
        )

    def _switch(self, command, done):
        before = self._horus.state.reason  # it may still tell of the last time
        end = time.monotonic() + 2.0
        while True:
            try:
                self._horus._command(command, device=self.name)
                break
            except HorusError as error:  # the supervisor has not seen the end of the last one yet
                if 'try again' not in str(error) or time.monotonic() > end:
                    raise
            time.sleep(0.05)

        def failed():
            reason = self._horus.state.reason  # it names every device that failed
            what = f'{self.name} could not be switched'
            mine = (what, f'the actuators of {what}')
            return reason != before and any(one.startswith(mine) for one in reason.split('; '))

        self._horus._wait(lambda: done() or failed(), lambda: self._horus.state.reason, 15.0)
        if failed():
            raise HorusError(self._horus.state.reason)
