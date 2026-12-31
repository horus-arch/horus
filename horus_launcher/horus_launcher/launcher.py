"""The node that starts and stops a setup: all the programs of one system.

It runs for as long as the computer is used for HORUS, next to the page of the operator. A setup is
started with `ros2 launch`, as a person would in a terminal, and is stopped as Ctrl-C does.

It looks at the mode a few times per second at most, and starts programs: it is written in Python.
"""

import contextlib
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from horus_launcher import setups, subjects
from horus_launcher.launcher_parameters import launcher
from horus_msgs.msg import SessionState, SetupState, SupervisorState
from horus_msgs.srv import ListSubjects, StartSetup

CHECK = 0.2  # between two looks at the programs of the setup [s]
SAY_AGAIN = 1.0  # between two states when nothing changes [s]
HEARD = 1.0  # a supervisor that spoke within this time is there [s]
# What is sent when a setup must end, and when, as a part of `stop_timeout` after the request. The
# first one goes to the launch of the setup alone, which then ends its programs in its own way, as
# after Ctrl-C in a terminal. The others go to every program that is still there.
HARDER = ((0.0, signal.SIGINT), (1.0, signal.SIGTERM), (1.5, signal.SIGKILL))
# When the launcher itself must end, ros2 launch kills it after 10 s: the setup gets less.
HURRY = 6.0
# In the environment of every program of a setup that a launcher started: the name of the setup. A
# launcher that starts again finds it there when the one before died.
MARK = 'HORUS_LAUNCHER_SETUP'


def alive(group):
    """Whether a program of a process group still runs."""
    try:
        os.killpg(group, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def left():
    """Give the setup that a launcher before this one left: its process group and its name."""
    domain = os.environ.get('ROS_DOMAIN_ID', '')  # another domain is another system
    for entry in Path('/proc').glob('[0-9]*'):
        with contextlib.suppress(OSError, ValueError):
            words = (entry / 'environ').read_bytes().decode(errors='replace').split('\0')
            given = dict(word.split('=', 1) for word in words if '=' in word)
            if given.get(MARK) and given.get('ROS_DOMAIN_ID', '') == domain:
                return os.getpgid(int(entry.name)), given[MARK]
    return None, ''


class LauncherNode(Node):
    """Lists the setups, starts one, stops it, and says which one runs."""

    def __init__(self):
        """Find the setups, and offer to start one."""
        super().__init__('launcher')
        params = launcher.ParamListener(self).get_params()
        self.patience = params.stop_timeout
        more = [folder for folder in params.folders if folder]  # none is [''] in a file
        self.setups, problems = setups.find([*setups.folders(), *more])
        for problem in problems:
            self.get_logger().error(problem)

        self.process = None  # the launch of the setup, while it runs
        self.group = None  # the process group of all its programs
        self.state = SetupState()
        self.state.setups = sorted(self.setups)
        self.state.titles = [self.setups[name].title for name in self.state.setups]
        self.state.descriptions = [self.setups[name].description for name in self.state.setups]
        self.stopping_since = None  # when the setup was told to end
        self.failed = ''  # why the setup ended by itself, until that is said
        self.sent = 0  # how many of HARDER were sent
        self.said = 0.0  # when the state was published last
        self.moving = False  # the supervisor that speaks lets a device move
        self.heard = 0.0  # when a supervisor spoke last
        self.trial = ''  # the trial that is recorded

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_pub = self.create_publisher(SetupState, '~/state', latched)
        supervisor = '/horus/supervisor/state'
        self.create_subscription(SupervisorState, supervisor, self.on_supervisor, 10)
        self.create_subscription(SessionState, '/horus/session/state', self.on_session, latched)
        self.create_service(StartSetup, '~/start', self.start)
        self.create_service(ListSubjects, '~/list_subjects', self.list_subjects)
        self.create_service(Trigger, '~/stop', self.stop)
        self.create_timer(CHECK, self.check)
        self.group, name = left()
        if self.group is not None:
            self.change(SetupState.STATUS_STARTING, name, 'a launcher that died had started it')
        self.say()
        self.get_logger().info(f'setups: {", ".join(self.state.setups) or "none"}')

    # -- What the system says --------------------------------------------------------------------

    def on_supervisor(self, msg):
        """Follow whether the supervisor lets a device move."""
        self.moving = bool(msg.may_move)
        self.heard = time.monotonic()

    def on_session(self, msg):
        """Follow whether a trial is recorded."""
        self.trial = msg.trial

    def supervised(self):
        """Whether a supervisor speaks now."""
        return time.monotonic() - self.heard < HEARD

    # -- The requests ----------------------------------------------------------------------------

    def start(self, request, response):
        """Answer the service that starts a setup."""
        if self.process is not None or self.group is not None:
            response.message = f'the setup {self.state.setup} runs: stop it first'
        elif request.setup not in self.setups:
            response.message = f"there is no setup '{request.setup}'"
        elif self.supervised():
            response.message = 'a HORUS runs that this launcher did not start'
        else:
            try:
                # Again: somebody may have changed the file since the launcher started.
                setup = setups.read(self.setups[request.setup].path)
                subject = request.subject
                if subject or not setup.launch:
                    if not setup.launch:
                        setup.plan()  # says what is missing, before anything is made or started
                    worn, subject, _ = subjects.choose(setup, subject, request.create)
                    worn.plan()
                    subject = subject or StartSetup.Request.NO_SUBJECT
                # Its own process group, so that every program of the setup can be reached later.
                self.process = subprocess.Popen(
                    setup.command(subject),
                    start_new_session=True,
                    env={**os.environ, MARK: setup.name},
                )
            except (OSError, ValueError) as problem:
                response.message = f'it cannot be started: {problem}'
            else:
                self.group = self.process.pid
                self.stopping_since = None
                self.change(SetupState.STATUS_STARTING, setup.name, 'its programs are started')
        response.success = not response.message
        return response

    def list_subjects(self, request, response):
        """Answer the service that lists the subjects of a setup, also before it is started."""
        try:
            if request.setup not in self.setups:
                raise ValueError(f"there is no setup '{request.setup}'")
            setup = setups.read(self.setups[request.setup].path)
            response.subjects, response.selected = subjects.known(setup)
        except (OSError, ValueError) as problem:
            response.message = str(problem)
        return response

    def stop(self, _request, response):
        """Answer the service that stops the setup."""
        if self.group is None:
            response.message = 'no setup runs'
        elif self.stopping_since is not None:
            response.message = 'it is stopping already'
        elif self.supervised() and self.moving:
            response.message = 'a device may move: stop the protocol first'
        elif self.supervised() and self.trial:
            response.message = 'a trial is recorded: wait until it is closed'
        else:
            self.end()
        response.success = not response.message
        return response

    def end(self):
        """Tell the programs of the setup to end."""
        self.stopping_since = time.monotonic()
        self.sent = 0
        self.change(SetupState.STATUS_STOPPING, self.state.setup, 'its programs are told to end')

    # -- The programs ----------------------------------------------------------------------------

    def check(self):
        """Look at the programs of the setup, and say the state again from time to time."""
        if self.group is not None:
            if self.stopping_since is not None:
                self.press()
            elif self.ended():
                # It ended by itself: what is left of it is told to end too.
                code = f', with code {self.process.returncode}' if self.process is not None else ''
                self.failed = f'it ended by itself{code}'
                self.end()
            elif self.state.status == SetupState.STATUS_STARTING and self.supervised():
                self.change(SetupState.STATUS_RUNNING, self.state.setup, '')
        if time.monotonic() - self.said >= SAY_AGAIN:
            self.say()

    def ended(self):
        """Whether the launch of the setup is gone."""
        if self.process is not None:
            return self.process.poll() is not None
        return not Path(f'/proc/{self.group}').exists()  # its launch leads the group

    def gone(self):
        """Whether no program of the setup is left."""
        self.ended()  # a launch that ended still counts as a program until it is asked
        return not alive(self.group)

    def press(self):
        """Send the next signal when the programs take too long, and notice when all are gone."""
        if self.gone():
            failed, self.failed = self.failed, ''
            self.process = self.group = self.stopping_since = None
            self.moving, self.trial = False, ''
            if failed:
                self.change(SetupState.STATUS_FAILED, self.state.setup, failed)
            else:
                self.change(SetupState.STATUS_NONE, '', '')
            return
        before = self.sent
        if self.push() > max(before, 1):
            self.get_logger().warning(f'the setup {self.state.setup} does not end by itself')

    def push(self):
        """Send every signal whose time has come. Return how many were sent so far."""
        passed = time.monotonic() - self.stopping_since
        while self.sent < len(HARDER) and passed >= HARDER[self.sent][0] * self.patience:
            with contextlib.suppress(ProcessLookupError):
                if self.sent == 0 and not self.ended():
                    os.kill(self.group, HARDER[0][1])
                else:
                    os.killpg(self.group, HARDER[self.sent][1])
            self.sent += 1
        return self.sent

    def change(self, status, setup, message):
        """Set the state, and say it."""
        self.state.status, self.state.setup, self.state.message = status, setup, message
        self.get_logger().info(f'{setup}: {message or "it runs"}' if setup else 'no setup runs')
        self.say()

    def say(self):
        """Publish the state."""
        self.said = time.monotonic()
        self.state.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(self.state)

    def close(self):
        """End the setup when the launcher itself ends, and wait until it is gone."""
        if self.group is None:
            return
        if self.stopping_since is None:
            self.stopping_since = time.monotonic()
            self.sent = 0
        self.patience = min(self.patience, HURRY)
        while not self.gone():
            self.push()
            time.sleep(CHECK)


def main():
    """Run the node until it is told to end, and end the setup with it."""
    rclpy.init()
    node = None
    try:
        node = LauncherNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            # A second interrupt must not end the launcher before the setup is gone.
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            node.close()
        rclpy.try_shutdown()
