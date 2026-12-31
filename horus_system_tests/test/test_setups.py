"""The launcher: a setup is started, stopped when nothing may move, and another one started."""

import contextlib
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from human_msgs.msg import EmgArray
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
import yaml

from horus_msgs.msg import SetupState
from horus_msgs.srv import ListSubjects, StartSetup

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import Command  # noqa: E402

FOLDER = Path(tempfile.mkdtemp())  # the setup files of this test


def generate_test_description():
    # Two setups: the demo, and the same device that can fail.
    for name, base in (('test_a', 'demo'), ('test_b', 'faults')):
        data = Path(tempfile.mkdtemp()) / 'data'  # also in the arguments of its recorder
        file = shutil.move(system.write(base, data, name), FOLDER)
        # its file, its data, and the folder of its settings, which every node of it reads
        TestSetups.traces[name] = (file, str(data), f'/horus_{name}_')
    launcher = Node(
        package='horus_launcher',
        executable='launcher',
        name='launcher',
        namespace='/horus',
        parameters=[{'folders': [str(FOLDER)], 'stop_timeout': 20.0}],
        output='screen',
        respawn=True,  # as horus.launch.py does
        respawn_delay=1.0,
    )
    return LaunchDescription([launcher, launch_testing.actions.ReadyToTest()])


def settings_of(setup):
    """Give the folders with the settings of a setup that runs, or that was killed."""
    return sorted(Path(tempfile.gettempdir()).glob(f'horus_{setup}_*'))


def running(traces):
    """Whether a program runs that has one of these texts among its arguments."""
    for entry in Path('/proc').iterdir():
        with contextlib.suppress(OSError):
            arguments = (entry / 'cmdline').read_bytes().decode() if entry.name.isdigit() else ''
            if any(trace in arguments for trace in traces):
                return True
    return False


class TestSetups(system.SessionSystem):
    traces = {}  # by test setup: what only its programs have among their arguments

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.setup = SetupState(status=255)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.node.create_subscription(
            SetupState, '/horus/launcher/state', lambda msg: setattr(cls, 'setup', msg), latched
        )
        cls.emg = EmgArray()
        cls.node.create_subscription(
            EmgArray, '/sensors/emg/emg', lambda msg: setattr(cls, 'emg', msg), 10
        )
        cls.starter = cls.node.create_client(StartSetup, '/horus/launcher/start')
        cls.lister = cls.node.create_client(ListSubjects, '/horus/launcher/list_subjects')
        cls.stopper = cls.node.create_client(Trigger, '/horus/launcher/stop')

    @classmethod
    def tearDownClass(cls):
        super().tearDownClass()
        shutil.rmtree(FOLDER, ignore_errors=True)

    def setUp(self):
        """Wait for the launcher only: there is no system until a setup is started."""
        type(self).page = True
        self.wait(lambda: self.setup.status != 255, 'the launcher says nothing', 30.0)

    def start(self, name, subject='', create=False):
        """Ask for a setup. Return why it was refused, or nothing."""
        request = StartSetup.Request(setup=name, subject=subject, create=create)
        return self.call(self.starter, request)

    def known(self, name):
        """Ask for the subjects of a setup, which does not need to run."""
        self.assertTrue(self.lister.wait_for_service(10.0))
        answer = self.lister.call_async(ListSubjects.Request(setup=name))
        self.wait(answer.done, 'the launcher does not say the subjects')
        return answer.result()

    def stop(self):
        """Ask to stop the setup. Return why it was refused, or nothing."""
        return self.call(self.stopper, Trigger.Request())

    def wait_status(self, status, timeout):
        self.wait(
            lambda: self.setup.status == status,
            f'the setup is not in state {status}: {self.setup.status} {self.setup.message}',
            timeout,
        )

    def test_a_setup_is_started_and_stopped_and_another_one_is_started(self):
        self.assertEqual(self.setup.status, SetupState.STATUS_NONE)
        before = settings_of('test_a')  # what a run that was killed left
        # its own two, and the ones that the installed packages bring
        for name in ('test_a', 'test_b', 'demo', 'demo_sensors', 'demo_sim'):
            self.assertIn(name, self.setup.setups)
        self.assertNotIn('two_devices', self.setup.setups)  # that one is only for the tests
        titles = dict(zip(self.setup.setups, self.setup.titles, strict=True))
        self.assertEqual(titles['test_a'], 'Test setup test_a')
        self.assertIn('no setup runs', self.stop())
        self.assertIn('no setup', self.start('nothing_of_this_name'))
        self.assertFalse(running(self.traces['test_a']))

        self.assertIn("no subject 'S01'", self.start('test_a', 'S01'))
        self.assertIn('no setup', self.known('nothing_of_this_name').message)
        self.assertEqual(self.start('test_a', 'S01', create=True), '')
        self.wait_status(SetupState.STATUS_RUNNING, 60.0)
        self.assertEqual(self.setup.setup, 'test_a')
        self.assertIn('stop it first', self.start('test_b'))

        # A second HORUS on this computer would move the same devices: it does not start.
        self.wait_mode('STANDBY', 40.0)
        second = ['ros2', 'launch', 'horus_bringup', 'setup.launch.py']
        second += [f'setup:={self.traces["test_b"][0]}', 'web:=false']
        done = subprocess.run(second, capture_output=True, text=True, timeout=60, check=False)
        self.assertIn('a HORUS runs already: stop it first', done.stdout + done.stderr)
        self.assertNotEqual(done.returncode, 0)
        self.assertFalse(running(self.traces['test_b']))

        # The launcher dies: the setup goes on, and the next launcher finds it.
        type(self).setup = SetupState(status=255)
        first = system.process('launcher')
        os.kill(first, signal.SIGKILL)
        self.wait(lambda: system.process('launcher') not in (None, first), 'no new one', 15.0)
        self.wait_status(SetupState.STATUS_RUNNING, 30.0)
        self.assertEqual(self.setup.setup, 'test_a')
        self.assertEqual(self.mode, 'STANDBY')
        # The dead one is listed for a while: what only it hears has no answer.
        asked = []

        def answered():
            asked.append(self.starter.call_async(StartSetup.Request(setup='test_b')))
            time.sleep(0.5)
            return any(one.done() for one in asked)

        self.wait(answered, 'the new one does not answer', 40.0)
        said = next(one.result().message for one in asked if one.done())
        self.assertIn('stop it first', said)

        # While a device may move, and while a trial is recorded, the setup is not stopped.
        self.wait_mode('STANDBY', 40.0)
        self.wait(lambda: self.session.subject == 'S01', 'it does not start for S01')
        self.wait_recorder()
        self.assertEqual(self.ask(Command.COMMAND_START, 'KeepWalking'), '')
        self.wait_mode('RUN')
        self.assertIn('may move', self.stop())
        self.assertEqual(self.setup.status, SetupState.STATUS_RUNNING)
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        if self.session.trial:
            self.assertIn('trial', self.stop())
        self.wait(lambda: not self.session.trial, 'the trial does not end', 30.0)

        self.assertEqual(self.stop(), '')
        self.wait_status(SetupState.STATUS_NONE, 45.0)
        self.assertEqual(self.setup.setup, '')
        # nothing of it is left, also not the recorder, which the session started
        self.wait(lambda: not running(self.traces['test_a']), 'a program is left', 15.0)
        self.assertEqual(settings_of('test_a'), before)
        stamp = self.state.header.stamp
        time.sleep(1.0)
        self.assertEqual(self.state.header.stamp, stamp)  # no supervisor speaks any more

        # S02 has a driver file of their own: the setup starts with it, and does not fit S01.
        file, data, _ = self.traces['test_b']
        muscle = {'/**/emg': {'ros__parameters': {'muscles': ['left_soleus']}}}
        driver = Path(data) / 'emg_of_S02.yaml'
        for subject in ('S01', 'S02'):
            (Path(data) / 'subjects' / subject).mkdir(parents=True)
        driver.write_text(yaml.safe_dump(muscle))
        uses = {'uses': {'person': str(driver)}}
        (Path(data) / 'subjects' / 'S02' / 'subject.yaml').write_text(yaml.safe_dump(uses))
        known = self.known('test_b')
        self.assertEqual((known.subjects, known.selected), (['S01', 'S02'], ''))

        self.assertEqual(self.start('test_b', 'S02'), '')
        self.wait_status(SetupState.STATUS_RUNNING, 60.0)
        self.assertEqual(self.setup.setup, 'test_b')
        self.assertTrue(running(self.traces['test_b']))
        self.assertFalse(running(self.traces['test_a']))
        self.wait_mode('STANDBY', 40.0)
        self.wait(lambda: self.session.subject == 'S02', 'it does not start for S02')
        self.wait(
            lambda: [one.name for one in self.emg.channels] == ['left_soleus'],
            'the driver does not have the file of S02',
        )
        refused = self.select('S01')
        self.assertIn('other settings of person than S01 uses', refused)
        self.assertIn('start it for S01', refused)
        self.assertEqual(self.session.subject, 'S02')
        self.assertEqual(self.select(''), '')  # nobody at all is always possible
        self.assertEqual(self.select('S02'), '')
        self.assertEqual(self.known('test_b').selected, 'S02')
        self.assertEqual(self.stop(), '')
        self.wait_status(SetupState.STATUS_NONE, 45.0)
        self.wait(lambda: not running(self.traces['test_b']), 'a program is left', 15.0)
