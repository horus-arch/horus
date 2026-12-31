"""HORUS from the console, and from programs of their own that end, die or are interrupted."""

import contextlib
import csv
import os
from pathlib import Path
import pty
import signal
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from std_srvs.srv import Trigger

from horus_commander import HorusError, Recording

sys.path.insert(0, str(Path(__file__).parent))
import commander  # noqa: E402
from commander import ARM, EMG, GYRO, IMUS, TALKER, WithHorus  # noqa: E402
from system import KNEE, process  # noqa: E402


def generate_test_description():
    return commander.describe()


class TestConsole(WithHorus):
    def test_an_older_calibration_is_used_again(self):
        node, name, unit = one = ('/devices/arm/calibration', 'pulse_width', ARM)

        def console(*more):
            words = ['horus', 'calibrate', node, name, *more]
            done = subprocess.run(words, capture_output=True, text=True, timeout=60, check=False)
            return done.stdout + done.stderr

        self.horus.select('')
        with self.assertRaisesRegex(HorusError, 'no subject is selected'):
            self.horus.saved_calibrations(*one)
        self.horus.select('S13', create=True)
        self.assertEqual(console('--unit', unit, '--saved'), 'nothing is saved\n')
        self.horus.calibrate(*one, values=[0.0001, 0.0002])
        self.horus.calibrate(*one, values=[0.0001, 0.0003])
        new, old = self.horus.saved_calibrations(*one)
        self.assertEqual((new.used, old.used), (True, False))
        self.horus.load_calibration(*one, old.file)
        used = [each for each in self.horus.calibrations()[node] if each.calibration == name]
        self.assertEqual([list(each.values) for each in used], [[0.0001, 0.0002]])
        with self.assertRaisesRegex(HorusError, 'not a file of this unit'):
            self.horus.load_calibration(*one, 'nothing.yaml')

        said = console('--unit', unit, '--saved')
        self.assertRegex(said, r'^  1 .* maximum: 0\.0003\n\* 2 .* maximum: 0\.0002\n$')
        said = console('--unit', unit, '--load', '1')
        self.assertRegex(said, r'^\* 1 .* maximum: 0\.0003\n  2 .* maximum: 0\.0002\n$')
        self.assertIn('no saved result 3: there are 2', console('--unit', unit, '--load', '3'))
        self.assertIn('of which --unit?', console('--saved'))
        self.horus.select('')

    @contextlib.contextmanager
    def interrupted(self, call, begun):
        """Press Ctrl-C while a program waits for a call of Horus, which goes on after that."""
        script = f"""
from horus_commander import Horus
with Horus('prompt') as horus:
    try:
        horus.{call}
    except KeyboardInterrupt:
        print('interrupted', flush=True)
    input()
"""
        runs = subprocess.Popen(
            [sys.executable, '-c', script],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        with runs:
            self.horus._wait(begun, 'it does not begin', 10.0)
            time.sleep(0.5)
            runs.send_signal(signal.SIGINT)
            self.assertEqual(runs.stdout.readline(), 'interrupted\n')
            yield
            runs.communicate('\n', timeout=10)
        self.assertEqual(runs.returncode, 0)

    def test_ctrl_c_in_a_run_stops_the_protocol(self):
        with self.interrupted("run('Walk')", lambda: self.horus.mode == 'RUN'):
            self.horus._wait(lambda: self.horus.mode == 'STANDBY', 'it walks on', 2.0)
            self.assertEqual(self.horus.state.reason, 'the operator: stop')
        with self.assertRaisesRegex(HorusError, 'it still runs'):
            self.horus.run('Walk', timeout=2.0)
        self.horus._wait(lambda: self.horus.mode == 'STANDBY', 'it walks on', 2.0)

    def test_a_walk_is_asked_to_finish(self):
        with self.assertRaisesRegex(HorusError, 'nothing runs'):
            self.horus.finish()
        with self.horus.program('exo', 'arm') as (legs, arm):
            walk = legs.start('walk')
            time.sleep(1.0)
            self.horus.finish()  # the arm has no behavior, which is no error
            walk.wait(10.0)
            with self.assertRaisesRegex(HorusError, 'no behavior runs'):
                arm.finish()
        self.horus.start('Walk')
        self.horus._wait(lambda: self.horus.device('exo').positions[KNEE] > 0.5, 'no walk')
        done = subprocess.run(['horus', 'finish'], capture_output=True, text=True, check=False)
        self.assertEqual((done.returncode, done.stderr), (0, ''))
        self.assertTrue(self.horus.wait(15.0).succeeded)  # it went on to its last step

    def test_the_actuators_are_switched(self):
        legs = self.horus.device('exo')
        done = subprocess.run(
            ['horus', 'actuators', 'exo', 'off'], capture_output=True, text=True, check=False
        )
        self.assertEqual((done.returncode, done.stderr), (0, ''))
        self.says(legs, 'the actuators are off')
        self.assertIn('exo', self.horus.state.actuators_off)
        with self.assertRaisesRegex(HorusError, 'exo: the actuators are off'):
            self.horus.run('Home')
        legs.actuators_on()
        self.assertEqual(list(self.horus.state.actuators_off), [])
        self.assertTrue(self.horus.run('Home', timeout=30.0).succeeded)
        legs.actuators_off()
        legs.actuators_on()

    def test_ctrl_c_cancels_a_calibration_and_enter_ends_it(self):
        node, name = '/devices/exo/calibration', 'knee_range'
        self.horus.select('S14', create=True)
        for keys, says in (
            (None, 'cancelled: nothing is saved'),
            (b'\n', 'it did not move'),
            (b'', 'it did not move'),  # somebody else says that it is done
        ):
            ours, theirs = pty.openpty()
            runs = subprocess.Popen(
                ['horus', 'calibrate', node, name],
                stdin=theirs,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            self.assertIn('It collects', runs.stdout.read(20))
            time.sleep(0.5)
            if keys is None:
                runs.send_signal(signal.SIGINT)
            elif keys:
                os.write(ours, keys)
            else:
                self.horus._ask(Trigger, f'{node}/finish', Trigger.Request())
            said, _ = runs.communicate(timeout=10)
            os.close(ours)
            os.close(theirs)
            self.assertIn(says, said)
            self.assertEqual(runs.returncode, 1)
            self.assertEqual(self.horus.saved_calibrations(node, name, KNEE), [])
        goals = []  # what the node says of its goals
        self.horus.node.create_subscription(
            GoalStatusArray,
            f'{node}/calibrate/_action/status',
            lambda msg: goals.append(msg.status_list[-1].status),
            10,
        )
        call = f"calibrate('{node}', 'torque_zero', '{KNEE}')"
        with self.interrupted(call, lambda: GoalStatus.STATUS_EXECUTING in goals[-1:]):
            self.horus._wait(lambda: goals[-1] == GoalStatus.STATUS_CANCELED, 'it goes on', 5.0)
        self.assertEqual(self.horus.saved_calibrations(node, 'torque_zero', KNEE), [])
        self.horus.select('')

    def test_who_waits_for_a_node_that_dies_is_told(self):
        goal = self.horus.calibrate('/human/emg', 'mvc', duration=60.0, wait=False)
        time.sleep(0.5)
        os.kill(process('emg'), signal.SIGKILL)  # it is started again, and knows nothing of it
        with self.assertRaisesRegex(HorusError, 'its node is gone'):
            goal.wait(30.0)
        self.horus._wait(lambda: not self.horus.state.waiting, 'it does not come back', 30.0)

    def test_a_program_that_dies_stops_the_devices(self):
        script = 'import os, time\nfrom horus_commander import Horus\n'
        script += "with Horus('dead') as h, h.program('exo') as legs:\n"
        script += "    legs.start('walk')\n    time.sleep(1.0)\n    os._exit(1)\n"
        subprocess.run([sys.executable, '-c', script], timeout=30, check=False)
        self.horus._wait(
            lambda: self.horus._supervisor.mode == 5, 'the devices go on without it', 5.0
        )
        self.assertEqual(self.horus.state.reason, 'the operator was lost')

    def test_a_program_that_only_ends_is_closed_in_order(self):
        script = 'import time\nfrom horus_commander import Horus\n'
        script += "horus = Horus('short')\nhorus.start('Walk')\ntime.sleep(1.0)\n"
        done = subprocess.run(
            [sys.executable, '-c', script], capture_output=True, text=True, timeout=30, check=False
        )
        self.assertEqual((done.returncode, done.stderr), (0, ''))
        self.horus._wait(lambda: self.horus.mode == 'STANDBY', 'it did not stop in order', 5.0)
        self.assertEqual(self.horus.state.reason, 'the operator: stop')

    def test_a_terminal_with_the_range_of_ros_hears_horus_at_once(self):
        # ROS sets SUBNET in every terminal; three times, because it was a matter of luck
        terminal = {**os.environ, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}
        for _ in range(3):
            done = subprocess.run(
                ['horus', 'node'],
                env=terminal,
                capture_output=True,
                text=True,
                timeout=30,
                check=False,
            )
            self.assertIn(EMG, done.stdout, done.stderr)

    def test_enter_marks_a_moment_of_what_runs(self):
        ours, theirs = pty.openpty()  # a terminal, in which a person would sit
        runs = subprocess.Popen(
            ['horus', 'move', 'exo', 'walk', '--duration', '3'],
            stdin=theirs,
            stdout=subprocess.PIPE,
            text=True,
        )
        try:
            while 'Enter marks' not in runs.stdout.readline():
                self.assertIsNone(runs.poll(), 'it ended')
            os.write(ours, b'\n')
            self.assertIn('mark 1 at ', runs.stdout.readline())
            os.write(ours, b'heel pain\n')
            self.assertRegex(runs.stdout.readline(), 'mark 2 at .*: heel pain')
            runs.wait(30)
        finally:
            runs.kill()
            runs.stdout.close()
            os.close(ours)
            os.close(theirs)
        self.assertEqual(runs.returncode, 0)
        self.assertEqual([mark['text'] for mark in self.trial()['marks']], ['', 'heel pain'])
        self.horus.mark('both feet', number=1)
        self.assertEqual([one.text for one in self.horus.marks], ['both feet', 'heel pain'])

    def test_a_trial_is_exported(self):
        outcome = self.horus.run('Walk')
        self.assertTrue(outcome.succeeded, outcome.reason)
        joints, envelope = '/devices/exo/joint_states', '/human/emg/envelope'
        wanted = f'^({joints}|{envelope})$'
        done = subprocess.run(
            ['horus', 'export', outcome.folder, '--topics', wanted],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual((done.returncode, done.stderr), (0, ''))
        folder = Path(outcome.folder) / 'export'
        self.assertIn(str(folder), done.stdout)
        with (folder / 'contents.csv').open() as file:
            listed = {one['topic']: one for one in csv.DictReader(file)}
        self.assertEqual(sorted(listed), sorted([joints, envelope]))
        self.assertGreater(float(listed[joints]['rate']), 400.0)
        self.assertEqual(listed[joints]['delay'], '')
        self.assertAlmostEqual(float(listed[envelope]['delay']), 0.05)  # its node says it

        # the same in Python, on the clock of the trial
        trial = Recording(outcome.folder)
        table = trial.table(joints)
        self.assertGreater(max(table[f'{KNEE}/position']), 0.5)
        self.assertGreater(table['time'][0], -0.1)
        self.assertLess(table['time'][-1], trial.events()[-1][0] + 1.0)

    def test_the_console(self):
        def console(*words):
            done = subprocess.run(
                ['horus', *words], capture_output=True, text=True, timeout=60, check=False
            )
            return done.returncode, done.stdout + done.stderr

        self.assertEqual(console('run', 'Home')[0], 0)
        code, said = console('status')
        self.assertEqual(code, 0)
        self.assertIn('STANDBY: Home is done', said)
        self.assertIn('Walk', console('protocols')[1])
        words = ('subject', 'S16', '--create', '--limit', f'{KNEE}=:40')
        self.assertEqual(console(*words)[0], 0)
        self.assertRegex(console('subject', '--limits')[1], f'{KNEE} +-1.0 normal +40.0 subject')
        self.assertIn('is not <joint>=<min>:<max>', console('subject', '--limit', KNEE)[1])
        self.assertEqual(console('subject', 'none')[0], 0)
        said = console('calibrate')[1]  # of every node, not only of the first one that answers
        for one in ('/devices/exo/calibration', '/human/emg', '/human/imus'):
            self.assertIn(one, said)
        said = console('sensor')[1]
        hint = 'Every sensor still for 3 s, on the body or on a table.\n'
        self.assertIn(f'{TALKER}  (HORUS only starts it)\n  Not there\n', said)
        self.assertIn(f'  {GYRO}  {hint}', said)
        code, said = console('sensor', 'imus', GYRO)
        self.assertEqual(code, 1)
        self.assertIn(f'{GYRO} of {IMUS} asks first: add --yes', said)
        self.assertEqual(
            console('sensor', 'imus', GYRO, '--yes'),
            (0, f'{hint}7 sensors, largest offset 0.035 rad/s\n'),
        )
        self.assertEqual(console('move', 'exo', 'walk', '--duration', '1')[0], 0)
        code, said = console('run', 'Fly')
        self.assertEqual(code, 1)
        self.assertIn("horus: there is no protocol 'Fly'", said)
        self.assertEqual(console('estop')[0], 0)
        self.assertEqual(self.horus.mode, 'EMERGENCY_STOP')
        self.assertEqual(console('reset')[0], 0)
