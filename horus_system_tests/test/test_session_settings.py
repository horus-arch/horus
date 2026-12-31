"""What a setup can say about recording: which protocols leave no trial, and which topics count."""

from pathlib import Path
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).parent))

import system  # noqa: E402
from system import Command  # noqa: E402

DATA = Path(tempfile.mkdtemp()) / 'data'
JOINTS = '/devices/exo/joint_states'
MODE = '/horus/supervisor/state'


def generate_test_description():
    return system.describe(
        data_root=DATA,
        more={
            'no_trial': ['Home', 'Sit', 'Manual'],
            'supervisor': {'needs_recording': True},  # as it is without a setting
            'session': {'topics': [JOINTS, '/horus/'], 'not_recorded': ['/horus/session']},
        },
    )


class TestSessionSettings(system.SessionSystem):
    """Every test starts with a Home, which leaves no trial."""

    def trials(self):
        return sorted(DATA.glob('subjects/*/trials/*'))

    def test_a_protocol_that_is_not_recorded_leaves_no_trial(self):
        before = self.trials()
        self.assertFalse(
            [folder for folder in before if 'Home' in (folder / 'trial.yaml').read_text()]
        )
        self.assertEqual(self.ask(Command.COMMAND_START, 'Sit'), '')
        self.wait(lambda: self.state.reason == 'Sit is done', 'it does not sit', 20.0)
        self.assertEqual(self.session.trial, '')
        self.assertEqual(self.trials(), before)

        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        trial = self.closed(folder)
        self.assertEqual((trial['protocol'], trial['outcome']), ('KeepWalking', 'stopped'))
        self.assertEqual(self.trials(), [*before, folder])

    def test_a_program_is_recorded_whatever_its_name_is(self):
        program = {'protocol': 'Sit', 'requester': 'test', 'devices': ['exo']}
        self.assertEqual(self.ask(Command.COMMAND_PROGRAM, **program), '')
        self.wait(lambda: self.session.trial, 'no trial started', 2.0)
        folder = Path(self.session.folder)
        self.assertEqual(self.ask(Command.COMMAND_DONE, requester='test'), '')
        trial = self.closed(folder)
        self.assertEqual((trial['protocol'], trial['outcome']), ('Sit', 'completed'))

    def test_a_trial_waits_for_the_recorder_and_nothing_else_does(self):
        self.wait_recorder()
        self.kill_recorder()  # a new one needs more than a second
        self.wait(lambda: not self.session.ready, 'the recorder is ready without a program', 5.0)
        self.assertEqual(
            self.ask(Command.COMMAND_START, 'KeepWalking'), 'the recorder is not ready'
        )
        self.assertEqual(self.ask(Command.COMMAND_START, 'Home'), '')  # it leaves no trial
        self.wait(lambda: self.state.reason == 'Home is done', 'it does not go home')
        self.wait_recorder()
        folder = self.start('KeepWalking')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.closed(folder)

    def test_only_the_listed_topics_are_recorded(self):
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        trial = self.closed(folder)
        self.assertEqual(trial['recording']['topics'], [JOINTS, '/horus/'])
        count, _, length = self.recording(folder)
        self.assertIn(JOINTS, count)
        self.assertIn(MODE, count)
        others = [topic for topic in count if topic != JOINTS and '/horus/' not in topic]
        self.assertEqual(others, [])  # nothing that is not listed
        self.assertEqual([topic for topic in count if '/horus/session' in topic], [])  # left out
        self.assertGreater(count[JOINTS], 400 * length)
        self.assert_every_joint(folder)
        self.assertGreater(count[MODE], 15 * length)

    def test_the_subject_stays_while_a_device_may_move(self):
        self.assertEqual(self.ask(Command.COMMAND_START, 'Manual'), '')  # it leaves no trial here
        self.wait_mode('RUN')
        time.sleep(0.2)  # the session hears the mode on another topic than the test does
        self.assertEqual(self.session.trial, '')
        self.assertIn('may move', self.select(''))
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        time.sleep(0.2)
        self.assertEqual(self.select(''), '')
