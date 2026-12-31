"""The session with the whole system: every protocol leaves a folder that tells what happened."""

from datetime import datetime
import os
from pathlib import Path
import signal
import sys
import tempfile
import time

from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import TimeReference
from std_msgs.msg import String
import yaml

from horus_msgs.msg import EmergencyStop, SessionState

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import NO_ANGLES, Command  # noqa: E402

DATA = Path(tempfile.mkdtemp()) / 'data'
JOINTS = '/devices/exo/joint_states'


GIVES, NOBODY = '/sensors/imus/send_trigger', '/sensors/nobody/send_trigger'


def generate_test_description():
    return system.describe(data_root=DATA, more={'supervisor': {'triggers': [GIVES, NOBODY]}})


class TestSession(system.SessionSystem):
    def test_a_protocol_leaves_a_trial(self):
        self.new_subject('S01')
        before = time.time()
        folder = self.start('Home')
        self.assertEqual(folder.parent, DATA / 'subjects' / 'S01' / 'trials')
        self.assertEqual(self.mark(), '')  # the moment, and its text later
        time.sleep(0.5)
        self.assertEqual(self.mark('stumbles'), '')
        self.assertEqual(self.mark('the subject is fine', number=1), '')
        self.assertIn('no mark 3', self.mark('what?', number=3))
        self.assertIn('trial is recorded', self.select('S02', create=True))
        trial = self.closed(folder)

        self.assertEqual(
            (trial['subject'], trial['protocol'], trial['devices'], trial['outcome']),
            ('S01', 'Home', ['exo'], 'completed'),
        )
        texts = [mark['text'] for mark in trial['marks']]
        self.assertEqual(texts, ['the subject is fine', 'stumbles'])
        first, second = (mark['seconds'] for mark in trial['marks'])
        self.assertAlmostEqual(second - first, 0.5, delta=0.1)
        events = self.events(trial)
        self.assertEqual(events[0], 'RUN: the operator: start Home')
        self.assertEqual(events[-1], 'STANDBY: Home is done')
        self.assertFalse([event for event in events if 'record' in event], events)
        self.assertIn('<robot', (folder / 'exo.urdf').read_text())

        count, start, length = self.recording(folder)
        self.assertLess(start - before, 0.5)  # from the first moment of the trial
        began = datetime.fromisoformat(trial['start']).timestamp()
        self.assertLess(start - began, 0.05)  # nothing that a trial keeps comes before it
        self.assertGreater(length, 2.0)
        self.assertGreater(count[JOINTS], 400 * length)  # the robot reports at 500 Hz
        self.assert_every_joint(folder)
        self.assertGreater(count['/devices/exo/safety_controller/reference'], 50)
        # what it gave to the hardware, also between two behaviors
        self.assertGreater(count['/devices/exo/safety_controller/commands'], 80 * length)
        self.assertGreater(count['/horus/supervisor/state'], 15 * length)
        self.assertGreater(count['/diagnostics'], 0)
        self.assertFalse([topic for topic in count if 'statistics' in topic or 'rosout' in topic])
        self.wait(lambda: self.session.outcome == 'completed', 'nobody says how it ended')
        self.assertEqual(self.session.problem, NO_ANGLES)

        # the recording has the marks too, each from its moment on
        said = self.recorded(folder, '/horus/session/state', SessionState)
        at = [next(when for when, msg in said if len(msg.marks) == n) for n in (1, 2)]
        for when, mark in zip(at, said[-1][1].marks, strict=True):
            self.assertLess(abs(when - began - mark.seconds), 0.1)
        self.assertEqual([mark.text for mark in said[-1][1].marks], texts)
        # and the text of one can be corrected after the trial, for as long as it is the last one
        self.assertEqual(self.mark('stumbles, no pain', number=2), '')
        self.assertIn('no trial', self.mark('too late'))
        file = yaml.safe_load((folder / 'trial.yaml').read_text())
        self.assertEqual(file['marks'][1]['text'], 'stumbles, no pain')

    def test_a_trigger_is_in_the_recording_and_one_that_fails_in_the_trial(self):
        folder = self.start('HomeBetweenTriggers')
        trial = self.closed(folder)
        self.assertEqual(trial['outcome'], 'completed')  # the protocol went on
        missing = f'trigger: none from {NOBODY}: there is no such service'
        self.assertEqual(self.events(trial).count(missing), 1)
        self.assertIn(missing, self.state.warnings)
        # it heard that the trial is recorded, and did not only wait long enough
        said = [*self.events(trial), *self.state.warnings]
        self.assertFalse([text for text in said if 'no trial is recorded' in text], said)
        _, start, length = self.recording(folder)
        times = [
            msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            for _, msg in self.recorded(folder, '/sensors/imus/trigger', TimeReference)
        ]
        self.assertEqual(len(times), 2)  # also the first one: it waited for the recorder
        self.assertGreater(times[0], start)
        self.assertLess(times[0] - start, 1.0)
        self.assertGreater(times[1] - times[0], 1.0)  # the way home is between them
        self.assertLess(times[1], start + length + 0.1)

        self.wait_recorder()
        folder = self.start('Home')  # a protocol without the step sends none
        self.assertNotIn(missing, self.events(self.closed(folder)))
        self.assertEqual(self.recording(folder)[0].get('/sensors/imus/trigger', 0), 0)

    def test_a_trial_keeps_what_was_sent_once_and_the_setup_that_ran(self):
        folder = self.start('Home')
        trial = self.closed(folder)
        once, start, _ = self.recording(folder, 'once.mcap')
        self.assertEqual(once['/sensors/emg/emg_info'], 1)
        self.assertEqual(once['/devices/exo/robot_description'], 1)
        self.assertGreater(once['/tf_static'], 1)  # each one of the several that send it
        self.assertNotIn(JOINTS, once)
        self.assertLess(abs(start - self.recording(folder)[1]), 0.5)  # both play together

        kept = folder / 'setup'
        self.assertTrue((kept / f'{trial["setup"]}.yaml').is_file(), trial['setup'])
        settings = yaml.safe_load((kept / 'used' / 'settings.yaml').read_text())
        self.assertEqual(settings['/**']['ros__parameters']['devices'], ['exo'])
        self.assertTrue((kept / 'used' / 'trees').is_dir())
        driver = yaml.safe_load((kept / 'used' / 'sensors' / 'person.yaml').read_text())
        self.assertIn(system.THIGH, driver['/sensors/emg']['ros__parameters']['muscles'])
        self.assertIn('horus_control', yaml.safe_load((kept / 'used/versions.yaml').read_text()))

    def test_a_setting_that_is_changed_while_it_runs_is_in_the_trial(self):
        client = self.node.create_client(SetParameters, '/sensors/emg/set_parameters')

        def contract(level):
            parameter = Parameter('contraction', value=level).to_parameter_msg()
            self.assertTrue(client.wait_for_service(20.0))
            answer = client.call_async(SetParameters.Request(parameters=[parameter]))
            self.wait(answer.done, 'no answer of the sensor')
            self.assertTrue(answer.result().results[0].successful)

        contract(0.25)
        time.sleep(0.5)
        folder = self.start('Home')
        contract(0.5)
        trial = self.closed(folder)
        self.assertEqual(trial['changed_settings']['/sensors/emg'], {'contraction': 0.25})
        self.assertIn('setting contraction of /sensors/emg: 0.5', self.events(trial))

    def test_a_recorder_that_ends_during_a_trial_is_said_until_the_next_one(self):
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.kill_recorder()
        self.wait(lambda: 'record' in self.session.problem, 'nobody says it during the trial')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.closed(folder)
        self.wait(lambda: self.session.outcome == 'stopped', 'nobody says how it ended')
        self.assertIn('record', self.session.problem)  # also after the trial
        self.wait_recorder()
        trial = self.closed(self.start('Home'))
        self.wait(lambda: self.session.outcome == 'completed', 'the next one does not end')
        self.assertEqual(self.session.problem, NO_ANGLES)
        self.assertFalse([event for event in self.events(trial) if 'record' in event])

    def test_a_trial_keeps_the_body_of_the_subject(self):
        body = []  # the descriptions of the body, as they are published
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(
            String, '/human/robot_description', lambda msg: body.append(msg.data), latched
        )
        self.new_subject('S05')
        file = DATA / 'subjects' / 'S05' / 'subject.yaml'
        self.wait(file.is_file, 'the subject got no file to fill')
        file.write_text('anthropometrics: {height: 1.60, mass: 55.0}\n')
        thigh = f'<mass value="{0.1416 * 55.0:.5f}"/>'  # its share of the mass of this subject
        self.wait(lambda: body and thigh in body[-1], 'the body of the subject is not shown')

        folder = self.start('Home')
        self.closed(folder)
        self.assertEqual((folder / 'human.urdf').read_text(), body[-1])
        self.assertEqual((folder / 'subject.yaml').read_text(), file.read_text())
        self.assertTrue((folder / 'exo.urdf').is_file())
        self.assertEqual(self.select(''), '')

    def test_two_trials_one_after_the_other(self):
        """The second starts at once, and is recorded from its first moment too."""
        first = self.start('Home')
        self.closed(first)
        before = time.time()
        second = self.start('Home')
        self.assertNotEqual(first, second)
        trial = self.closed(second)
        self.assertEqual(trial['outcome'], 'completed')
        self.assertFalse([event for event in self.events(trial) if 'record' in event])
        for folder in (first, second):
            count, start, length = self.recording(folder)
            self.assertGreater(count[JOINTS], 400 * length)
            self.assert_every_joint(folder)
            self.assertLess(length, 3.5)  # each file holds its own trial only
        self.assertLess(start - before, 0.5)

    def test_outcomes(self):
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.assertEqual(self.closed(folder)['outcome'], 'stopped')

        self.wait_recorder()
        folder = self.start('SitAndFail')
        trial = self.closed(folder)
        self.assertEqual(trial['outcome'], 'failed')
        self.assertTrue([event for event in self.events(trial) if event.startswith('RECOVERY')])

        self.wait_recorder()
        folder = self.start('SitAndFail')
        self.wait_mode('RECOVERY')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')  # the recovery takes 3 s
        self.assertEqual(self.closed(folder)['outcome'], 'failed')  # the protocol failed

        self.wait_recorder()
        folder = self.start('SitFailAndHold')  # it has no recovery
        self.assertEqual(self.closed(folder)['outcome'], 'failed')

    def test_emergency_stop_is_recorded_until_the_reset(self):
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.button.publish(EmergencyStop(source='test', pressed=True))
        self.wait_mode('EMERGENCY_STOP', 4.0)
        time.sleep(2.0)
        self.assertEqual(self.session.trial, folder.name)  # what follows the stop is recorded too
        self.reset()
        trial = self.closed(folder)
        self.assertEqual(trial['outcome'], 'emergency_stop')
        events = self.events(trial)
        self.assertIn('EMERGENCY_STOP: the emergency stop was pressed (test)', events)
        self.assertIn('INIT: the operator: reset', events)
        self.assertEqual(events[-1], 'STANDBY: ready')
        _, _, length = self.recording(folder)
        self.assertGreater(length, 2.5)

    def test_subjects(self):
        self.assertIn('no subject', self.select('nobody'))
        self.assertIn('letters', self.select('../etc', create=True))
        self.assertFalse((DATA / 'etc').exists())
        self.assertEqual(self.select(''), '')
        folder = self.start('Home')
        self.assertEqual(folder.parent, DATA / 'subjects' / 'no_subject' / 'trials')
        self.assertEqual(self.closed(folder)['subject'], '')

    def test_a_protocol_by_hand_is_a_trial(self):
        folder = self.start('Manual')
        self.by_hand({f'{system.KNEE}/position': 0.8})
        self.wait(lambda: abs(self.knee - 0.8) < system.CLOSE, 'the knee does not follow')
        self.assertIn('trial', self.select(''))  # the subject stays
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')  # the operator ends it
        trial = self.closed(folder)
        self.assertEqual((trial['protocol'], trial['outcome']), ('Manual', 'stopped'))
        count, _, length = self.recording(folder)
        self.assertGreater(count['/devices/exo/joint_states'], 400 * length)
        self.assert_every_joint(folder)

    def test_z_session_dies(self):
        """Last (by name): the trial that it left open is closed, with what was recorded."""
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        time.sleep(1.0)
        os.kill(system.process('session'), signal.SIGKILL)

        def interrupted():
            trial = yaml.safe_load((folder / 'trial.yaml').read_text())
            return trial['outcome'] == 'interrupted'

        self.wait(interrupted, 'the trial stays open', 20.0)
        self.wait((folder / 'recording.mcap').exists, 'the recording was lost', 5.0)
        count, _, length = self.recording(folder)
        self.assertGreater(length, 1.0)
        self.assertGreater(count[JOINTS], 400)
        self.assertEqual(self.mode, 'RUN')  # nothing waits for the session
