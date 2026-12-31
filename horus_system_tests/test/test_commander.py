"""HORUS from Python, without the page: the class Horus is all that is used."""

import math
import os
from pathlib import Path
import signal
import sys
import threading
import time

import yaml

from horus_commander import Horus, HorusError

sys.path.insert(0, str(Path(__file__).parent))
import commander  # noqa: E402
from commander import (  # noqa: E402
    ACTIVATION,
    DATA,
    ELBOW,
    EMG,
    GYRO,
    IMUS,
    OWN,
    TALKER,
    WithHorus,
)
from system import CLOSE, HOME, KNEE, process  # noqa: E402


def generate_test_description():
    return commander.describe()


class TestCommander(WithHorus):
    def test_the_first_command_needs_no_operator_before_it(self):
        mode, outcome = self.first
        self.assertEqual(mode, 'INIT')
        self.assertTrue(outcome.succeeded, outcome.reason)

    def test_a_driver_has_the_settings_of_its_own_file(self):
        msg = self.horus.read('/sensors/emg/emg')
        self.assertEqual(len(msg.channels), 4)  # person.yaml names four, its program two

    def test_a_protocol_and_its_trial(self):
        self.horus.select('S01', create=True)
        self.assertEqual(self.horus.subject, 'S01')
        self.assertIn('Home', self.horus.protocols)
        outcome = self.horus.run('Home', timeout=30.0)
        self.assertTrue(outcome.succeeded)
        self.assertEqual(outcome.reason, 'Home is done')
        self.assertAlmostEqual(self.horus.device('exo').positions[KNEE], HOME, delta=CLOSE)
        self.assertEqual(self.trial()['subject'], 'S01')
        self.assertEqual((outcome.folder, outcome.problem), (self.horus.trial, ''))
        with self.assertRaisesRegex(HorusError, "no protocol 'Fly'"):
            self.horus.run('Fly')

    def test_a_program_moves_two_devices(self):
        with self.horus.program('exo', 'arm', name='both') as (legs, arm):
            self.assertEqual(sorted(self.horus.state.may_move), ['arm', 'exo'])
            curl = arm.start('curl')
            legs.run('walk', duration=2.0)  # and the rest of its step, 3 s in all
            self.assertGreater(curl.progress, 0.0)
            self.assertTrue(curl.running)
            self.arrives(arm, 1.35)  # it goes on, up and down
            curl.cancel()
            legs.run('home', speed=2.0)
        self.assertEqual(self.horus.mode, 'STANDBY')
        trial = self.trial()
        self.assertEqual((trial['protocol'], trial['outcome']), ('both', 'completed'))

    def test_a_behavior_starts_with_values(self):
        with self.horus.program('arm') as arm:
            manual = arm.start('manual', inputs={f'{ELBOW}/position': 0.6})
            self.arrives(arm, 0.6)
            self.assertEqual(arm.inputs[f'{ELBOW}/position'], 0.6)
            arm.set({f'{ELBOW}/position': 0.3}, duration=0.5)
            self.arrives(arm, 0.3)
            manual.cancel()
            with self.assertRaisesRegex(HorusError, 'level is not an input of manual'):
                arm.run('manual', inputs={'level': 1.0})

    def test_only_a_device_that_the_program_names_moves(self):
        with self.horus.program('exo'):
            walk = self.horus.device('arm').start('curl')
            with self.assertRaisesRegex(HorusError, 'does not let it reach the device'):
                walk.wait(5.0)
        for wrong, why in (((), 'which devices'), (('nothing',), "no device 'nothing'")):
            with self.assertRaisesRegex(HorusError, why), self.horus.program(*wrong):
                self.fail('it started')

    def test_a_device_says_what_it_does(self):
        arm = self.horus.device('arm')
        self.says(arm, 'ready')
        with self.horus.program('arm') as arm:
            arm.start('curl')
            self.says(arm, 'moving: curl')
        self.says(arm, 'ready')
        arm.off()
        self.assertEqual(arm.state, 'off: switched off')
        self.assertEqual(list(self.horus.state.switched_off), ['arm'])
        with self.assertRaisesRegex(HorusError, 'arm is switched off'):
            self.horus.run('Home')
        arm.on()
        self.assertEqual(arm.state, 'ready')

    def test_actuators_switched_off_during_an_emergency_stop_stay_off_after_the_reset(self):
        legs = self.horus.device('exo')
        self.horus.emergency_stop()
        legs.actuators_off()
        self.assertEqual(self.horus.mode, 'EMERGENCY_STOP')
        with self.assertRaisesRegex(HorusError, 'not possible in EMERGENCY_STOP'):
            legs.actuators_on()
        self.horus.reset()
        self.assertEqual(list(self.horus.state.actuators_off), ['exo'])
        with self.assertRaisesRegex(HorusError, 'exo: the actuators are off'):
            self.horus.run('Home')
        legs.actuators_on()
        outcome = self.horus.run('Home', timeout=30.0)
        self.assertTrue(outcome.succeeded, outcome.reason)

    def test_an_error_in_a_program_stops_it(self):
        with (
            self.assertRaises(ZeroDivisionError),
            self.horus.program('exo', name='wrong') as legs,
        ):
            legs.start('walk')
            time.sleep(1.0)
            print(1 / 0)
        self.assertEqual(self.horus.mode, 'STANDBY')
        trial = self.trial()
        self.assertEqual(trial['outcome'], 'stopped')
        self.assertIn('ZeroDivisionError', trial['marks'][0]['text'])
        with self.assertRaises(HorusError):
            self.horus.device('exo').run('walk', duration=2.0)  # no program runs

    def test_a_measurement_goes_to_the_subject_that_was_just_selected(self):
        self.horus.select('S11', create=True)
        self.horus.measure(height=1.60, mass=50.0)
        self.horus.select('S12', create=True)
        self.horus.measure(height=1.80)  # at once: the model of the body follows a moment later
        self.horus.measure(mass=80.0)
        bodies = {}
        for name in ('S11', 'S12'):
            text = (DATA / 'subjects' / name / 'subject.yaml').read_text()
            bodies[name] = yaml.safe_load(text)['anthropometrics']
        self.assertEqual([bodies['S11'][one] for one in ('height', 'mass')], [1.6, 50.0])
        self.assertEqual([bodies['S12'][one] for one in ('height', 'mass')], [1.8, 80.0])
        self.horus.select('')
        with self.assertRaisesRegex(HorusError, 'no subject is selected'):
            self.horus.measure(height=1.0)

    def test_a_joint_goes_only_as_far_as_the_one_of_the_subject(self):
        self.horus.select('S14', create=True)
        elbow = self.horus.limits[ELBOW]
        self.assertAlmostEqual(math.degrees(elbow.max), 144.6, places=3)  # a normal person
        self.assertFalse(elbow.max_given)
        self.horus.limit(ELBOW, most=0.5)
        outcome = self.horus.run('Home')  # at once: the file of the subject has just changed
        self.assertEqual(outcome.problem, '')
        self.assertTrue((Path(outcome.folder) / 'human.urdf').is_file())
        self.trial()
        self.horus._wait(lambda: not self.horus._session.trial, 'the trial is not closed')
        with self.assertRaisesRegex(HorusError, 'min that is not below its max'):
            self.horus.limit(ELBOW, 0.5, 0.4)
        self.horus.select('S15', create=True)
        self.assertFalse(self.horus.limits[ELBOW].max_given)  # it is of S14 only
        self.horus.select('S14')
        self.assertAlmostEqual(self.horus.limits[ELBOW].max, 0.5, places=4)
        with self.horus.program('arm') as arm:  # at once
            arm.start('manual', inputs={f'{ELBOW}/position': 1.0})
            self.arrives(arm, 0.5)
            time.sleep(1.0)
            self.assertAlmostEqual(arm.positions[ELBOW], 0.5, delta=CLOSE)

    def test_the_stop_of_somebody_else_ends_a_program(self):
        with Horus('friend') as friend:
            threading.Timer(1.5, friend.emergency_stop).start()
            with (
                self.assertRaisesRegex(HorusError, r'the emergency stop was pressed \(friend\)'),
                self.horus.program('exo') as legs,
            ):
                legs.run('walk')
        self.assertEqual(self.horus.mode, 'EMERGENCY_STOP')
        self.says(self.horus.device('exo'), 'stopped: emergency stop')
        self.horus.reset()

    def test_a_program_that_hangs_stops_the_devices_when_it_asked_for_it(self):
        with self.horus.program('exo', name='alive', within=0.5) as legs:
            legs.run('walk', duration=3.0)  # to wait here is no hang
            legs.run('home', speed=2.0)
        self.assertEqual(self.horus.mode, 'STANDBY')
        with (
            self.assertRaisesRegex(HorusError, 'the operator was lost'),
            self.horus.program('exo', name='hangs', within=0.5) as legs,
        ):
            legs.start('walk')
            time.sleep(5.0)
        self.assertEqual(self.horus.mode, 'EMERGENCY_STOP')
        with self.assertRaisesRegex(HorusError, 'more than 0'), self.horus.program(within=0.0):
            self.fail('it started')

    def test_data_that_stopped_is_an_error(self):
        envelope = self.horus.read('/human/emg/envelope', max_age=0.5)
        self.assertGreater(len(envelope.channels), 0)
        self.horus.stop_node('/sensors/emg')
        try:
            with self.assertRaisesRegex(HorusError, 'no data on /human/emg/envelope'):
                for _ in range(50):
                    self.horus.read('/human/emg/envelope', max_age=0.2)
                    time.sleep(0.02)
        finally:
            self.horus.start_node('/sensors/emg')

    def test_a_sensor_that_the_operator_stops_is_no_fault_while_nothing_moves(self):
        self.horus.run('Home', timeout=30.0)
        stopped = f'{EMG} is stopped: start it'
        self.horus.stop_node(EMG)
        self.horus._wait(lambda: stopped in self.horus.state.waiting, 'it is not said', 2.0)
        time.sleep(3.0)  # its node about the person has no data, and says so
        self.assertEqual(self.horus.mode, 'STANDBY')
        self.assertEqual(list(self.horus.state.faults), [])
        self.assertIn(f'{ACTIVATION}: no data from {EMG}/emg', self.horus.state.waiting)
        with self.assertRaisesRegex(HorusError, stopped):
            self.horus.run('Home')
        self.horus.start_node(EMG)
        self.horus.ready(10.0)
        self.assertTrue(self.horus.run('Home', timeout=30.0).succeeded)

        # while a device moves it is one, at once
        with self.assertRaisesRegex(HorusError, stopped), self.horus.program('exo') as legs:
            legs.start('walk')
            self.horus.stop_node(EMG)
            legs.run('walk')
        self.assertEqual(self.horus.mode, 'EMERGENCY_STOP')
        with self.assertRaisesRegex(HorusError, stopped):
            self.horus.reset()
        self.horus.start_node(EMG)
        self.horus._wait(lambda: not self.horus.state.waiting, 'it does not come back')
        self.horus.reset()

    def test_a_node_about_the_person_that_is_not_one_of_horus(self):
        self.assertEqual(self.horus.nodes()[OWN], 'active')
        self.assertNotIn('/human/joint_angles', self.horus.nodes())
        topics = [name for name, _ in self.horus.node.get_topic_names_and_types()]
        self.assertIn(f'{OWN}/joint_states', topics)

    def test_a_driver_that_is_no_lifecycle_node_only_runs(self):
        sensors = self.horus.sensors()
        self.assertEqual(
            {node: one.lifecycle for node, one in sensors.items()},
            {EMG: True, IMUS: True, '/sensors/insoles': True, TALKER: False},
        )
        self.assertNotIn(TALKER, self.horus.nodes())  # else it would be reported as gone
        self.assertIn(IMUS, self.horus.nodes())
        self.assertGreater(self.counted(), 0)

    def test_a_driver_that_is_no_lifecycle_node_comes_back_when_it_dies(self):
        end = time.monotonic() + 30.0
        while self.counted() < 3:
            time.sleep(0.1)
        before = process('talker')
        os.kill(before, signal.SIGKILL)
        while self.counted() >= 3:  # what it said last, until it counts from 1 again
            self.assertLess(time.monotonic(), end, 'it does not send again')
            time.sleep(0.1)
        self.assertNotIn(process('talker'), (None, before))

    def counted(self):
        """Give the number in the last message of the talker, which counts them from its start."""
        return int(self.horus.read(f'{TALKER}/chatter').data.split()[-1])

    def test_a_button_calls_the_service_of_a_driver(self):
        self.assertAlmostEqual(self.gyro(), 0.02, delta=1e-6)
        before = time.monotonic()
        self.assertEqual(self.horus.press('imus', GYRO), '7 sensors, largest offset 0.035 rad/s')
        self.assertGreater(time.monotonic() - before, 2.9)  # the driver measures for 3 s
        time.sleep(0.1)
        self.assertAlmostEqual(self.gyro(), 0.0, delta=1e-6)
        self.horus.stop_node(IMUS)
        try:
            with self.assertRaisesRegex(HorusError, 'send nothing: start them first'):
                self.horus.press(IMUS, GYRO)  # the words of the driver
        finally:
            self.horus.start_node(IMUS)

    def gyro(self):
        """Give what the gyroscope on the pelvis, which nothing turns, reads [rad/s]."""
        return self.horus.read(f'{IMUS}/inertial', max_age=0.5).sensors[0].angular_velocity.x

    def test_a_button_that_cannot_be_pressed_says_why(self):
        for sensor, button, why in (
            ('emgs', 'Zero', 'the setup has no sensor /sensors/emgs'),
            ('talker', 'Zero', "has no button 'Zero': it has Not there, No trigger"),
            ('insoles', 'Zero', 'it has no button'),
            ('talker', 'Not there', 'the driver has no service /sensors/talker/calibrate'),
            ('talker', 'No trigger', 'is a rcl_interfaces/srv/GetParameters, and a button needs'),
        ):
            with self.assertRaisesRegex(HorusError, why):
                self.horus.press(sensor, button)
        with self.horus.program('exo'), self.assertRaisesRegex(HorusError, 'a protocol runs'):
            self.horus.press('imus', GYRO)
