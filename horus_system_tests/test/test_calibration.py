"""Calibration with the whole system: done in standby, and the trials name the file."""

import copy
import math
import os
from pathlib import Path
import re
import signal
import sys
import tempfile
import time

from action_msgs.msg import GoalStatus
from human_msgs.msg import FootContact, InertialSensorArray, MuscleActivationArray
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState
from horus_msgs.srv import ListCalibrations

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import HAMSTRING, HOME, KNEE, THIGH, Command  # noqa: E402

DATA = Path(tempfile.mkdtemp()) / 'data'
EMG = '/human/emg'
DEVICE = '/devices/exo/calibration'
ACTIVATION = f'{EMG}/muscle_activation'
RAW = '/sensors/emg/emg'


def generate_test_description():
    return system.describe(data_root=DATA)


class TestCalibration(system.SessionSystem):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.activation = {}  # by muscle, of the last message
        cls.calibrations = CalibrationState()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.node.create_subscription(MuscleActivationArray, ACTIVATION, cls.on_activation, 10)
        cls.node.create_subscription(
            CalibrationState, '/horus/calibrations', cls.on_calibrations, latched
        )
        cls.body = {}  # the measured joint angles of the person [rad]
        cls.shown = JointState()  # every joint of the body model, as it is shown
        cls.segments = []  # of each message of the calibrated inertial sensors, its segments
        cls.node.create_subscription(
            InertialSensorArray,
            '/human/imus/inertial',
            lambda m: cls.segments.append(sorted(s.segment.name for s in m.sensors)),
            10,
        )
        cls.node.create_subscription(JointState, '/human/joint_states', cls.on_body, 10)
        cls.node.create_subscription(
            JointState, '/human/joint_states_shown', lambda m: setattr(cls, 'shown', m), 10
        )
        cls.calibrate = ActionClient(cls.node, Calibrate, f'{EMG}/calibrate')
        cls.person = cls.node.create_client(SetParameters, '/sensors/emg/set_parameters')

    @classmethod
    def on_activation(cls, msg):
        cls.activation = {f'right_{one.muscle.name}': one.activation for one in msg.activations}

    @classmethod
    def on_body(cls, msg):
        # a message has the joints of one source of inertial sensors
        cls.body.update(zip(msg.name, msg.position, strict=True))

    @classmethod
    def on_calibrations(cls, msg):
        if msg.node == EMG:
            cls.calibrations = msg

    def setUp(self):
        super().setUp()
        self.subject('')

    def subject(self, subject):
        """Select a subject, and wait until the node that calibrates follows."""
        self.assertEqual(self.select(subject, create=True), '')
        self.wait(
            lambda: self.calibrations.subject == subject and len(self.calibrations.calibrations),
            f'the EMG node does not follow subject {subject!r}',
            30.0,
        )

    def new_subject(self):
        """Select a subject that nobody has used yet."""
        type(self).count += 1
        self.subject(f'S{self.count:02d}')
        return f'S{self.count:02d}'

    def contract(self, level):
        """Be the person: contract the muscles to this part of the maximum."""
        self.assertTrue(self.person.wait_for_service(10.0))
        parameter = Parameter('contraction', value=float(level)).to_parameter_msg()
        done = self.person.call_async(SetParameters.Request(parameters=[parameter]))
        self.wait(done.done, 'no answer of the sensor')
        self.assertTrue(done.result().results[0].successful)
        time.sleep(0.4)  # the envelope looks back 0.1 s

    def calibrated(self):
        """Press the MVC button of the thigh, and return the file of the result."""
        files = self.press(self.calibrate, 'mvc', THIGH)
        return files[0] if files else ''

    def press(self, client, calibration, unit=''):
        """Press a calibration button, wait for the end, and return the files that it saved."""
        self.assertTrue(client.wait_for_server(10.0))
        sent = client.send_goal_async(Calibrate.Goal(calibration=calibration, unit=unit))
        self.wait(sent.done, 'no answer')
        self.assertTrue(sent.result().accepted)
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        result = done.result().result
        self.assertEqual(done.result().status, GoalStatus.STATUS_SUCCEEDED, result.message)
        return list(result.files)

    def used(self, unit=THIGH):
        """What the EMG node says that a muscle uses: whether it is calibrated, and its file."""
        return next(
            (one.calibrated, one.file)
            for one in self.calibrations.calibrations
            if one.unit == unit
        )

    def named(self, trial):
        """What a trial says that each node used: {node: {calibration: {unit: file}}}.

        It is what was in use at its start, and then what its events say. A calibration that ends
        just before a trial can reach the session after the trial started: it is then an event.
        """
        used = copy.deepcopy(trial['calibrations'])
        for event in self.events(trial):
            found = re.fullmatch(r'calibration (\S+) of (\S+) in (\S+): (.+)', event)
            if found:
                calibration, unit, node, file = found.groups()
                value = None if file == 'none' else file
                used.setdefault(node, {}).setdefault(calibration, {})[unit] = value
        return used

    def walk_trial(self):
        """Run a short trial, and return its folder and its file."""
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        return folder, self.closed(folder)

    def test_a_sensor_is_calibrated_in_standby_and_the_trial_names_the_file(self):
        subject = self.new_subject()
        self.contract(1.0)
        file = self.calibrated()
        self.assertEqual(self.mode, 'STANDBY')
        self.assertEqual(self.modes, [])  # the mode never changed
        self.assertEqual(self.session.trial, '')  # and it was not a trial
        self.assertTrue(file.startswith(f'subjects/{subject}/calibrations/human/emg/mvc/{THIGH}/'))
        self.assertTrue((DATA / file).is_file())
        self.contract(0.5)
        self.wait(
            lambda: abs(self.activation.get(THIGH, 0.0) - 0.5) < 0.03,
            'the activation is not half of the maximum',
        )

        folder, trial = self.walk_trial()
        self.assertEqual(trial['subject'], subject)
        self.assertEqual(self.named(trial)[EMG], {'mvc': {THIGH: file, HAMSTRING: None}})
        count, _, length = self.recording(folder)
        self.assertGreater(count[RAW], 40 * length)  # the raw data and the calibrated data
        self.assertGreater(count[ACTIVATION], 40 * length)

    def test_the_insoles_say_which_part_of_a_foot_touches_the_ground(self):
        feet = {}  # by side
        self.node.create_subscription(
            FootContact, '/sensors/insoles/foot_contact', lambda m: feet.update({m.side: m}), 10
        )
        insoles = self.node.create_client(SetParameters, '/sensors/insoles/set_parameters')
        self.assertTrue(insoles.wait_for_service(10.0))
        loads = (('left_load', 400.0), ('right_load', 0.0), ('forward', 0.0))  # the left heel
        parameters = [Parameter(name, value=value).to_parameter_msg() for name, value in loads]
        done = insoles.call_async(SetParameters.Request(parameters=parameters))
        self.wait(done.done, 'no answer of the insoles')
        left, right = FootContact.SIDE_LEFT, FootContact.SIDE_RIGHT
        self.wait(
            lambda: len(feet) == 2 and feet[left].heel_contact and not feet[right].contact,
            'the left heel is not the only one that touches the ground',
        )
        self.assertTrue(feet[left].contact and feet[left].regions_known)
        self.assertFalse(feet[left].midfoot_contact or feet[left].forefoot_contact)
        self.assertAlmostEqual(feet[left].normal_force, 400.0, delta=0.1)
        self.assertAlmostEqual(feet[left].center_of_pressure.x, 0.03, delta=1e-3)
        self.assertTrue(math.isnan(feet[right].center_of_pressure.x))  # in the air

    def test_a_trial_names_the_files_of_every_node_that_calibrates(self):
        subject = self.new_subject()
        self.contract(1.0)
        files = {EMG: self.press(self.calibrate, 'mvc')}
        others = (  # the other sensors on the person, and what the device measures
            ('/human/imus', 'pose'),
            ('/devices/exo/calibration', 'torque_zero'),  # the six joints
            ('/devices/exo/calibration', 'interaction_zero'),  # a sensor that is no joint
            ('/devices/exo/calibration', 'load_zero'),  # a load cell, which gives a force
        )
        for name, calibration in others:
            button = ActionClient(self.node, Calibrate, f'{name}/calibrate')
            files[name] = files.get(name, []) + self.press(button, calibration)
        self.assertEqual([len(files[node]) for node in sorted(files)], [8, 2, 8])
        folder, trial = self.walk_trial()
        named = self.named(trial)
        self.assertEqual(sorted(named), sorted(files))
        for node, saved in files.items():  # every unit of every node, each with its own file
            used = named[node].values()
            listed = [file for units in used for file in units.values() if file]  # none: not done
            self.assertEqual(sorted(listed), sorted(saved))
            for file in saved:
                self.assertTrue(file.startswith(f'subjects/{subject}/calibrations{node}/'), file)
                self.assertTrue((DATA / file).is_file())
        # and the trial has its own copy of each: <calibration>/<unit>.yaml
        for calibration, units in {
            k: v for used in named.values() for k, v in used.items()
        }.items():
            for unit, file in units.items():
                if file:
                    copy = folder / 'calibrations' / calibration / f'{unit}.yaml'
                    self.wait(copy.is_file, f'there is no {copy}', 5.0)
                    self.assertEqual(copy.read_text(), (DATA / file).read_text())

    def test_the_body_of_the_person_moves_as_the_person_does(self):
        self.new_subject()
        self.wait(lambda: len(self.shown.name) == 66, 'the body is not shown')
        self.body.clear()  # of the subject of the test before
        time.sleep(0.3)
        self.assertEqual(self.body, {})  # no sensor is calibrated: no angle is measured
        self.assertEqual(set(self.shown.position), {0.0})  # and the body stands

        pose = ActionClient(self.node, Calibrate, '/human/imus/calibrate')
        # the person stands as the device: seven sensors of their own, and the one of the device
        self.assertEqual(len(self.press(pose, 'pose')), 8)
        self.wait(lambda: len(self.body) == 18, 'the joints of the legs are not measured')
        self.segments.clear()
        time.sleep(0.5)
        # the two topics come together: every message has the whole body, also the chest
        self.assertGreater(len(self.segments), 20)
        whole = all(len(one) == 8 and 't8' in one for one in self.segments)
        self.assertTrue(whole, self.segments[:3])
        self.assertAlmostEqual(self.body[KNEE], 0.0, delta=0.02)  # that pose is zero

        self.assertEqual(self.ask(Command.COMMAND_START, 'KeepWalking'), '')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        # the knee of the person bends with the one of the device, counted from that pose
        self.wait(
            lambda: self.knee > 0.5 and abs(self.body[KNEE] - (self.knee - HOME)) < 0.05,
            f'the knee of the person does not follow: {self.body.get(KNEE)} and {self.knee}',
        )
        self.assertAlmostEqual(self.body['right_knee_frontal'], 0.0, delta=0.01)
        shown = dict(zip(self.shown.name, self.shown.position, strict=True))
        self.assertAlmostEqual(shown[KNEE], self.body[KNEE], delta=0.1)
        self.assertEqual(shown['left_elbow_sagittal'], 0.0)  # not measured: shown at zero
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')

    def test_nothing_is_calibrated_during_a_trial(self):
        self.new_subject()
        self.contract(1.0)
        folder = self.start('KeepWalking')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        sent = self.calibrate.send_goal_async(Calibrate.Goal(calibration='mvc', unit=THIGH))
        self.wait(sent.done, 'no answer')
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', done.result().result.message)
        self.assertEqual(self.mode, 'RUN')  # the device went on
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        trial = self.closed(folder)
        self.assertEqual(trial['calibrations'][EMG], {'mvc': {THIGH: None, HAMSTRING: None}})
        self.assertEqual([e for e in self.events(trial) if 'calibration' in e], [])

    def test_a_protocol_calibrates_as_its_step(self):
        subject = self.new_subject()
        self.contract(1.0)
        folder = self.start('CalibrateThenWalk')
        listed = [f'{EMG}/mvc']
        self.wait(lambda: list(self.state.calibrating) == listed, 'it is not listed')
        # only that one: another calibration is still refused while the protocol runs
        pose = ActionClient(self.node, Calibrate, '/human/imus/calibrate')
        self.assertTrue(pose.wait_for_server(10.0))
        sent = pose.send_goal_async(Calibrate.Goal(calibration='pose'))
        self.wait(sent.done, 'no answer')
        done = sent.result().get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', done.result().result.message)

        self.wait(lambda: self.knee > 0.5, 'it does not walk after the calibration', 15.0)
        self.assertEqual(list(self.state.calibrating), [])
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        trial = self.closed(folder)
        file = self.named(trial)[EMG]['mvc'][THIGH]  # the trial says which file the step made
        self.assertTrue(file.startswith(f'subjects/{subject}/calibrations/human/emg/mvc/{THIGH}/'))
        self.assertTrue((DATA / file).is_file())

    def test_done_ends_a_calibration_with_what_it_collected(self):
        self.new_subject()
        self.contract(1.0)
        finish = self.node.create_client(Trigger, f'{EMG}/finish')
        self.assertTrue(finish.wait_for_service(10.0))

        def done():
            answer = finish.call_async(Trigger.Request())
            self.wait(answer.done, 'no answer')
            return answer.result()

        self.assertFalse(done().success)  # nothing collects
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration='mvc', unit=THIGH, duration=60.0)
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        time.sleep(1.0)
        answer = done()
        self.assertTrue(answer.success, answer.message)
        ended = sent.result().get_result_async()
        self.wait(ended.done, 'the calibration does not end', 2.0)
        self.assertEqual(ended.result().status, GoalStatus.STATUS_SUCCEEDED)
        self.wait(lambda: self.used()[0], 'the result is not used')

    def test_the_range_of_the_subject_is_collected_until_done_and_limits_the_knee(self):
        subject = self.new_subject()
        safety = self.node.create_client(
            GetParameters, '/devices/exo/safety_controller/get_parameters'
        )
        finish = self.node.create_client(Trigger, f'{DEVICE}/finish')
        self.assertTrue(safety.wait_for_service(10.0) and finish.wait_for_service(10.0))
        limits = [f'{KNEE}/position.subject_min', f'{KNEE}/position.subject_max']

        def held():
            answer = safety.call_async(GetParameters.Request(names=limits))
            self.wait(answer.done, 'no answer of the safety controller')
            return [value.double_value for value in answer.result().values]

        def done():
            answer = finish.call_async(Trigger.Request())
            self.wait(answer.done, 'no answer')
            return answer.result()

        self.wait(lambda: all(math.isnan(value) for value in held()), 'a new subject has a range')
        folder = self.start('KneeRangeOfAWalk')
        self.wait(lambda: list(self.state.calibrating) == [f'{DEVICE}/knee_range'], 'not listed')
        self.wait(lambda: self.knee > 0.5, 'it does not walk', 15.0)
        time.sleep(2.0)  # a whole step
        self.assertTrue(self.session.trial, 'it ended before the operator said done')
        answer = done()
        self.assertTrue(answer.success, answer.message)
        self.closed(folder)  # the protocol ends with its step
        self.wait(lambda: not math.isnan(held()[1]), 'the safety controller has no range')
        lowest, highest = held()
        self.assertAlmostEqual(lowest, HOME, delta=0.02)  # it walked from home
        self.assertGreater(highest, 0.5)
        # saved for the subject; the trial may close before the safety controller holds it, and
        # then the next trial names it
        listed = self.node.create_client(ListCalibrations, f'{DEVICE}/list_calibrations')
        self.assertTrue(listed.wait_for_service(10.0))

        def files():
            asked = ListCalibrations.Request(calibration='knee_range', unit=KNEE)
            answer = listed.call_async(asked)
            self.wait(answer.done, 'no list')
            return list(answer.result().files)

        saved = files()
        self.assertEqual(len(saved), 1)
        self.assertTrue(
            saved[0].startswith(f'subjects/{subject}/calibrations{DEVICE}/knee_range/')
        )

        # stopped before done: no result, and the range in use stays
        folder = self.start('KneeRangeOfAWalk')
        self.wait(lambda: list(self.state.calibrating) == [f'{DEVICE}/knee_range'], 'not listed')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.closed(folder)
        self.assertFalse(done().success)  # nothing collects
        self.assertEqual(held(), [lowest, highest])
        self.assertEqual(files(), saved)

    def test_a_protocol_that_needs_a_calibration_waits_for_it(self):
        self.new_subject()
        why = self.ask_start('WalkCalibrated')
        self.assertIn(f'not calibrated: {EMG} mvc', why)
        self.assertIn(THIGH, why)
        self.assertIn(HAMSTRING, why)
        self.assertEqual(self.mode, 'STANDBY')  # nothing started, and nothing is recorded
        self.assertEqual(self.session.trial, '')
        self.contract(1.0)
        self.press(self.calibrate, 'mvc', THIGH)
        time.sleep(0.5)  # the supervisor hears the node
        why = self.ask(Command.COMMAND_START, 'WalkCalibrated')
        self.assertEqual(why, f'not calibrated: {EMG} mvc {HAMSTRING}')
        self.press(self.calibrate, 'mvc')  # every muscle
        time.sleep(0.5)
        self.assertEqual(self.ask(Command.COMMAND_START, 'WalkCalibrated'), '')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait(lambda: self.mode == 'STANDBY', 'it does not stop')

    def test_without_a_subject_the_trial_says_that_it_was_not_saved(self):
        self.contract(1.0)
        self.assertEqual(self.calibrated(), '')
        _, trial = self.walk_trial()
        self.assertEqual(trial['subject'], '')
        self.assertEqual(self.named(trial)[EMG], {'mvc': {THIGH: 'not saved', HAMSTRING: None}})

    def test_a_session_that_starts_again_during_a_trial_keeps_the_subject(self):
        subject = self.new_subject()
        self.contract(1.0)
        file = self.calibrated()
        self.assertEqual(self.used(), (True, file))
        self.assertEqual(self.ask(Command.COMMAND_START, 'KeepWalking'), '')
        self.wait(lambda: self.knee > 0.5, 'it does not walk')
        before = system.process('session')
        os.kill(before, signal.SIGKILL)
        self.wait(lambda: system.process('session') not in (None, before), 'no new session', 30.0)
        type(self).session = None
        self.wait(lambda: self.session is not None, 'the new session says nothing', 10.0)
        self.assertEqual(self.session.subject, subject)  # it comes back with it
        self.assertEqual(self.mode, 'RUN')  # the walk goes on
        self.assertEqual(self.calibrations.subject, subject)
        self.assertEqual(self.used(), (True, file))  # the calibration in use never went away
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        self.wait_recorder()
