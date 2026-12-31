"""The EMG node with a simulated sensor. The test is the operator and the session."""

import atexit
import contextlib
import math
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from human_msgs.msg import EmgArray, EstimateInfo, MuscleActivation, MuscleActivationArray
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import launch_testing.actions
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import rosbag2_py
import yaml

from horus_msgs.action import Calibrate
from horus_msgs.msg import CalibrationState, SessionState, SupervisorState
from horus_msgs.srv import ListCalibrations, LoadCalibration

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)
THIGH = 'right_rectus_femoris'
HAMSTRING = 'right_biceps_femoris'
AMPLITUDE = 0.001  # of the sensor at full contraction [V]
FILES = f'subjects/{{}}/calibrations/human/emg/mvc/{THIGH}'


def generate_test_description():
    sensor = LifecycleNode(
        package='horus_sim',
        executable='emg',
        name='emg',
        namespace='/sensors',
        parameters=[{'muscles': [THIGH, HAMSTRING], 'amplitude': AMPLITUDE}],
        autostart=True,
    )
    emg = LifecycleNode(
        package='horus_human',
        executable='emg',
        name='emg',
        namespace='/human',
        parameters=[
            {
                'source': '/sensors/emg/emg',
                'calibrations': ['mvc'],
                'mvc.type': 'horus_human/EmgMvc',
                'mvc.duration': 1.0,
                'data_root': str(DATA),
            }
        ],
        autostart=True,
        output='screen',
    )
    return LaunchDescription([sensor, emg, launch_testing.actions.ReadyToTest()])


class TestEmgNode(unittest.TestCase):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_emg')
        cls.activation = {}  # by muscle, of the last message
        cls.messages = 0
        cls.envelope = EmgArray()
        cls.state = CalibrationState()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(
            MuscleActivationArray, '/human/emg/muscle_activation', cls.on_activation, 10
        )
        node.create_subscription(EmgArray, '/human/emg/envelope', cls.on_envelope, 10)
        node.create_subscription(CalibrationState, '/horus/calibrations', cls.on_state, latched)
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.mode = None  # that the test says as the supervisor; None: it is silent
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 10)
        node.create_timer(0.1, cls.tell)
        cls.calibrate = ActionClient(node, Calibrate, '/human/emg/calibrate')
        cls.sensor = node.create_client(SetParameters, '/sensors/emg/set_parameters')
        cls.switch = node.create_client(ChangeState, '/sensors/emg/change_state')
        cls.lister = node.create_client(ListCalibrations, '/human/emg/list_calibrations')
        cls.loader = node.create_client(LoadCalibration, '/human/emg/load_calibration')
        cls.report = DiagnosticStatus()  # the last one of the node
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        cls.thread = threading.Thread(target=cls.spin, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()
        cls.thread.join()

    @classmethod
    def spin(cls):
        with contextlib.suppress(ExternalShutdownException):
            rclpy.spin(cls.node)

    @classmethod
    def tell(cls):
        if cls.mode is not None:
            cls.supervisor.publish(SupervisorState(mode=cls.mode))

    @classmethod
    def on_activation(cls, msg):
        cls.activation = {
            f'right_{one.muscle.name}': (one.activation, one.reference) for one in msg.activations
        }
        cls.messages += 1

    @classmethod
    def on_envelope(cls, msg):
        cls.envelope = msg

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/human/emg':
                cls.report = status

    @classmethod
    def on_state(cls, msg):
        if msg.node == '/human/emg':
            cls.state = msg

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.01)
        self.fail(f'{what}; {self.activation}; {self.state}')

    def select(self, subject):
        """Be the session: select a subject, and wait until the node follows."""
        self.session.publish(SessionState(subject=subject))
        self.wait(
            lambda: self.state.subject == subject and len(self.state.calibrations) == 2,
            f'the node does not follow subject {subject!r}',
            30.0,
        )

    def new_subject(self):
        """Select a subject that nobody has used yet."""
        type(self).count += 1
        subject = f'S{self.count:02d}'
        self.select(subject)
        return subject

    def contract(self, level):
        """Be the person: contract the muscles to this part of the maximum."""
        self.assertTrue(self.sensor.wait_for_service(10.0))
        parameter = Parameter('contraction', value=float(level)).to_parameter_msg()
        done = self.sensor.call_async(SetParameters.Request(parameters=[parameter]))
        self.wait(done.done, 'no answer of the sensor')
        self.assertTrue(done.result().results[0].successful)
        time.sleep(0.4)  # the envelope looks back 0.1 s

    def ask(self, unit=THIGH, calibration='mvc', duration=0.0):
        """Press the button. Return the goal, or nothing when it was refused."""
        self.assertTrue(self.calibrate.wait_for_server(10.0))
        goal = Calibrate.Goal(calibration=calibration, unit=unit, duration=duration)
        sent = self.calibrate.send_goal_async(goal)
        self.wait(sent.done, 'no answer')
        return sent.result() if sent.result().accepted else None

    def calibrated(self, **arguments):
        """Press the button and wait for the end. Return how it ended, and the result."""
        goal = self.ask(**arguments)
        self.assertIsNotNone(goal, 'the calibration was refused')
        done = goal.get_result_async()
        self.wait(done.done, 'the calibration does not end')
        return done.result().status, done.result().result

    def used(self, unit=THIGH):
        """What the node says that a unit uses: whether it is calibrated, and its file."""
        return next(
            (one.calibrated, one.file) for one in self.state.calibrations if one.unit == unit
        )

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(10.0))
        done = client.call_async(request)
        self.wait(done.done, 'no answer')
        return done.result()

    def saved(self, unit=THIGH):
        """Ask the node for the saved results of a unit."""
        return self.call(self.lister, ListCalibrations.Request(calibration='mvc', unit=unit))

    def use(self, file, unit=THIGH):
        """Ask the node to use a saved result. Return why it was refused, or nothing."""
        request = LoadCalibration.Request(calibration='mvc', unit=unit, file=file)
        answer = self.call(self.loader, request)
        self.assertEqual(answer.success, not answer.message)
        return answer.message

    def switch_sensor(self, transition):
        """Stop the sensor, or start it again."""
        request = ChangeState.Request(transition=Transition(id=transition))
        self.assertTrue(self.call(self.switch, request).success)

    def assert_activation(self, expected, unit=THIGH):
        self.wait(
            lambda: unit in self.activation and abs(self.activation[unit][0] - expected) < 0.03,
            f'the activation of {unit} is not {expected}',
            3.0,
        )

    def assert_no_activation(self, unit=THIGH):
        before = self.messages
        self.wait(lambda: self.messages > before + 2, 'the node does not publish')
        self.assertNotIn(unit, self.activation)

    def setUp(self):
        self.wait(lambda: self.messages > 0, 'the node does not publish', 30.0)
        self.select('')

    def test_it_says_how_late_its_values_are(self):
        said = {}
        topics = ('envelope', 'muscle_activation')
        for topic in topics:
            self.node.create_subscription(
                EstimateInfo,
                f'/human/emg/{topic}_info',
                lambda msg, topic=topic: said.update({topic: msg}),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self.wait(lambda: len(said) == 2, 'it does not say it')
        for topic in topics:
            self.assertEqual(list(said[topic].inputs), ['/sensors/emg/emg'])
            self.assertAlmostEqual(said[topic].window, 0.1)
            self.assertAlmostEqual(said[topic].delay, 0.05)  # the middle of the window

    def test_a_muscle_is_calibrated_and_saved(self):
        subject = self.new_subject()
        self.assert_no_activation()
        self.contract(1.0)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertIn(THIGH, result.summary)
        self.assertEqual(len(result.files), 1)
        self.assertTrue(result.files[0].startswith(FILES.format(subject)), result.files)
        saved = yaml.safe_load((DATA / result.files[0]).read_text())
        self.assertEqual(
            (saved['node'], saved['calibration'], saved['unit'], saved['plugin']),
            ('/human/emg', 'mvc', THIGH, 'horus_human/EmgMvc'),
        )
        self.assertAlmostEqual(saved['result']['maximum'], AMPLITUDE / math.sqrt(2), delta=2e-5)

        self.assert_activation(1.0)
        self.assertEqual(self.activation[THIGH][1], MuscleActivation.REFERENCE_MVC)
        self.assertNotIn(HAMSTRING, self.activation)  # only what was asked
        self.assertEqual(self.used(), (True, result.files[0]))
        self.assertEqual(self.used(HAMSTRING), (False, ''))
        self.contract(0.5)
        self.assert_activation(0.5)

    def test_the_raw_signal_of_the_contraction_is_next_to_the_result(self):
        self.new_subject()
        self.contract(1.0)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        raw = (DATA / result.files[0]).with_suffix('.mcap')
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=str(raw), storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''),
        )
        messages = []
        while reader.has_next():
            messages.append(reader.read_next())
        self.assertEqual({topic for topic, _, _ in messages}, {'/sensors/emg/emg'})
        # one second of a signal with 50 messages per second
        self.assertGreater(len(messages), 30)
        self.assertLess(messages[-1][2] - messages[0][2], 1.3e9)

    def test_a_calibration_that_is_cancelled_saves_nothing(self):
        subject = self.new_subject()
        self.contract(1.0)
        goal = self.ask(duration=5.0)
        self.assertIsNotNone(goal)
        time.sleep(0.5)  # it collects
        cancelled = goal.cancel_goal_async()
        done = goal.get_result_async()
        self.wait(done.done, 'the calibration does not end', 2.0)
        self.assertTrue(cancelled.done())
        self.assertEqual(done.result().status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(done.result().result.files, [])
        self.assertEqual(list((DATA / 'subjects').glob(f'{subject}/**/*.*')), [])
        self.assertEqual(self.used(), (False, ''))

    def test_a_sensor_that_stops_and_comes_back_goes_on_with_its_calibration(self):
        subject = self.new_subject()
        self.contract(1.0)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.contract(0.5)
        self.assert_activation(0.5)
        self.wait(lambda: self.report.level == DiagnosticStatus.OK, 'the node does not report')

        self.switch_sensor(Transition.TRANSITION_DEACTIVATE)
        self.wait(
            lambda: self.report.level == DiagnosticStatus.ERROR,
            'the node does not say that the data stopped',
        )
        self.assertIn('no data', self.report.message)
        before = self.messages
        time.sleep(0.5)
        self.assertEqual(self.messages, before)  # nothing old is sent on

        self.switch_sensor(Transition.TRANSITION_ACTIVATE)
        self.wait(lambda: self.messages > before + 2, 'the data does not come back')
        self.wait(lambda: self.report.level == DiagnosticStatus.OK, 'it still reports no data')
        self.assert_activation(0.5)  # with the calibration from before
        self.assertEqual(self.used(), (True, result.files[0]))
        self.assertEqual(self.state.subject, subject)

    def test_a_calibration_needs_data_from_its_start_to_its_end(self):
        self.new_subject()
        self.contract(1.0)
        goal = self.ask(duration=2.0)
        self.assertIsNotNone(goal)
        time.sleep(0.3)  # it collects, and then the sensor is lost
        self.switch_sensor(Transition.TRANSITION_DEACTIVATE)
        done = goal.get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.switch_sensor(Transition.TRANSITION_ACTIVATE)
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{THIGH}: no data for', done.result().result.message)
        self.assertEqual(self.used(), (False, ''))
        self.wait(lambda: self.report.level == DiagnosticStatus.OK, 'it still reports no data')

    def test_the_envelope_is_shown_for_every_muscle_also_without_a_calibration(self):
        self.new_subject()
        self.contract(1.0)
        self.assert_no_activation()
        self.assertEqual([one.name for one in self.envelope.channels], [THIGH, HAMSTRING])
        for one in self.envelope.channels:
            self.assertEqual((len(one.voltage), one.sample_rate), (20, 1000.0))  # as the sensor
            self.assertAlmostEqual(one.voltage[-1], AMPLITUDE / math.sqrt(2), delta=2e-5)
        status, result = self.calibrated()  # the maximum is the value that was shown
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        saved = yaml.safe_load((DATA / result.files[0]).read_text())
        self.assertAlmostEqual(
            saved['result']['maximum'], self.envelope.channels[0].voltage[-1], delta=2e-5
        )

    def test_all_muscles_at_once(self):
        subject = self.new_subject()
        self.contract(1.0)
        status, result = self.calibrated(unit='')
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(len(result.files), 2)
        self.assertEqual(len(list((DATA / 'subjects' / subject).rglob('*.yaml'))), 2)
        self.contract(0.25)
        self.assert_activation(0.25)
        self.assert_activation(0.25, HAMSTRING)

    def test_every_subject_has_their_own(self):
        first = self.new_subject()
        self.contract(1.0)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assert_activation(1.0)

        self.new_subject()
        self.assertEqual(self.used(), (False, ''))
        self.assert_no_activation()

        self.select(first)  # the file comes back, without a new calibration
        self.assertEqual(self.used(), (True, result.files[0]))
        self.assert_activation(1.0)

    def test_the_newest_file_is_the_one_that_is_loaded(self):
        subject = self.new_subject()
        self.contract(1.0)
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)
        self.contract(0.5)
        status, second = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, second.message)
        self.assertEqual(len(list((DATA / FILES.format(subject)).glob('*.yaml'))), 2)  # both stay
        self.select('')
        self.select(subject)
        self.assertEqual(self.used(), (True, second.files[0]))
        self.assert_activation(1.0)  # half the contraction is the maximum of the second file

    def test_an_older_result_can_be_used_again_and_stays_until_the_next_calibration(self):
        subject = self.new_subject()
        self.assertEqual(self.saved().files, [])
        self.contract(1.0)
        first = self.calibrated()[1].files[0]
        self.contract(0.5)
        second = self.calibrated()[1].files[0]
        self.assert_activation(1.0)

        listed = self.saved()
        self.assertEqual((listed.files, listed.in_use), ([second, first], second))
        self.assertEqual(listed.message, '')
        self.assertEqual(len(listed.times), 2)
        self.assertRegex(listed.results[1], r'^\{maximum: \S+\}$')  # for people, in one line

        self.assertEqual(self.use(first), '')
        self.assert_activation(0.5)  # half of the maximum of the first file
        self.wait(lambda: self.used() == (True, first), 'the state does not name the older file')
        self.assertEqual(self.saved().in_use, first)
        self.select('')  # the choice is kept, also when the subject is selected again
        self.select(subject)
        self.assertEqual(self.used(), (True, first))
        self.assert_activation(0.5)

        self.assertIn('not a file of this unit', self.use(first, HAMSTRING))
        self.assertIn('not a file of this unit', self.use('../../other.yaml'))
        self.assertEqual(self.used(), (True, first))

        third = self.calibrated()[1].files[0]  # a new calibration is used, not the old choice
        self.assertEqual(self.used(), (True, third))
        self.select('')
        self.assertIn('no subject', self.saved().message)
        self.assertIn('no subject', self.use(first))
        self.select(subject)
        self.assertEqual(self.used(), (True, third))

    def test_without_a_subject_it_is_used_but_not_saved(self):
        before = sorted(DATA.rglob('*.yaml'))
        self.contract(1.0)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        self.assertEqual(result.files, [])
        self.assertEqual(self.used(), (True, ''))
        self.assert_activation(1.0)
        self.assertEqual(sorted(DATA.rglob('*.yaml')), before)

        self.new_subject()  # what was not saved belongs to nobody
        self.assertEqual(self.used(), (False, ''))
        self.assert_no_activation()

    def test_a_calibration_that_fails_changes_nothing(self):
        subject = self.new_subject()
        self.contract(1.0)
        status, first = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, first.message)
        self.contract(0.0)  # the person does not contract
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn(f'{THIGH}: the signal is too weak', result.message)
        self.assertEqual(result.files, [])
        self.assertEqual(self.used(), (True, first.files[0]))
        self.assertEqual(len(list((DATA / FILES.format(subject)).glob('*.yaml'))), 1)
        self.contract(0.5)
        self.assert_activation(0.5)

    def test_what_cannot_run_is_refused_and_a_cancel_changes_nothing(self):
        self.new_subject()
        self.assertIsNone(self.ask(calibration='offset'))  # no such calibration
        self.assertIsNone(self.ask(unit='left_soleus'))  # no such muscle
        self.contract(1.0)
        goal = self.ask(duration=3.0)
        self.assertIsNotNone(goal)
        self.assertIsNone(self.ask())  # one at a time
        cancelled = goal.cancel_goal_async()
        self.wait(cancelled.done, 'no answer to the cancel')
        done = goal.get_result_async()
        self.wait(done.done, 'the calibration does not end')
        self.assertEqual(done.result().status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(self.used(), (False, ''))
        self.assert_no_activation()
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)  # the next one works

    def test_nothing_changes_while_a_protocol_runs(self):
        self.new_subject()
        self.contract(1.0)
        goal = self.ask(duration=3.0)
        self.assertIsNotNone(goal)
        time.sleep(0.5)  # it collects
        type(self).mode = SupervisorState.MODE_RUN  # a protocol starts meanwhile
        done = goal.get_result_async()
        self.wait(done.done, 'the calibration goes on during the protocol', 2.0)
        self.assertEqual(done.result().status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', done.result().result.message)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_ABORTED)
        self.assertIn('a protocol runs', result.message)
        self.assertEqual(self.used(), (False, ''))
        type(self).mode = SupervisorState.MODE_STANDBY
        time.sleep(0.3)
        self.assertEqual(self.calibrated()[0], GoalStatus.STATUS_SUCCEEDED)
        type(self).mode = None

    def test_a_subject_that_changes_during_a_protocol_is_followed_after_it(self):
        subject = self.new_subject()
        self.contract(1.0)
        status, result = self.calibrated()
        self.assertEqual(status, GoalStatus.STATUS_SUCCEEDED, result.message)
        type(self).mode = SupervisorState.MODE_RUN
        time.sleep(0.3)
        self.session.publish(SessionState(subject=''))  # as a session that starts again
        time.sleep(1.0)
        self.assertEqual(self.state.subject, subject)  # the data of the trial do not change
        self.assertEqual(self.used(), (True, result.files[0]))
        self.assert_activation(1.0)
        type(self).mode = SupervisorState.MODE_STANDBY
        self.wait(lambda: self.state.subject == '', 'it does not follow after the protocol')
        self.assertEqual(self.used(), (False, ''))
        type(self).mode = None
