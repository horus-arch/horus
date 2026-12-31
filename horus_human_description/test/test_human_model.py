"""The node that gives the body of the selected subject. The test is the session."""

import atexit
import contextlib
import math
from pathlib import Path
import shutil
import tempfile
import threading
import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from human_msgs.msg import Anthropometrics
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from urdf_parser_py.urdf import URDF

from horus_human_description import body_builder as builder
from horus_human_description import body_model, subject_file
from horus_human_description.scaling import MEASUREMENTS
from horus_msgs.msg import BodyState, JointLimits, SessionState, SupervisorState
from horus_msgs.srv import SetJointLimits, SetMeasurements

DATA = Path(tempfile.mkdtemp()) / 'data'
atexit.register(shutil.rmtree, DATA.parent, ignore_errors=True)


def generate_test_description():
    publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='/human',
        parameters=[{'robot_description': body_model.urdf(builder.build())}],
        remappings=[('joint_states', 'joint_states_shown')],
    )
    human = Node(
        package='horus_human_description',
        executable='human_model',
        name='model',
        namespace='/human',
        parameters=[{'data_root': str(DATA)}],
        output='screen',
    )
    return LaunchDescription([publisher, human, launch_testing.actions.ReadyToTest()])


class TestHumanModel(unittest.TestCase):
    count = 0  # subjects made so far

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node('test_human')
        cls.description = ''
        cls.status = DiagnosticStatus(level=b'\xff')
        cls.joints = JointState()
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        node.create_subscription(String, '/human/robot_description', cls.on_description, latched)
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)
        node.create_subscription(
            JointState, '/human/joint_states_shown', lambda m: setattr(cls, 'joints', m), 10
        )
        cls.measured = node.create_publisher(JointState, '/human/joint_states', 10)
        cls.session = node.create_publisher(SessionState, '/horus/session/state', latched)
        cls.supervisor = node.create_publisher(SupervisorState, '/horus/supervisor/state', 20)
        cls.body = BodyState()
        node.create_subscription(
            BodyState, '/human/model/state', lambda m: setattr(cls, 'body', m), latched
        )
        cls.measure = node.create_client(SetMeasurements, '/human/model/set_measurements')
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
    def on_description(cls, msg):
        cls.description = msg.data

    @classmethod
    def on_diagnostics(cls, msg):
        for status in msg.status:
            if status.name == '/human/model':
                cls.status = status

    def wait(self, done, what, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if done():
                return
            time.sleep(0.02)
        self.fail(f'{what}; {self.status.message}')

    def folder(self, text=None):
        """Make the folder of a new subject, as the session does, with a file when asked."""
        type(self).count += 1
        folder = DATA / 'subjects' / f'S{self.count:02d}'
        folder.mkdir(parents=True)
        if text is not None:
            (folder / subject_file.FILE).write_text(text)
        return folder

    def select(self, name):
        self.session.publish(SessionState(subject=name))

    def wait_body(self, expected, what, timeout=10.0):
        """Wait until the published description is the one of this body, and says whose it is."""
        self.wait(
            lambda: body_model.whose(self.description) is not None
            and self.description
            == body_model.urdf(expected, whose=body_model.whose(self.description)),
            what,
            timeout,
        )

    def mass(self):
        robot = URDF.from_xml_string(self.description)
        return sum(link.inertial.mass for link in robot.links if link.inertial)

    def write(self, proportions='', **measurements):
        """Ask the node to write measurements. Return why it was refused, or nothing."""
        self.assertTrue(self.measure.wait_for_service(10.0))
        request = SetMeasurements.Request(
            proportions=proportions, measurements=Anthropometrics(**measurements)
        )
        done = self.measure.call_async(request)
        self.wait(done.done, 'no answer')
        self.assertEqual(done.result().success, not done.result().message)
        return done.result().message

    def setUp(self):
        self.select('')
        self.wait_body(builder.build(), 'the body of the table is not shown', 30.0)

    def test_without_a_subject_the_body_of_the_table_is_shown_standing(self):
        self.wait(lambda: 'no subject: 1.74 m, 73.0 kg' in self.status.message, 'no report')
        self.assertEqual(self.status.level, DiagnosticStatus.WARN)
        self.assertAlmostEqual(self.mass(), 73.0, delta=1e-3)
        self.wait(lambda: len(self.joints.name) == 66, 'the body does not stand')  # 22 joints
        self.assertEqual(set(self.joints.position), {0.0})
        self.assertIn('right_knee_sagittal', self.joints.name)

    def shown(self, joint):
        return dict(zip(self.joints.name, self.joints.position, strict=True)).get(joint)

    def test_the_body_moves_with_the_angles_that_are_measured(self):
        knee, hip = 'right_knee_sagittal', 'right_hip_sagittal'
        self.wait(lambda: self.measured.get_subscription_count() > 0, 'nobody reads the angles')
        both = JointState(name=[knee, hip, 'of_no_body'], position=[0.8, 0.3, 1.0])

        def bent():
            self.measured.publish(both)  # again and again: the node may not hear it yet
            return self.shown(knee) == 0.8

        self.wait(bent, 'the knee is not shown')
        self.assertEqual(self.shown(hip), 0.3)
        self.assertEqual(len(self.joints.name), 66)  # every joint of the body, and no other
        self.assertEqual(self.shown('left_knee_sagittal'), 0.0)  # not measured

        # one that is lost, as an angle that is not a number or none, does not jump at once
        lost = JointState(name=[knee, hip], position=[math.nan, 0.4])
        time.sleep(0.1)
        self.measured.publish(lost)
        self.wait(lambda: self.shown(hip) == 0.4, 'the hip is not shown')
        self.assertEqual(self.shown(knee), 0.8)
        self.wait(lambda: self.shown(knee) == 0.0, 'a joint without data stays as it was', 3.0)
        self.wait(lambda: self.shown(hip) == 0.0, 'the body does not stand again', 3.0)

    def test_the_body_of_a_subject_follows_its_file_also_when_it_changes(self):
        text = 'proportions: female\nanthropometrics: {{height: {}, mass: 55.0}}\n'
        folder = self.folder(text.format(1.60))
        self.select(folder.name)
        self.wait_body(builder.build(folder), 'the body of the subject is not shown')
        whose = folder.name, subject_file.version(folder)
        self.assertEqual(body_model.whose(self.description), whose)
        self.assertAlmostEqual(self.mass(), 55.0, delta=1e-3)
        self.wait(lambda: f'{folder.name}: 1.60 m, 55.0 kg' in self.status.message, 'no report')
        self.assertEqual(self.status.level, DiagnosticStatus.OK)

        (folder / subject_file.FILE).write_text(
            text.format(1.95)
        )  # the operator corrects the height
        self.wait_body(builder.build(folder), 'the new height is not shown')
        self.assertEqual(
            body_model.whose(self.description), (folder.name, subject_file.version(folder))
        )
        self.assertNotEqual(body_model.whose(self.description), whose)
        robot = URDF.from_xml_string(self.description)  # the model says where its floor is
        floor = robot.joint_map['human_floor'].origin.xyz[2]
        self.assertAlmostEqual(floor, -builder.build(folder).pelvis_height, places=4)

    def test_a_new_subject_gets_a_file_to_fill(self):
        folder = self.folder()
        self.select(folder.name)
        self.wait((folder / subject_file.FILE).is_file, 'no file was made')
        self.assertEqual(subject_file.read(folder), ('male', dict.fromkeys(MEASUREMENTS, 0.0)))
        self.wait(lambda: f'{folder.name}: 1.74 m' in self.status.message, 'no report')

    def test_a_file_that_cannot_be_a_body_is_reported_and_the_table_is_shown(self):
        wrong = 'anthropometrics: {height: 1.80, knee_height: 0.95, hip_height: 0.90}\n'
        folder = self.folder(wrong)
        self.select(folder.name)
        self.wait(lambda: 'knee_height' in self.status.message, 'the problem is not reported')
        self.assertEqual(self.status.level, DiagnosticStatus.WARN)
        self.assertIn('The body of the table is shown', self.status.message)
        self.wait_body(builder.build(), 'the body of the table is not shown')

    def test_the_state_says_what_was_measured_and_what_comes_from_the_table(self):
        self.wait(lambda: self.body.tables == ['female', 'male'], 'no state')
        self.assertEqual((self.body.subject, self.body.proportions), ('', 'male'))
        self.assertAlmostEqual(self.body.height, 1.74, places=2)

        measured = '{height: 1.60, mass: 55.0, knee_height: 0.44}'
        folder = self.folder(f'proportions: female\nanthropometrics: {measured}\n')
        self.select(folder.name)
        self.wait(lambda: self.body.subject == folder.name, 'the state does not follow')
        self.assertEqual(self.body.proportions, 'female')
        self.assertAlmostEqual(self.body.measurements.height, 1.60, places=5)
        self.assertAlmostEqual(self.body.measurements.knee_height, 0.44, places=5)
        self.assertEqual(self.body.measurements.hip_height, 0.0)  # not measured
        self.assertIn('upper_leg', self.body.estimated)  # the hip was not measured
        self.assertNotIn('height', self.body.estimated)
        self.assertEqual(self.body.problem, '')
        self.wait_body(builder.build(folder), 'the body is not shown')  # or the next test sees it

    def test_measurements_are_written_into_the_file_and_the_body_follows(self):
        folder = self.folder()
        self.select(folder.name)
        self.wait((folder / subject_file.FILE).is_file, 'no file was made')
        self.assertEqual(self.write('female', height=1.70, mass=60.0, foot_length=0.25), '')
        table, measured = subject_file.read(folder)
        self.assertEqual(table, 'female')
        given = (measured['height'], measured['mass'], measured['foot_length'])
        self.assertEqual(given, (1.7, 60.0, 0.25))
        self.assertEqual(measured['hip_height'], 0.0)
        self.assertIn(
            '# [kg]', (folder / subject_file.FILE).read_text()
        )  # it still explains itself
        self.wait_body(builder.build(folder), 'the body does not follow')
        self.wait(lambda: abs(self.body.mass - 60.0) < 1e-3, 'the state does not follow')
        self.assertEqual(self.body.proportions, 'female')

        self.assertEqual(self.write(height=1.75, mass=60.0), '')  # no table: the one of the file
        self.assertEqual(subject_file.read(folder)[0], 'female')
        # what is not sent is not measured
        self.assertEqual(subject_file.read(folder)[1]['foot_length'], 0.0)
        self.wait_body(builder.build(folder), 'the body does not follow')

    def limits(self):
        """Give the limits of the body in degrees, by joint, each with whether it was measured."""
        return {
            one.joint: (
                round(math.degrees(one.min), 3),
                round(math.degrees(one.max), 3),
                one.min_given,
                one.max_given,
            )
            for one in self.body.limits
        }

    def limit(self, *limits):
        """Ask the node to write joint limits. Return why it was refused, or nothing."""
        client = self.node.create_client(SetJointLimits, '/human/model/set_joint_limits')
        self.assertTrue(client.wait_for_service(10.0))
        done = client.call_async(SetJointLimits.Request(limits=limits))
        self.wait(done.done, 'no answer')
        self.assertEqual(done.result().success, not done.result().message)
        return done.result().message

    def test_a_joint_has_the_normal_limits_until_those_of_the_subject_are_written(self):
        knee, hip = 'right_knee_sagittal', 'left_hip_sagittal'
        self.assertIn('no subject', self.limit(JointLimits(joint=knee)))
        folder = self.folder('proportions: female\n')
        self.select(folder.name)
        self.wait(lambda: self.body.subject == folder.name, 'the state does not follow')
        self.assertEqual(self.limits()[knee], (-1.6, 141.9, False, False))

        most = JointLimits(joint=knee, max=math.radians(95.0), max_given=True)
        self.assertEqual(self.limit(most, JointLimits(joint=hip)), '')
        self.wait(lambda: self.limits()[knee] == (-1.6, 95.0, False, True), 'it is not used')
        self.assertEqual(self.limits()[hip], (-18.1, 133.8, False, False))
        self.assertEqual(self.write(height=1.70), '')
        self.wait(lambda: abs(self.body.height - 1.70) < 1e-5, 'the height is not used')
        self.assertEqual(self.limits()[knee], (-1.6, 95.0, False, True))

        # a joint that is beyond what is normal has only its own limit
        stiff = JointLimits(joint=knee, min=math.radians(150.0), min_given=True)
        self.assertEqual(self.limit(stiff), '')
        self.wait(lambda: self.limits()[knee][0] == 150.0, 'it is not used')
        self.assertTrue(math.isnan(self.limits()[knee][1]))

        before = (folder / subject_file.FILE).read_text()
        far = JointLimits(joint=knee, max=95.0, max_given=True)  # degrees: a wrong unit
        self.assertIn('from -180 to 180', self.limit(far))
        self.assertIn('no joint knee', self.limit(JointLimits(joint='knee')))
        self.assertEqual((folder / subject_file.FILE).read_text(), before)

        self.assertEqual(self.limit(JointLimits(joint=knee)), '')  # the normal ones again
        self.wait(lambda: self.limits()[knee] == (-1.6, 141.9, False, False), 'they stay')

    def test_limits_that_cannot_be_read_are_a_problem_and_not_the_normal_ones(self):
        folder = self.folder('joint_limits: {right_knee_sagittal: {max: far}}\n')
        self.select(folder.name)
        self.wait(lambda: self.body.subject == folder.name, 'the state does not follow')
        self.assertIn('right_knee_sagittal', self.body.problem)
        self.assertEqual(self.limits(), {})

    def test_measurements_that_cannot_be_a_body_are_refused_and_change_nothing(self):
        self.assertIn('no subject', self.write(height=1.80))

        folder = self.folder()
        self.select(folder.name)
        self.wait((folder / subject_file.FILE).is_file, 'no file was made')
        self.wait(lambda: self.body.subject == folder.name, 'the state does not follow')
        before = (folder / subject_file.FILE).read_text()
        self.assertIn('knee_height', self.write(height=1.80, knee_height=0.95, hip_height=0.90))
        self.assertIn('not negative', self.write(height=-1.0))
        self.assertIn('no table', self.write('child', height=1.20))
        self.assertEqual((folder / subject_file.FILE).read_text(), before)

    def test_a_file_that_cannot_be_written_ends_nothing_and_stays_as_it_was(self):
        folder = self.folder('anthropometrics: {height: 1.80}\n')
        other = self.folder()  # a subject whose file cannot be made
        for each in (folder, other):
            each.chmod(0o500)
        try:
            self.select(folder.name)
            self.wait(lambda: self.body.subject == folder.name, 'the state does not follow')
            self.assertIn('cannot be written', self.write(height=1.70))
            self.assertEqual(subject_file.read(folder)[1]['height'], 1.8)
            self.select(other.name)
            self.wait(lambda: 'has no file' in self.status.message, 'nobody says it')
        finally:
            for each in (folder, other):
                each.chmod(0o700)
        self.wait((other / subject_file.FILE).is_file, 'it is not tried again')

    def test_measurements_stay_while_a_trial_is_recorded_or_a_device_may_move(self):
        folder = self.folder()
        self.select(folder.name)
        self.wait((folder / subject_file.FILE).is_file, 'no file was made')
        self.wait(lambda: self.body.subject == folder.name, 'the state does not follow')
        before = (folder / subject_file.FILE).read_text()

        self.session.publish(SessionState(subject=folder.name, trial='2026-12-31_10-00-00'))
        self.wait(lambda: 'trial' in self.write(height=1.80), 'a trial does not lock them', 5.0)
        self.session.publish(SessionState(subject=folder.name))
        try:
            self.supervisor.publish(
                SupervisorState(mode=SupervisorState.MODE_RUN, may_move=['exo'])
            )
            self.wait(lambda: 'may move' in self.write(height=1.80), 'motion locks nothing', 5.0)
            self.assertEqual((folder / subject_file.FILE).read_text(), before)
        finally:
            self.supervisor.publish(SupervisorState(mode=SupervisorState.MODE_STANDBY))
        self.wait(lambda: self.write(height=1.80) == '', 'they stay locked', 5.0)
        self.assertEqual(subject_file.read(folder)[1]['height'], 1.8)
        self.wait_body(builder.build(folder), 'the body does not follow')
