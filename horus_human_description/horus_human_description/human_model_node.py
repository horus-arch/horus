"""The node that gives the body of the selected subject to the rest of the system.

It follows the subject of the session. For each subject it reads the file with the measurements,
scales the body, and hands the robot description to a robot_state_publisher, which publishes it and
the frames of the segments. The file can be changed while the node runs: it is read again.

The body moves with the joint angles of the person, whoever measures them: an estimator, or a
sensor that gives them itself. That publisher needs every joint, so this node fills in the others.

The service that writes the measurements is refused while a trial is recorded or a device may move,
so that the body does not change in the middle of a recording.

It shows the angles 25 times per second at most: a picture needs no more. So it is written in
Python, with the executor that waits for events: the usual one needs three times the processor for
a sensor that sends 100 times per second.
"""

import contextlib
import math
from pathlib import Path
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from horus_human_description import body_builder as builder
from horus_human_description import body_model, skeleton, subject_file
from horus_human_description.body_look import Look
from horus_human_description.human_model_parameters import human_model
from horus_human_description.scaling import MEASUREMENTS
from horus_human_description.sensor_parameters import sensor
from horus_msgs.msg import BodyState, JointLimits, SessionState, SupervisorState
from horus_msgs.srv import SetJointLimits, SetMeasurements

CHECK = 1.0  # between two looks at the file of the subject [s]
SILENT = 5.0  # what the session or the supervisor said last is not true after this time [s]
SHOW = 0.04  # between two pictures of the body, at least [s]
HOLD = 1.0  # a joint that is lost keeps its last angle: one lost message is no jump [s]


def joined(joint, given, normal):
    """Give the limits of a joint [rad]: those of the subject, and the normal ones for the rest."""
    sides = {**normal, **given}
    if sides.get('min', -math.inf) >= sides.get('max', math.inf):
        sides = given  # this joint is not a normal one
    return JointLimits(
        joint=joint,
        min=math.radians(sides.get('min', math.nan)),
        max=math.radians(sides.get('max', math.nan)),
        min_given='min' in given,
        max_given='max' in given,
    )


class HumanModelNode(Node):
    """Keeps the body of the selected subject in a robot_state_publisher."""

    def __init__(self):
        """Read the parameters and start to follow the session."""
        super().__init__('model')
        params = human_model.ParamListener(self).get_params()
        self.root = Path(params.data_root).expanduser()
        self.scaling = params.scaling
        self.proportions = params.proportions
        self.prefix = params.prefix
        # How each inertial sensor is strapped, by the frame that its driver gives.
        self.mounts = []
        for frame in filter(None, params.sensors):  # none is [''] in a file
            one = sensor.ParamListener(self, f'{frame}.').get_params()
            self.mounts.append(
                body_model.Mount(frame, one.segment, tuple(one.rpy), tuple(one.xyz))
            )
        # a wrong name, look or strapping ends the node at its start, with the reason
        body_model.check(self.mounts, self.prefix)
        method = builder.method(self.scaling)
        self.look = Look(params.look, method) if params.look else None

        self.subject = ''  # of the session, empty if none
        self.trial = ''  # the trial that the session records, empty if none
        self.session_heard = 0.0  # when the session spoke last [s]
        self.moving = False  # the supervisor lets a device move, in what it said last
        self.supervisor_heard = 0.0  # when the supervisor spoke last [s]
        self.shown = None  # what the description was made from: the subject and its file
        self.description = None  # the description that the publisher does not have yet
        self.message = 'starting'  # for /diagnostics
        self.level = DiagnosticStatus.WARN
        self.state = BodyState(tables=subject_file.tables())  # what the body is made from
        self.angles = {}  # by joint: the angle that was measured last [rad], and when [s]
        self.showed = -math.inf  # when the body was shown last [s]

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(SessionState, '/horus/session/state', self.on_session, latched)
        self.create_subscription(
            SupervisorState, '/horus/supervisor/state', self.on_supervisor, 20
        )
        self.publisher = self.create_client(SetParameters, f'{params.publisher}/set_parameters')
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.state_pub = self.create_publisher(BodyState, '~/state', latched)
        self.create_service(SetMeasurements, '~/set_measurements', self.set_measurements)
        self.create_service(SetJointLimits, '~/set_joint_limits', self.set_joint_limits)
        self.joints_pub = self.create_publisher(JointState, 'joint_states_shown', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_timer(CHECK, self.check)
        self.check()

    def on_session(self, msg):
        """Follow the subject of the session, and whether it records a trial."""
        self.trial = msg.trial
        self.session_heard = time.monotonic()
        if msg.subject != self.subject:
            self.subject = msg.subject
            self.check()

    def on_supervisor(self, msg):
        """Follow whether the supervisor lets a device move."""
        self.moving = bool(msg.may_move)
        self.supervisor_heard = time.monotonic()

    def busy(self):
        """Give the reason why the measurements cannot change now, or nothing.

        What a node said counts only while it still speaks: one that ended during a trial does not
        lock the measurements for ever.
        """
        now = time.monotonic()
        if self.trial and now - self.session_heard < SILENT:
            return 'a trial is recorded'
        if self.moving and now - self.supervisor_heard < SILENT:
            return 'a device may move'
        return ''

    def check(self):
        """Make the body again when the subject or its file changed, and say how it is."""
        folder = self.root / 'subjects' / self.subject if self.subject else None
        if folder is not None and folder.is_dir():
            with contextlib.suppress(OSError):  # /diagnostics says then that there is no file
                subject_file.write_template(
                    folder, self.proportions
                )  # a subject without one can fill it
        version = subject_file.version(folder) if folder is not None else ''
        if (self.subject, version) != self.shown:
            self.shown = (self.subject, version)
            self.build(folder if version else None)
        if self.description is not None:
            self.send()
        if time.monotonic() - self.showed > HOLD / 2:  # no angles come
            self.show(self.get_clock().now().to_msg())
        self.report()
        self.state.header.stamp = self.get_clock().now().to_msg()
        self.publish(self.state_pub, self.state)

    def build(self, folder):
        """Scale the body of a subject, or the one of the table when there is nothing to read."""
        table, measured, given, problem = self.proportions, {}, {}, ''
        try:
            if folder is not None:
                table, measured = subject_file.read(folder, self.proportions)
                given = subject_file.limits(folder)
            content = subject_file.table(table)
            normal = subject_file.normal_limits(content, table)
            body = builder.method(self.scaling).scale(measured, content)
            known = self.subject if folder is not None else 'no subject'
            if self.subject and folder is None:
                known = f'{self.subject} has no file'
            self.level = DiagnosticStatus.OK if folder is not None else DiagnosticStatus.WARN
            count = len(body.estimated)
            self.message = (
                f'{known}: {body.height:.2f} m, {body.mass:.1f} kg, {count} values from the table'
            )
        except ValueError as reason:
            problem = str(reason)
            given, normal = {}, {}  # nobody knows them: who keeps the limits reads the problem
            body = builder.build(None, self.proportions, self.scaling)
            self.level = DiagnosticStatus.WARN
            self.message = f'{self.subject}: {problem}. The body of the table is shown'
        self.get_logger().info(self.message)
        self.description = body_model.urdf(
            body, self.prefix, look=self.look, mounts=self.mounts, whose=self.shown
        )
        self.state.subject = self.subject
        self.state.proportions = table
        for name in MEASUREMENTS:
            setattr(self.state.measurements, name, float(measured.get(name) or 0.0))
        self.state.estimated = list(body.estimated)
        self.state.height = body.height
        self.state.mass = body.mass
        self.state.limits = [
            joined(joint, given.get(joint, {}), normal.get(joint, {}))
            for joint in skeleton.JOINTS
            if joint in given or joint in normal
        ]
        self.state.problem = problem

    def set_measurements(self, request, response):
        """Answer the service that writes the measurements of the selected subject."""
        values = {name: float(getattr(request.measurements, name)) for name in MEASUREMENTS}
        table = request.proportions or self.state.proportions or self.proportions

        def write(folder):
            if not all(math.isfinite(value) and value >= 0.0 for value in values.values()):
                raise ValueError('a measurement is a number that is not negative')
            # a body must come out of them, or the file stays as it is
            builder.method(self.scaling).scale(values, subject_file.table(table))
            subject_file.write(folder, table, values)

        return self.change(write, response)

    def set_joint_limits(self, request, response):
        """Answer the service that writes how far joints of the selected subject go."""

        def write(folder):
            changed = {}
            for one in request.limits:
                sides = (('min', one.min_given, one.min), ('max', one.max_given, one.max))
                changed[one.joint] = {
                    side: round(math.degrees(value), 3) for side, given, value in sides if given
                }
            subject_file.write_limits(folder, changed, self.proportions)

        return self.change(write, response)

    def change(self, write, response):
        """Change the file of the selected subject with `write(folder)`, or say why not."""
        folder = self.root / 'subjects' / self.subject
        if not self.subject:
            response.message = 'no subject is selected'
        elif self.busy():
            response.message = self.busy()
        elif not folder.is_dir():
            response.message = f"the subject '{self.subject}' has no folder"
        else:
            try:
                write(folder)
                self.check()
            except ValueError as problem:
                response.message = str(problem)
            except OSError as problem:
                response.message = f'the file of the subject cannot be written: {problem}'
        response.success = not response.message
        return response

    def send(self):
        """Hand the description to the robot_state_publisher, when that one is there."""
        if not self.publisher.service_is_ready():
            return
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=self.description)
        request = SetParameters.Request(
            parameters=[ParameterMsg(name='robot_description', value=value)]
        )
        self.publisher.call_async(request)
        self.description = None

    def on_joints(self, msg):
        """Remember the angles that were measured, and show the body with them."""
        now = time.monotonic()
        for joint, angle in zip(msg.name, msg.position, strict=False):
            if math.isfinite(angle):  # not a number: the sensor did not measure it
                self.angles[joint] = angle, now
        if now - self.showed >= SHOW:
            self.show(msg.header.stamp)

    def show(self, stamp):
        """Give every joint of the body to the publisher: one that is not measured is at zero.

        It is only for the picture: `joint_states` has what was measured, and nothing else.
        """
        now = self.showed = time.monotonic()
        never = 0.0, -math.inf
        measured = [self.angles.get(joint, never) for joint in skeleton.JOINTS]
        msg = JointState(name=skeleton.JOINTS)
        msg.header.stamp = stamp
        msg.position = [angle if now - when < HOLD else 0.0 for angle, when in measured]
        self.publish(self.joints_pub, msg)

    def report(self):
        """Say on /diagnostics which body is shown."""
        status = DiagnosticStatus(
            name=self.get_fully_qualified_name(), level=self.level, message=self.message
        )
        if self.description is not None:
            status.level = DiagnosticStatus.WARN
            status.message = 'the robot_state_publisher does not answer: the body is not shown'
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publish(self.diagnostics_pub, msg)

    def publish(self, publisher, msg):
        """Publish, and leave it out when the program was told to end meanwhile."""
        try:
            publisher.publish(msg)
        except RuntimeError:  # of rclpy: the context of the publisher is not valid
            if self.context.ok():
                raise


def main():
    """Run the node until it is told to end."""
    rclpy.init()
    try:
        executor = EventsExecutor()
        executor.add_node(HumanModelNode())
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
