"""What HORUS must know about a device, and the package that is made of it.

    device = suggest(model.read('my_exo.urdf'))   # every answer that the description gives
    device.poses['bend'] = {'right_knee_sagittal': 1.0}
    package = Package(device, Path('src'))
    package.write()                               # src/my_exo

The answers stay in the package (`.setup_assistant.yaml`) with a mark for each file, so that it can
be made again with other answers, and a file that was changed by hand is not lost.
"""

from dataclasses import asdict, dataclass, field
import hashlib
import math
from pathlib import Path
import re
from xml.etree import ElementTree

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
import yaml

from horus_setup_assistant import device_model

ANSWERS = '.setup_assistant.yaml'
NAME = re.compile(r'[a-z][a-z0-9]*(_[a-z0-9]+)*')
COMMANDS = ('position', 'effort')
KEEP = 'keep'  # instead of a number: the last command of a behavior stays
ARRIVED = 0.1  # so close to its pose a joint has arrived [rad]
MOCK = 'mock_components/GenericSystem'  # of ros2_control: a device with no hardware
SAFE = 0.5  # of the velocity limit: the fastest that a pose is reached
PEAK = 1.875  # how much faster than its mean a smooth movement is in its middle


@dataclass
class Joint:
    """One joint with an actuator."""

    urdf: str  # its name in the description that was given
    stiffness: float | None = None  # in torque: how hard it goes to a position [Nm/rad]
    damping: float | None = None  # in torque: how hard it brakes [Nm s/rad]


@dataclass
class Device:
    """Everything that is asked."""

    name: str  # of the device and of its package
    model: str  # the file of its description, or <package>/<place> when that package has it
    title: str = ''  # what the operator reads
    author: str = 'todo'
    email: str = 'todo@todo.todo'
    license: str = 'TODO'
    arguments: dict = field(default_factory=dict)  # of the description
    command: str = 'position'  # what the driver takes
    on_idle: float | str = 0.0  # in torque: the command while no behavior moves it [Nm], or `keep`
    on_stop: float | str = 0.0  # in torque: the command after a stop [Nm], or `keep`
    driver: str = MOCK
    rate: int = 500  # of the control loop [Hz]
    joints: dict = field(default_factory=dict)  # with an actuator, by their names in HORUS
    poses: dict = field(default_factory=dict)  # by name: the angle of each joint [rad]

    @property
    def torque(self):
        """Whether its joints are commanded in torque."""
        return self.command == 'effort'


def suggest(described, name=''):
    """Fill in what a description says by itself. A joint without a clear name keeps its own."""
    name = name or re.sub(r'[^a-z0-9]+', '_', described.name.lower()).strip('_') or 'my_device'
    device = Device(name, _reference(described), title=name.replace('_', ' ').capitalize())
    taken = [joint.commands for joint in described.joints.values() if joint.commands]
    if taken and all('effort' in one and 'position' not in one for one in taken):
        device.command = 'effort'
    for joint in described.joints.values():
        if described.controlled and not joint.commands:
            continue  # it has no actuator
        called = device_model.suggest(joint)
        device.joints[joint.name if called in device.joints else called or joint.name] = Joint(
            joint.name
        )
    device.poses = {'home': {}}
    return device


def _reference(described):
    """Name a description by its package when it has one, by its path otherwise."""
    if described.package:
        return f'{described.package}/{described.place}'
    return str(described.path)


def find(reference, folder=None):
    """Give the file of a description: of a package, of the device itself, or a path."""
    path = Path(reference).expanduser()
    if folder and (folder / path).is_file():
        return folder / path
    if path.is_absolute() or path.is_file():
        return path
    package, _, place = reference.partition('/')
    try:
        return Path(get_package_share_directory(package)) / place
    except (PackageNotFoundError, ValueError) as error:
        raise ValueError(f'there is no file {reference}') from error


def load(path):
    """Read answers from a file. Raise ValueError with the reason when they are not answers."""
    try:
        said = yaml.safe_load(Path(path).read_text())
        said = dict(said.get('answers', said))
        said['joints'] = {name: Joint(**one) for name, one in said['joints'].items()}
        said['poses'] = {name: dict(pose or {}) for name, pose in said['poses'].items()}
        return Device(**said)
    except (OSError, yaml.YAMLError, AttributeError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f'{path} has no answers for a device: {error}') from error


def of_model(device, described):
    """Give the joints of the description by their names in HORUS. A copy has these already."""
    joints = described.joints
    return {name: joints.get(one.urdf) or joints.get(name) for name, one in device.joints.items()}


def problems(device, described):
    """Say everything that keeps HORUS from running this device."""
    found = []
    if not NAME.fullmatch(device.name):
        found.append(f"'{device.name}' is no name of a package: small letters, digits and _")
    if device.command not in COMMANDS:
        found.append(f"'{device.command}' is not position or effort")
    if not device.joints:
        found.append('it needs a joint with an actuator')
    if device.rate <= 0:
        found.append('the control loop needs a rate above zero')
    if 'home' not in device.poses:
        found.append('it needs a pose `home`')
    for what in (device.on_idle, device.on_stop):
        if device.torque and what != KEEP and type(what) not in (int, float):
            found.append(f"'{what}' is not a torque, or {KEEP}")
    limits = {}
    for name, joint in of_model(device, described).items():
        one = device.joints[name]
        if joint is None:
            found.append(f'the description has no joint {one.urdf} that moves')
            continue
        if not NAME.fullmatch(name):
            found.append(f"'{name}' is no name of a joint: small letters, digits and _")
        lacks = joint.lacks()
        if lacks:
            found.append(f'{one.urdf}: {lacks}')
        else:
            limits[name] = joint.limits
        if described.controlled and device.command not in joint.commands:
            found.append(f'{one.urdf} has no command interface {device.command} in ros2_control')
        if device.torque and not ((one.stiffness or 0.0) > 0.0 and (one.damping or 0.0) > 0.0):
            found.append(f'{name} needs a stiffness and a damping above zero')
    for title, pose in device.poses.items():
        if not NAME.fullmatch(title) or title == 'manual':
            found.append(f"'{title}' cannot be the name of a pose")
        for name, angle in pose.items():
            if name not in device.joints:
                found.append(f'the pose {title} moves {name}, which has no actuator')
            elif name in limits and not limits[name]['lower'] <= angle <= limits[name]['upper']:
                low, high = limits[name]['lower'], limits[name]['upper']
                found.append(f'the pose {title} is outside the range of {name}: {low} to {high}')
    return found


def angles(device, described, pose):
    """Give the angle of every joint in a pose: zero, or the closest to it, where none is said."""
    result = {}
    for name, joint in of_model(device, described).items():
        nearest = min(max(0.0, joint.limits['lower']), joint.limits['upper'])
        result[name] = float(device.poses[pose].get(name, nearest))
    return result


def duration(device, described, pose):
    """Give the time to reach a pose from anywhere at half the speed of the joints [s]."""
    needed = 2.0
    for name, joint in of_model(device, described).items():
        angle, limits = angles(device, described, pose)[name], joint.limits
        far = max(limits['upper'] - angle, angle - limits['lower'])
        needed = max(needed, PEAK * far / (SAFE * limits['velocity']))
    return math.ceil(needed * 2.0) / 2.0


# -- The files ----------------------------------------------------------------------------------


def _list(names, indent):
    return '\n'.join(f'{" " * indent}- {name}' for name in names)


def _title(pose):
    """Name the protocol of a pose, as Home."""
    return ''.join(word.capitalize() for word in pose.split('_'))


def _escape(text):
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def _yaml(value):
    """Write a value on one line, as YAML reads it."""
    text = yaml.safe_dump(
        value, default_flow_style=True, width=10**6, allow_unicode=True, sort_keys=False
    )
    return text.removesuffix('...\n').strip()


def _copied(device, described):
    """Say whether the package gets a copy: a joint has another name, or no package has it."""
    renamed = any(one.urdf != name for name, one in device.joints.items())
    return renamed or described.package in ('', device.name)


def _described(device, described):
    """Write the description: the links and joints of the model, and the ros2_control part."""
    if _copied(device, described):
        source = f'{device.name}_model.urdf'
    else:
        source = f'$(find {described.package})/{described.place}'
    lines = [
        '<?xml version="1.0"?>',
        f'<robot name="{device.name}" xmlns:xacro="http://www.ros.org/wiki/xacro">',
        '',
        '  <!-- The links and the joints. -->',
        f'  <xacro:include filename="{source}"/>',
    ]
    if not described.controlled:
        lines += [
            '',
            '  <!-- The driver, and what it gives and takes for each joint. -->',
            f'  <ros2_control name="{device.name}" type="system">',
            '    <hardware>',
            f'      <plugin>{_escape(device.driver)}</plugin>',
        ]
        if device.driver == MOCK:
            lines.append('      <param name="calculate_dynamics">true</param>')
        lines.append('    </hardware>')
        home = angles(device, described, 'home')
        for name in device.joints:
            lines += [
                f'    <joint name="{name}">',
                f'      <command_interface name="{device.command}"/>',
                '      <state_interface name="position">'
                f'<param name="initial_value">{home[name]}</param></state_interface>',
                '      <state_interface name="velocity"/>',
                '      <state_interface name="effort"/>',
                '    </joint>',
            ]
        lines.append('  </ros2_control>')
    return '\n'.join([*lines, '', '</robot>', ''])


def _controllers(device):
    commands = [f'{name}/{device.command}' for name in device.joints]
    if device.torque:
        rows = [
            f'    {one}: {{on_idle: {device.on_idle}, on_stop: {device.on_stop}}}'
            for one in commands
        ]
        stop = '`on_idle` and `on_stop` are its torque then [Nm]: at 0.0 a raised leg falls'
    else:
        rows = [f'    {one}: {{on_stop: keep}}' for one in commands]
        stop = '`on_stop: keep`: it keeps its position'
    result = f"""\
/**/controller_manager:
  ros__parameters:
    update_rate: {device.rate}    # of the control loop [Hz]
    # The safety controller applies the limits. This one would switch it off at a limit instead.
    enforce_command_limits: false
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

# The only controller that commands the device. The range, the speed and the torque of each joint
# are those of the description. After a stop, and while no behavior moves a joint:
# {stop}. See horus_control.
/**/safety_controller:
  ros__parameters:
    type: horus_control/SafetyController
    commands:
{_list(commands, 6)}
""" + '\n'.join([*rows, ''])
    if not device.torque:
        return result
    gains = '\n'.join(
        f'      safety_controller/{name}: '
        f'{{p: {float(one.stiffness)}, d: {float(one.damping)}, antiwindup_strategy: none}}'
        for name, one in device.joints.items()
    )
    return f"""{result}
# Brings each joint to the position of a behavior. The behaviors switch it on.
/**/pid_controller:
  ros__parameters:
    type: pid_controller/PidController
    fallback_controllers: [safety_controller]    # when it fails, this one still has the device
    dof_names:                        # where its torques go
{_list([f'safety_controller/{name}' for name in device.joints], 6)}
    reference_and_state_dof_names:    # what a behavior gives, and what it reads
{_list(device.joints, 6)}
    command_interface: effort
    reference_and_state_interfaces: [position]
    gains:
{gains}
"""


def _behaviors(device, described):
    names = ', '.join([*device.poses, 'manual'])
    lines = ['/**/generator_server:', '  ros__parameters:', f'    behaviors: [{names}]']
    if device.torque:
        lines += [
            '    controllers: [pid_controller]    # that a behavior needs',
            '    output: pid_controller           # the one that takes its positions',
        ]
    for pose in device.poses:
        lines += [
            '',
            f'    {pose}:',
            '      generator: horus_generators/Waypoints',
            f'      times: [{duration(device, described, pose)}]    # from the start [s]',
            f'      arrive_tolerance: {ARRIVED}    # it fails when it does not arrive [rad]',
            '      commands:',
            _list([f'{name}/position' for name in device.joints], 8),
            *(
                f'      {name}/position: {{points: [{angle}]}}'
                for name, angle in angles(device, described, pose).items()
            ),
        ]
    lines += [
        '',
        '    manual:    # every joint by hand, until it is cancelled',
        '      generator: horus_generators/Manual',
        '      commands:',
        _list([f'{name}/position' for name in device.joints], 8),
        '',
    ]
    return '\n'.join(lines)


def _tree(device):
    lines = [
        '<?xml version="1.0"?>',
        '<!-- The protocols: each is a list of steps (see horus_bt). -->',
        '<root BTCPP_format="4">',
    ]
    for pose in [*device.poses, 'manual']:
        lines += [
            '',
            f'  <BehaviorTree ID="{_title(pose)}">',
            f'    <ExecuteBehavior behavior="{pose}"/>',
            '  </BehaviorTree>',
        ]
    return '\n'.join([*lines, '', '</root>', ''])


def _setup(device, described):
    parts = {'package': device.name}
    if device.arguments and not _copied(device, described):  # a copy is made with them
        parts['arguments'] = device.arguments
    if device.torque:
        parts['load'] = ['pid_controller']
    given = '\n'.join(f'    {name}: {_yaml(value)}' for name, value in parts.items())
    start = _list([_title(pose) for pose in [*device.poses, 'manual']], 4)
    what = f'{len(device.joints)} joints in {"torque" if device.torque else "position"}.'
    return f"""\
title: {_yaml(device.title or device.name)}
description: {_yaml(what)}

devices:
  {device.name}:
{given}
    power_at_start: false    # connected, but the operator switches the actuators on
    off_after_stop: never    # or a time [s]: so long after a stop the actuators go off

# What the person wears: each driver with its own settings file (see horus_bringup).
# sensors:
#   emg: {{package: my_emg_driver, executable: driver, config: config/emg.yaml}}

human: [model]    # the nodes about the person. With sensors also emg, imus, joint_angles

protocols:
  files: [trees/{device.name}.xml]
  start:
{start}
"""


def _cmake(device):
    return f"""\
cmake_minimum_required(VERSION 3.16)
project({device.name})

find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf config setups trees DESTINATION share/${{PROJECT_NAME}})
ament_index_register_resource(horus_setups)
ament_package()
"""


def _manifest(device, described):
    needs = {'horus_bringup'}
    needs |= described.needs - {device.name} if _copied(device, described) else {described.package}
    if not described.controlled:
        needs.add('hardware_interface' if device.driver == MOCK else device.driver.split('/')[0])
    if device.torque:
        needs.add('pid_controller')
    lines = '\n'.join(f'  <exec_depend>{name}</exec_depend>' for name in sorted(needs))
    author, email = _escape(device.author), _escape(device.email).replace('"', '&quot;')
    return f"""\
<?xml version="1.0"?>
<package format="3">
  <name>{device.name}</name>
  <version>0.0.1</version>
  <description>{_escape(device.title or device.name)}, for HORUS.</description>
  <maintainer email="{email}">{author}</maintainer>
  <license>{_escape(device.license)}</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
{lines}

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""


def files(device, described):
    """Make the text of every file of the package, by its place in it."""
    wrong = problems(device, described)
    if wrong:
        raise ValueError('\n'.join(wrong))
    result = {
        'CMakeLists.txt': _cmake(device),
        'package.xml': _manifest(device, described),
        f'urdf/{device.name}.urdf.xacro': _described(device, described),
        'config/controllers.yaml': _controllers(device),
        'config/behaviors.yaml': _behaviors(device, described),
        f'trees/{device.name}.xml': _tree(device),
        f'setups/{device.name}.yaml': _setup(device, described),
    }
    if _copied(device, described):
        names = {one.urdf: name for name, one in device.joints.items()}
        result[f'urdf/{device.name}_model.urdf'] = device_model.text(described, names)
    return result


def _mark(text):
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def _same(place, one, other):
    """Whether two texts of a file say the same. How a description is written does not count."""
    if one == other or not place.endswith('.urdf'):
        return one == other
    try:
        return ElementTree.canonicalize(one, strip_text=True) == ElementTree.canonicalize(
            other, strip_text=True
        )
    except ElementTree.ParseError:
        return False


MINE = ('by hand', 'behind')  # the states of a file that is not made again


class Package:
    """The folder of the package: what is in it now, and what the answers make of it."""

    def __init__(self, device, described, into):
        """Compare the files of the answers with those in <into>/<name>."""
        self.device, self.described = device, described
        self.folder = Path(into) / device.name
        self.files = files(device, described)
        try:
            self.marks = yaml.safe_load((self.folder / ANSWERS).read_text())['files']
        except (OSError, yaml.YAMLError, KeyError, TypeError):
            self.marks = {}

    def state(self, place):
        """Say of a file whether it is `new`, the `same`, `changed`, or was changed `by hand`.

        It is `behind` when it was changed by hand and the answers now say something else than
        when it was written: it stays, and does not fit them.
        """
        path = self.folder / place
        if not path.exists():
            return 'new'
        there = path.read_text()
        if _same(place, there, self.files[place]):
            return 'same'
        if self.marks.get(place) == _mark(there):
            return 'changed'
        return 'by hand' if self.marks.get(place) == _mark(self.files[place]) else 'behind'

    def write(self, overwrite=False):
        """Write the files, but for those changed by hand, and give the places of these."""
        kept = [] if overwrite else [one for one in self.files if self.state(one) in MINE]
        for place, text in self.files.items():
            if place not in kept:
                (self.folder / place).parent.mkdir(parents=True, exist_ok=True)
                (self.folder / place).write_text(text)
        answers = asdict(self.device)
        if _copied(self.device, self.described):  # a path of this computer says nothing elsewhere
            answers['model'] = f'urdf/{self.device.name}_model.urdf'
        # a file that was kept has the mark of what was last written, so it stays by hand
        marks = {place: self.marks.get(place, '') for place in kept}
        marks |= {place: _mark(text) for place, text in self.files.items() if place not in kept}
        head = '# The answers of `horus new`. Run it on this folder to change them.\n'
        said = yaml.safe_dump({'answers': answers, 'files': marks}, sort_keys=False)
        (self.folder / ANSWERS).write_text(head + said)
        return kept
