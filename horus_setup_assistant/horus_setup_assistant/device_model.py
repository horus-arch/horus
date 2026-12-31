"""The URDF of a device: which joints move, how they are limited, and how HORUS would call them."""

from dataclasses import dataclass, field
from pathlib import Path
import re
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
import numpy as np
import xacro

from horus_human_description import skeleton

MOVING = ('revolute', 'prismatic', 'continuous')
LIMITS = ('lower', 'upper', 'velocity', 'effort')
WORDS = {  # what people write in the name of a joint
    'right': 'right r',
    'left': 'left l',
    'sagittal': 'sagittal flexion extension flex ext fe pitch',
    'frontal': 'frontal abduction adduction add aa roll',
    'transverse': 'transverse rotation rot ie yaw',
}
PARTS = [joint for _, joint, _ in skeleton.LIMB.values()]


@dataclass
class Joint:
    """One joint that moves."""

    name: str  # in the URDF
    limits: dict  # lower, upper [rad], velocity [rad/s], effort [Nm]; without the ones not given
    axis: np.ndarray  # about which it turns, in the axes of the root link when every joint is 0
    commands: list = field(default_factory=list)  # that its ros2_control part has

    def lacks(self):
        """Say what the safety controller misses, or nothing."""
        missing = [one for one in LIMITS if one not in self.limits]
        if missing:
            return f'its <limit> has no {", ".join(missing)}'
        if self.limits['lower'] >= self.limits['upper']:
            return 'its lower limit is not below the upper one'
        if min(self.limits['velocity'], self.limits['effort']) <= 0.0:
            return 'its largest velocity and effort must be above zero'
        return ''


@dataclass
class Model:
    """The description of a device, as xacro gives it."""

    path: Path
    name: str
    joints: dict  # that move, by name
    controlled: bool  # it has its ros2_control part
    package: str  # whose share folder has the file, empty when it is in none
    place: str  # in that folder
    needs: set  # the packages that have its meshes
    loose: list  # meshes that are in no installed package
    root: ElementTree.Element


def _numbers(element, name, default):
    return np.array([float(one) for one in (element.get(name) or default).split()])


def _turn(rpy):
    """Give the rotation of fixed axes that `rpy` of a URDF means."""
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _home(path):
    """Find the installed package that has a file: its name, and the place of the file in it."""
    for folder in path.parents:
        if (folder / 'package.xml').is_file():
            name = ElementTree.parse(folder / 'package.xml').getroot().findtext('name', '')
            place = path.relative_to(folder)
            try:
                if (Path(get_package_share_directory(name)) / place).is_file():
                    return name, str(place)
            except (PackageNotFoundError, ValueError):
                pass
            break
    return '', ''


def _meshes(root):
    """Name each mesh by its package. Give the packages, and the meshes that no package has."""
    needs, loose = set(), set()
    for mesh in root.iter('mesh'):
        file = mesh.get('filename', '')
        if not file.startswith('package://'):  # a xacro file often has file://$(find ...)/...
            package, place = _home(Path(file.removeprefix('file://')))
            if not package:
                loose.add(file)
                continue
            file = f'package://{package}/{place}'
            mesh.set('filename', file)
        needs.add(file.removeprefix('package://').split('/')[0])
    return needs, sorted(loose)


def read(path, arguments=None):
    """Read a URDF or a xacro file. Raise ValueError with the reason when it is not one."""
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f'there is no file {path}')
    try:
        given = {name: str(value) for name, value in (arguments or {}).items()}
        root = ElementTree.fromstring(xacro.process_file(str(path), mappings=given).toxml())
    except Exception as error:  # xacro raises many kinds
        raise ValueError(f'{path} cannot be read: {error}') from error
    if root.tag != 'robot':
        raise ValueError(f'{path} is not a URDF: it has no <robot>')
    above = {}  # link: the joint that it hangs on
    for joint in root.findall('joint'):
        child = joint.find('child')
        if joint.find('parent') is None or child is None:
            raise ValueError(f'{path}: the joint {joint.get("name")} needs a parent and a child')
        above[child.get('link')] = joint

    def turned(joint):
        """Give the rotation of the frame of a joint in the root link."""
        result = np.eye(3)
        for _ in above:  # no longer than the chain can be, also when it is a loop
            if joint is None:
                break
            origin = joint.find('origin')
            if origin is not None:
                result = _turn(_numbers(origin, 'rpy', '0 0 0')) @ result
            joint = above.get(joint.find('parent').get('link'))
        return result

    commands = {
        joint.get('name'): [one.get('name') for one in joint.findall('command_interface')]
        for joint in root.findall('ros2_control/joint')
    }
    joints = {}
    for joint in root.findall('joint'):
        if joint.get('type') not in MOVING or joint.find('mimic') is not None:
            continue
        limit, axis = joint.find('limit'), joint.find('axis')
        given = {} if limit is None else {one: limit.get(one) for one in LIMITS}
        if joint.get('type') == 'continuous':  # it has no range, whatever is written
            given = {**given, 'lower': None, 'upper': None}
        along = np.array([1.0, 0.0, 0.0]) if axis is None else _numbers(axis, 'xyz', '1 0 0')
        joints[joint.get('name')] = Joint(
            joint.get('name'),
            {name: float(value) for name, value in given.items() if value is not None},
            turned(joint) @ along / (np.linalg.norm(along) or 1.0),
            commands.get(joint.get('name'), []),
        )
    if not joints:
        raise ValueError(f'{path} has no joint that moves')
    needs, loose = _meshes(root)
    package, place = _home(path)
    controlled = root.find('ros2_control') is not None
    name = root.get('name', '')
    return Model(path, name, joints, controlled, package, place, needs, loose, root)


def suggest(joint):
    """Give the name that HORUS has for a joint, by its words and its axis, or nothing."""
    words = re.sub(r'([a-z0-9])([A-Z])', r'\1_\2', joint.name).lower()
    words = re.split(r'[^a-z0-9]+', words)

    def said(names):
        return [name for name in names if set(WORDS.get(name, name).split()) & set(words)]

    side, part, plane = said(skeleton.SIDES), said(PARTS), said(skeleton.PLANES)
    if len(side) != 1 or len(part) != 1:
        return ''
    if not plane:  # x to the front, y to the left, z up
        plane = [('frontal', 'sagittal', 'transverse')[int(np.argmax(np.abs(joint.axis)))]]
    return f'{side[0]}_{part[0]}_{plane[0]}'


def remark(joint, name):
    """Say what is unusual about calling a joint so, or nothing."""
    part, _, plane = name.rpartition('_')
    body = {one[1] for one in skeleton.segments().values()}
    if part not in body or plane not in skeleton.PLANES:
        return (
            f'{name} is no joint of the person (<side>_<joint>_<plane>, such as '
            'right_knee_sagittal): it is never compared with one'
        )
    along = float(np.dot(joint.axis, skeleton.axis(part, plane)))
    if along < -0.7:
        return (
            f'{name} turns the other way: HORUS counts flexion, abduction and internal rotation '
            'as positive. Turn its <axis> and its limits around'
        )
    if along < 0.7:
        return f'{name} does not turn in the {plane} plane, if x is the front and z is up'
    return ''


def text(model, names):
    """Write the description again, with other names for its joints."""
    root = ElementTree.fromstring(ElementTree.tostring(model.root))
    for joint in root.iter('joint'):
        joint.set('name', names.get(joint.get('name'), joint.get('name', '')))
    for mimic in root.iter('mimic'):
        mimic.set('joint', names.get(mimic.get('joint'), mimic.get('joint', '')))
    ElementTree.indent(root)
    return '<?xml version="1.0"?>\n' + ElementTree.tostring(root, encoding='unicode') + '\n'
