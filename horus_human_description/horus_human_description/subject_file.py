"""The file of a subject, with the body measurements and what the subject uses, and the tables.

    <data_root>/subjects/<subject>/subject.yaml

The file names the table that is used for what was not measured, and has the measurements with the
names of human_msgs/Anthropometrics. A measurement that is 0 was not taken.

`joint_limits` says how far the joints of this subject go, in degrees as a goniometer reads them. A
joint or a side that is not there has the one of the table.

`uses` says what is made for this subject, by the names of the setup: for a sensor the settings
file of its driver, such as the one of the pair of insoles that fits, and for a device the
arguments of its description, such as the length of a link. Drivers read this only when they start,
so a setup is started for a subject.
"""

import contextlib
import math
import os
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
import yaml

from horus_human_description import skeleton
from horus_human_description.scaling import MEASUREMENTS

FILE = 'subject.yaml'
HEAD = """# The body of this subject. Fill in what was measured; 0 means not measured.
# With only the height and the mass the body is already complete: the rest is estimated from the
# table of proportions, and the other measurements replace what is estimated.

proportions: {proportions}    # table for what is not measured: male, female, or the path of a file

anthropometrics:
"""
LIMITS = """
# How far the joints of this subject go [degrees], as {right_knee_sagittal: {min: 0, max: 110}}. A
# joint or a side that is not here has the one of the table. Flexion is positive, at the ankle toes
# up. The safety controller of a device keeps its joints within them.
"""
SIDES = ('min', 'max')
USES = """
# What is made for this subject, by the names in the setup: the settings file of a sensor, the
# arguments of a device. They get it when the setup is started for this subject. For example:
#   insoles: config/insoles_42.yaml
#   my_exo: {thigh_length: 0.42}
"""
# What each measurement is, written next to it in the file.
MEANING = {
    'mass': '[kg]',
    'height': 'floor to the top of the head, without shoes [m]',
    'shoulder_height': 'floor to the tip of the shoulder [m]',
    'hip_height': 'floor to the outer hip bone [m]',
    'knee_height': 'floor to the outer side of the knee joint [m]',
    'ankle_height': 'floor to the outer ankle bone [m]',
    'shoulder_width': 'tip of the shoulder to tip of the shoulder [m]',
    'hip_width': 'between the two front hip bones [m]',
    'arm_span': 'fingertip to fingertip, arms out to the sides [m]',
    'elbow_span': 'elbow to elbow, arms out to the sides [m]',
    'wrist_span': 'wrist to wrist, arms out to the sides [m]',
    'foot_length': 'heel to the longest toe [m]',
    'foot_width': 'widest part of the foot [m]',
    'sole_thickness': 'height that the shoes add [m]',
}


def text(proportions, measurements, limits=None, used='uses: {}\n'):
    """Give the content of the file of a subject, with the meaning of every measurement.

    `limits` are those of limits(), and `used` is the part of the file that says what the subject
    uses, as text.
    """
    lines = []
    for name in MEASUREMENTS:
        value = round(float(measurements.get(name) or 0.0), 4)
        lines.append(f'  {name}: {value}'.ljust(24) + f'  # {MEANING[name]}')
    head = HEAD.format(proportions=proportions) + '\n'.join(lines) + '\n'
    given = 'joint_limits:' + ('\n' if limits else ' {}\n')
    for joint, sides in sorted((limits or {}).items()):
        numbers = ', '.join(f'{side}: {sides[side]:g}' for side in SIDES if side in sides)
        given += f'  {joint}: {{{numbers}}}\n'
    return head + LIMITS + given + USES + used


def tables():
    """Give the names of the tables of proportions that come with this package, sorted."""
    share = Path(get_package_share_directory('horus_human_description'))
    return sorted(file.stem for file in (share / 'config' / 'proportions').glob('*.yaml'))


def _wrong(given, example, name=''):
    """Say the first place where a table lacks what the example has; None when it has all."""
    if isinstance(example, dict):
        for part, below in example.items():
            if part in ('assumed', 'sources', 'joint_limits'):  # for people, or may be missing
                continue
            where = f'{name}.{part}'.lstrip('.')
            if not isinstance(given, dict) or part not in given:
                return f"has no '{where}'"
            wrong = _wrong(given[part], below, where)
            if wrong:
                return wrong
        return None
    if isinstance(example, list):
        numbers = given if isinstance(given, list) and len(given) == len(example) else [None]
    else:
        numbers = [given]
    for number in numbers:
        if isinstance(number, bool) or not isinstance(number, int | float):
            return f"has no number at '{name}'"
    return None


def table(name):
    """Load a table of proportions: one that comes with this package, or a file by its path.

    Raise ValueError when it is not one: it must have everything that the table `male` has.
    """
    share = Path(get_package_share_directory('horus_human_description'))
    own = share / 'config' / 'proportions'
    path = Path(name).expanduser()
    if not path.suffix:
        path = own / f'{name}.yaml'
    if not path.is_file():
        raise ValueError(f"there is no table of proportions '{name}'")
    try:
        content = yaml.safe_load(path.read_text())
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as problem:
        raise ValueError(f"the table '{name}' cannot be read: {problem}") from problem
    wrong = _wrong(content, yaml.safe_load((own / 'male.yaml').read_text()))
    if wrong:
        raise ValueError(f"the table '{name}' {wrong}")
    return content


def _joint_limits(content, joints, where):
    """Read limits of joints, {joint: {side: degrees}}, from rows with the two sides by name.

    Raise ValueError when a joint is not one of `joints`, or when its numbers cannot be limits.
    """
    if not isinstance(content, dict):
        raise ValueError(f'{where}: `joint_limits` must be joints with their limits')
    result = {}
    for joint, sides in content.items():
        name = f'{where}: the limit of {joint}'
        if joint not in joints:
            raise ValueError(f'{where}: the body has no joint {joint}')
        if not isinstance(sides, dict) or not set(sides) <= set(SIDES):
            raise ValueError(f'{name} must have min, max or both, as {{min: 0, max: 110}}')
        sides = {side: value for side, value in sides.items() if value is not None}
        for value in sides.values():
            number = isinstance(value, int | float) and not isinstance(value, bool)
            if not number or not abs(value) <= 180.0:
                raise ValueError(f'{name} must be numbers from -180 to 180 degrees')
        if sides.get('min', -math.inf) >= sides.get('max', math.inf):
            raise ValueError(f'{name} has a min that is not below its max')
        if sides:
            result[joint] = {side: float(value) for side, value in sides.items()}
    return result


def normal_limits(content, name):
    """Give how far each joint of a person goes, {joint: {side: degrees}}, from a table (table()).

    A table without limits gives none. Raise ValueError, with its name, when they are not valid.
    """
    rows = content.get('joint_limits') or {}
    parts = {f'{part}_{plane}' for part in skeleton.parts() for plane in skeleton.PLANES}
    where = f"the table '{name}'"
    if isinstance(rows, dict):
        rows = {
            joint: dict(zip(SIDES, row, strict=False)) if isinstance(row, list) else row
            for joint, row in rows.items()
        }
    both = _joint_limits(rows, parts, where)
    return {
        joint: both[part]
        for joint in skeleton.JOINTS
        if (part := joint.removeprefix('right_').removeprefix('left_')) in both
    }


def limits(folder):
    """Read how far joints of a subject go, as it was measured: {joint: {'min' or 'max': degrees}}.

    A subject without a file has none. Raise ValueError when the file is not valid.
    """
    path = Path(folder) / FILE
    if not path.is_file():
        return {}
    return _joint_limits(_content(path).get('joint_limits') or {}, skeleton.JOINTS, str(path))


def _replace(path, content):
    """Write a file in one step: beside it, and then renamed.

    Raise OSError when it cannot be written, on a full disk for example: what was there stays.
    """
    new = path.with_name(path.name + '.new')
    try:
        new.write_text(content)
        os.replace(new, path)
    except OSError:
        with contextlib.suppress(OSError):
            new.unlink()
        raise


def write_template(folder, proportions='male'):
    """Make the file of a new subject, with nothing measured yet. An existing file is kept."""
    path = Path(folder) / FILE
    if not path.exists():
        _replace(path, text(proportions, {}))
    return path


def write(folder, proportions, measurements):
    """Write the measurements of a subject in place of what it had. Its joint limits stay.

    What the subject uses was written by a person: that part stays as it is, with its comments.
    """
    path = Path(folder) / FILE
    _replace(path, text(proportions, measurements, limits(folder), _used(path)))
    return path


def write_limits(folder, changed, default='male'):
    """Write joint limits of a subject, {joint: {side: degrees}}: a joint without a side has none.

    The other joints and the measurements stay. Raise ValueError when they cannot be limits: the
    file stays as it was.
    """
    path = Path(folder) / FILE
    given = limits(folder) | _joint_limits(changed, skeleton.JOINTS, str(path))
    given = {joint: sides for joint, sides in given.items() if changed.get(joint, True)}
    _replace(path, text(*read(folder, default), given, _used(path)))
    return path


def _used(path):
    """Give the part of a file that says what the subject uses, as text."""
    if not path.is_file():
        return 'uses: {}\n'
    lines, part = path.read_text().splitlines(), []
    for line in lines:
        if re.match(r'uses\s*:', line) or (part and (not line.strip() or line[0] in ' \t#')):
            part.append(line)
        elif part:
            break
    given = _content(path).get('uses') or {}
    written = '\n'.join(part).rstrip() + '\n'
    try:
        same = (yaml.safe_load(written) or {}).get('uses') or {}
    except (yaml.YAMLError, AttributeError):
        same = None
    if given and same != given:  # it is written in a way that these lines do not have all of
        written = yaml.safe_dump({'uses': given}, sort_keys=False, allow_unicode=True)
    return written if given else 'uses: {}\n'


def _content(path):
    """Read the file of a subject. Raise ValueError when it is not one."""
    try:
        content = yaml.safe_load(path.read_text()) or {}
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as problem:
        raise ValueError(f'{path} cannot be read: {problem}') from problem
    if not isinstance(content, dict):
        raise ValueError(f'{path} cannot be read: it has no names with values')
    return content


def uses(folder):
    """Read what is made for a subject: {name in the setup: a settings file, or arguments}.

    A subject without a file uses nothing special. Raise ValueError when the file is not valid.
    """
    path = Path(folder) / FILE
    if not path.is_file():
        return {}
    given = _content(path).get('uses') or {}
    if not isinstance(given, dict):
        raise ValueError(f'{path}: `uses` must be names with their values')
    for name, value in given.items():
        if not (isinstance(value, str) and value) and not isinstance(value, dict):
            raise ValueError(
                f'{path}: uses.{name} must be the settings file of a sensor, or the arguments of '
                'a device, as {length: 0.4}'
            )
    return {str(name): value for name, value in given.items()}


def gets(own, used):
    """Say what each part of a setup gets: what is its own, with what a subject uses over it.

    `own` has the settings file of each sensor and the arguments of each device, by name, as the
    setup says them. A name that the setup does not have is left out: the subject takes part with
    other setups too. Raise ValueError when a sensor gets arguments, or a device a file.
    """
    result = {}
    for name, value in own.items():
        given = used.get(name)
        if given is None:
            result[name] = value
        elif isinstance(value, dict) != isinstance(given, dict):
            device = isinstance(value, dict)
            takes = 'device: it takes arguments' if device else 'sensor: it takes a file'
            raise ValueError(f'uses.{name}: {name} is a {takes}')
        else:
            result[name] = {**value, **given} if isinstance(value, dict) else given
    return result


def version(folder):
    """Say which version of its file a subject has: another text after each change, '' for none."""
    try:
        return str((folder / FILE).stat().st_mtime_ns)
    except OSError:
        return ''


def read(folder, default='male'):
    """Read the file of a subject: (name of the table, measurements).

    A subject without a file has nothing measured. Raise ValueError when the file is not valid.
    """
    path = Path(folder) / FILE
    if not path.is_file():
        return default, {}
    content = _content(path)
    try:
        given = content.get('anthropometrics') or {}
        unknown = sorted(set(given) - set(MEASUREMENTS))
        if unknown:
            raise ValueError(f'unknown measurements: {", ".join(unknown)}')
        return str(content.get('proportions') or default), {
            name: float(value or 0.0) for name, value in given.items()
        }
    except (AttributeError, TypeError) as problem:
        raise ValueError(f'{path} cannot be read: {problem}') from problem
