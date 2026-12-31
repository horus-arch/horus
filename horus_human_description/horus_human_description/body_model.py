"""The body of a person as a robot description (URDF), and where its joints are in a pose.

Each segment is a link. A joint of the body is three hinges, one per plane, with two links without
size in between. The links are named `<prefix><segment>`, so that the frames of the person do not
collide with those of a device. A link `<prefix>floor` is fixed under the pelvis, where the floor
is when the person stands.

An inertial sensor worn on the body is a link too, fixed on its segment, named by the frame
that its driver gives: its strapping (Mount) is written by the operator, and the calibration of
the sensors reads it from the frames.

A segment is drawn with a simple shape between its first joint and its far end: a round bar for a
limb, a ball for the head, a block for the trunk, a hand and a foot. The lengths are those of the
body. The widths are shares of those lengths that make it look like a person: they are for the
eye, they are not measurements, and nothing is calculated from them. A look (body_look.py) draws it
with meshes instead.
"""

import math
import re
from typing import NamedTuple
from xml.sax.saxutils import quoteattr

from horus_human_description import skeleton

LIMIT = math.pi  # every hinge may turn this far both ways [rad]
EFFORT = 'effort="0" velocity="0"'  # a hinge of the body is not driven
# How each kind of segment is drawn. A limb is a round bar: its radius, as a share of its length.
BAR = {
    'upper_leg': 0.19,
    'lower_leg': 0.13,
    'upper_arm': 0.14,
    'forearm': 0.12,
    'neck': 0.37,
    'shoulder': 0.33,
}
# A part of the trunk is a block: its width, as a share of the distance between the two shoulder
# joints, and its depth, as a share of that width.
BLOCK = {
    'pelvis': (0.90, 0.60),
    'l5': (0.76, 0.62),
    'l3': (0.72, 0.62),
    't12': (0.76, 0.66),
    't8': (0.82, 0.66),
}
HEAD = 0.72  # radius of the ball that is the head, as a share of the length of the head
HAND = (0.45, 0.16)  # width and thickness of a hand, as shares of its length
FOOT = 0.65  # width of a foot and of its toes, as a share of the length from the ankle to the toes
HEEL = 0.35  # how far the heel is behind the ankle, as the same share
TOES = 0.5  # height of the toes, as a share of the height of the ankle
SEAT = 0.03  # the block of the pelvis goes this far below the hip joints [m]


class Mount(NamedTuple):
    """How an inertial sensor is strapped on a segment."""

    frame: str  # that its driver gives, e.g. imus_right_upper_leg
    segment: str  # e.g. right_upper_leg
    rpy: tuple = (0.0, 0.0, 0.0)  # how its axes are turned on the segment, as in a URDF [rad]
    xyz: tuple = (0.0, 0.0, 0.0)  # where it is on the segment, from the frame of the segment [m]


def check(mounts, prefix='human_'):
    """Raise ValueError with the reason when a strapping cannot be a link of the body."""
    known = skeleton.segments()
    frames = set()
    for mount in mounts:
        if not mount.frame or mount.frame in frames:
            raise ValueError(f'the frame of a sensor is empty or twice: {mount.frame!r}')
        frames.add(mount.frame)
        if mount.frame.startswith(prefix):
            raise ValueError(f'the frame {mount.frame} begins as the frames of the body, {prefix}')
        if mount.segment not in known:
            raise ValueError(f'{mount.frame} is on {mount.segment!r}, which is no segment')
        if len(mount.rpy) != 3 or len(mount.xyz) != 3:
            raise ValueError(f'{mount.frame} needs three numbers in rpy and in xyz')


def whose(description):
    """Give the subject of a robot description and the version of its file, None if it has none."""
    found = re.search('<horus_body subject="([^"]*)" version="([^"]*)"/>', description)
    return found.groups() if found else None


def urdf(body, prefix='human_', name='human', look=None, mounts=(), whose=None):
    """Give the robot description of a body, as text: drawn with simple shapes, or with a look.

    Each strapping of a sensor (Mount) adds its link, fixed on its segment. `whose` is the subject
    and the version of its file (subject.version): `whose()` finds them again in the text.
    """
    lines = ['<?xml version="1.0"?>', f'<robot name={quoteattr(name)}>']
    if whose is not None:
        lines.append(f'  <horus_body subject="{whose[0]}" version="{whose[1]}"/>')
    lines.append('  <material name="body"><color rgba="0.80 0.78 0.75 1"/></material>')
    for segment in body.segments.values():
        link = prefix + segment.name
        if segment.parent is not None:
            parent = prefix + segment.parent
            for index, plane in enumerate(skeleton.PLANES):
                joint = f'{segment.joint}_{plane}'
                child = link if index == 2 else f'{prefix}{joint}'
                origin = segment.origin if index == 0 else (0.0, 0.0, 0.0)
                lines += [
                    f'  <joint name="{joint}" type="revolute">',
                    f'    <parent link="{parent}"/>',
                    f'    <child link="{child}"/>',
                    f'    <origin xyz="{numbers(origin)}"/>',
                    f'    <axis xyz="{numbers(skeleton.axis(segment.joint, plane))}"/>',
                    f'    <limit lower="{-LIMIT:.4f}" upper="{LIMIT:.4f}" {EFFORT}/>',
                    '  </joint>',
                ]
                if index < 2:
                    lines.append(f'  <link name="{child}"/>')
                parent = child
        lines += [
            f'  <link name="{link}">',
            '    <inertial>',
            f'      <origin xyz="{numbers(segment.com)}"/>',
            f'      <mass value="{segment.mass:.5f}"/>',
            '      <inertia ixx="{:.6f}" iyy="{:.6f}" izz="{:.6f}" {}/>'.format(
                *segment.inertia, 'ixy="0" ixz="0" iyz="0"'
            ),
            '    </inertial>',
        ]
        drawn = shape(body, segment) if look is None else look.shape(body, segment)
        if drawn:
            lines += ['    <visual>', *drawn, '      <material name="body"/>', '    </visual>']
        lines.append('  </link>')
    # Where the floor is under the standing body: who places the body reads it from here.
    pelvis = prefix + next(iter(body.segments))
    lines += [
        f'  <link name="{prefix}floor"/>',
        f'  <joint name="{prefix}floor" type="fixed">',
        f'    <parent link="{pelvis}"/>',
        f'    <child link="{prefix}floor"/>',
        f'    <origin xyz="{numbers((0.0, 0.0, -body.pelvis_height))}"/>',
        '  </joint>',
    ]
    for mount in mounts:
        lines += [
            f'  <link name="{mount.frame}"/>',
            f'  <joint name="{mount.frame}" type="fixed">',
            f'    <parent link="{prefix}{mount.segment}"/>',
            f'    <child link="{mount.frame}"/>',
            f'    <origin xyz="{numbers(mount.xyz)}" rpy="{numbers(mount.rpy)}"/>',
            '  </joint>',
        ]
    lines.append('</robot>')
    return '\n'.join(lines) + '\n'


def numbers(values):
    """Write a few numbers as text for a robot description."""
    return ' '.join(f'{value + 0.0:.5f}' for value in values)  # + 0.0: no "-0.00000"


def shape(body, segment):
    """Give the lines that draw a segment: where its shape is in the link, and the shape."""
    kind = skeleton.segments()[segment.name][2]
    end = segment.end
    length = math.sqrt(sum(value * value for value in end))
    middle = tuple(0.5 * value for value in end)
    if kind in BAR:
        # A round bar of a robot description lies along z: turn it to where the segment points.
        roll = -math.asin(max(-1.0, min(1.0, end[1] / length)))
        pitch = math.atan2(end[0], end[2])
        return [
            f'      <origin xyz="{numbers(middle)}" rpy="{numbers((roll, pitch, 0.0))}"/>',
            f'      <geometry><cylinder radius="{BAR[kind] * length:.5f}" length="{length:.5f}"/>'
            '</geometry>',
        ]
    if kind == 'head':
        # The top of the ball is the top of the head, so that the body is as tall as the person.
        center = tuple((1.0 - HEAD) * value for value in end)
        return [
            f'      <origin xyz="{numbers(center)}"/>',
            f'      <geometry><sphere radius="{HEAD * length:.5f}"/></geometry>',
        ]
    if kind in BLOCK:
        share, deep = BLOCK[kind]
        width = share * shoulders(body)
        low = min(0.0, end[2])
        if kind == 'pelvis':  # the hips are in it: it goes on below its own joint
            for other in body.segments.values():
                if other.parent == 'pelvis':
                    low = min(low, other.origin[2] - SEAT)
        high = max(0.0, end[2])
        size = (deep * width, width, high - low)
        return [
            f'      <origin xyz="{numbers((0.0, 0.0, 0.5 * (low + high)))}"/>',
            f'      <geometry><box size="{numbers(size)}"/></geometry>',
        ]
    if kind == 'hand':
        size = (HAND[0] * length, HAND[1] * length, length)
        return [
            f'      <origin xyz="{numbers(middle)}"/>',
            f'      <geometry><box size="{numbers(size)}"/></geometry>',
        ]
    # A foot, from the heel to where the toes begin, and the toes: both lie on the floor.
    foot = segment if kind == 'foot' else body.segments[segment.parent]
    reach = abs(foot.end[0])
    standing = place(body)
    ankle = standing[foot.name][0][2]  # above the floor [m]
    floor = -standing[segment.name][0][2]  # in the axes of this segment [m]
    if kind == 'foot':
        back = -HEEL * reach
        size = (reach - back, FOOT * reach, ankle)
        center = (0.5 * (reach + back), 0.0, floor + 0.5 * ankle)
    else:
        size = (abs(end[0]), FOOT * reach, TOES * ankle)
        center = (0.5 * end[0], 0.0, floor + 0.5 * TOES * ankle)
    return [
        f'      <origin xyz="{numbers(center)}"/>',
        f'      <geometry><box size="{numbers(size)}"/></geometry>',
    ]


def shoulders(body):
    """Give the distance between the two shoulder joints of a body [m]."""
    reach = [
        abs(segment.origin[1] + segment.end[1])
        for name, segment in body.segments.items()
        if skeleton.segments()[name][2] == 'shoulder'
    ]
    return 2.0 * max(reach)


def place(body, angles=None):
    """Give where each segment is, standing on the floor: {name: (first joint, far end)} [m].

    `angles` are joint angles by name, such as {'right_knee_sagittal': 0.5}; a joint that is not
    named is at zero. The points are in the axes of a body that stands at the origin and looks
    along x: x to the front, y to the left, z up from the floor.
    """
    angles = angles or {}
    frames = {}  # by segment: its rotation (three rows) and the place of its first joint
    placed = {}
    for segment in body.segments.values():
        if segment.parent is None:
            rotation, origin = IDENTITY, (0.0, 0.0, body.pelvis_height)
        else:
            rotation, start = frames[segment.parent]
            origin = add(start, turn(rotation, segment.origin))
            for plane in skeleton.PLANES:
                angle = angles.get(f'{segment.joint}_{plane}', 0.0)
                rotation = product(rotation, about(skeleton.axis(segment.joint, plane), angle))
        frames[segment.name] = (rotation, origin)
        placed[segment.name] = (origin, add(origin, turn(rotation, segment.end)))
    return placed


IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def about(axis, angle):
    """Give the rotation by an angle [rad] about an axis of length one, as three rows."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def product(a, b):
    """Give the rotation that does b first, and then a."""
    return tuple(
        tuple(sum(a[row][k] * b[k][column] for k in range(3)) for column in range(3))
        for row in range(3)
    )


def turn(rotation, point):
    """Rotate a point."""
    return tuple(sum(rotation[row][k] * point[k] for k in range(3)) for row in range(3))


def add(a, b):
    """Add two points."""
    return tuple(x + y for x, y in zip(a, b, strict=True))
