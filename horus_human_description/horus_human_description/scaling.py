"""The body of one person as numbers: where each joint is, and the mass of each segment.

A scaling method turns the measurements of a subject and a table of proportions into a `Body`. The
method can be replaced: a node loads the class that its settings name. `Proportional` is the first
one. It uses a measurement when the subject has it, and the table for everything else.
"""

from dataclasses import dataclass, field
import math

from horus_human_description import skeleton

# The measurements of a subject: the fields of human_msgs/Anthropometrics. 0 is not measured.
MEASUREMENTS = (
    'mass',
    'height',
    'shoulder_height',
    'hip_height',
    'knee_height',
    'ankle_height',
    'shoulder_width',
    'hip_width',
    'arm_span',
    'elbow_span',
    'wrist_span',
    'foot_length',
    'foot_width',
    'sole_thickness',
)


@dataclass
class Segment:
    """One segment of a body, in its own axes: x to the front, y to the left, z up."""

    name: str
    parent: str | None  # the segment it hangs on, none for the pelvis
    joint: str | None  # the joint to the parent, without the plane
    origin: tuple  # where its first joint is, in the axes of the parent [m]
    end: tuple  # from its first joint to its far end [m]
    mass: float  # [kg]
    com: tuple  # its center of mass, from its first joint [m]
    inertia: tuple  # about its center of mass, about x, y and z [kg m^2]


@dataclass
class Body:
    """The body of one person."""

    height: float  # floor to the top of the head, without shoes [m]
    mass: float  # [kg]
    pelvis_height: float  # floor to the pelvis origin, standing, with the shoes that are worn [m]
    segments: dict = field(default_factory=dict)  # by name, a parent before its children
    estimated: list = field(default_factory=list)  # what was not measured and came from the table


class Scaling:
    """Base of every scaling method."""

    def scale(self, measurements, table):
        """Give the body of a subject.

        `measurements` has the fields of human_msgs/Anthropometrics, 0 or missing when not
        measured. `table` is a file of proportions, as a dictionary. Raise ValueError with the
        reason when the measurements cannot be those of a body.
        """
        raise NotImplementedError


class Proportional(Scaling):
    """A measurement when there is one, and a share of the height or of the mass otherwise.

    The legs are built up from the floor: ankle, knee, hip. The trunk and the head fill what is
    left up to the height of the person, in the proportions of the table. The arms come from the
    three spans, and the widths from the width of the hips and of the shoulders.
    """

    def scale(self, measurements, table):
        """Give the body of a subject. See Scaling.scale."""
        given = {name: float(measurements.get(name) or 0.0) for name in MEASUREMENTS}
        wrong = [name for name, value in given.items() if not math.isfinite(value)]
        if wrong:
            raise ValueError(f'{", ".join(wrong)}: a measurement is a number')
        negative = [name for name, value in given.items() if value < 0.0]
        if negative:
            raise ValueError(f'{", ".join(negative)}: a measurement is not negative')
        share, mark = table['lengths'], table['landmarks']
        estimated = [name for name in ('height', 'mass') if not given[name]]
        height = given['height'] or table['reference']['height']
        mass = given['mass'] or table['reference']['mass']

        def length(name, measured, why):
            """Give a measured length, or the share of the height when it is not measured."""
            if measured is None:
                estimated.append(name)
                return share[name] * height
            if measured <= 0.0:
                raise ValueError(f'{name} would be {measured:.3f} m: check {why}')
            return measured

        def between(top, bottom, factor=1.0):
            """Give the distance between two measured heights, or nothing when one is missing."""
            return given[top] * factor - given[bottom] if given[top] and given[bottom] else None

        # -- The legs, from the floor up -------------------------------------------------------
        ankle = given['ankle_height'] or length('ankle', None, '')
        given['ankle_height'] = ankle
        lower_leg = length(
            'lower_leg', between('knee_height', 'ankle_height'), 'knee_height and ankle_height'
        )
        given['knee_height'] = ankle + lower_leg
        hip_factor = mark['hip_joint_per_hip_height']
        upper_leg = length(
            'upper_leg',
            between('hip_height', 'knee_height', hip_factor),
            'hip_height and knee_height',
        )
        hip = ankle + lower_leg + upper_leg  # height of the hip joints
        pelvis = hip + share['hip_drop'] * height  # height of the pelvis origin
        if given['hip_width']:
            hip_half = 0.5 * given['hip_width'] * mark['hip_joints_per_hip_width']
        else:
            hip_half = length('hip_half_width', None, '')

        # -- The trunk and the head: they fill what is left up to the top of the head ------------
        lower = ('pelvis', 'l5', 'l3', 't12')  # up to T9/T8, where the shoulders start
        upper = ('t8', 'neck', 'head')
        if given['shoulder_height']:
            shoulder = given['shoulder_height'] * mark['shoulder_joint_per_shoulder_height']
            below = sum(share[name] for name in lower) + share['shoulder_up']
            lower_factor = (shoulder - pelvis) / (below * height)
            base = pelvis + lower_factor * sum(share[name] for name in lower) * height
            upper_factor = (height - base) / (sum(share[name] for name in upper) * height)
        else:
            estimated.append('shoulder_height')
            lower_factor = upper_factor = (height - pelvis) / (
                sum(share[name] for name in lower + upper) * height
            )
        if lower_factor <= 0.0 or upper_factor <= 0.0:
            raise ValueError(
                'the trunk would have no length: check height, shoulder_height and hip_height'
            )
        spine = {name: lower_factor * share[name] * height for name in lower}
        spine.update({name: upper_factor * share[name] * height for name in upper})
        shoulder_up = lower_factor * share['shoulder_up'] * height

        # -- The shoulders and the arms --------------------------------------------------------
        shoulder_in = share['shoulder_in'] * height
        if given['shoulder_width']:
            joints = 0.5 * given['shoulder_width'] * mark['shoulder_joints_per_shoulder_width']
            shoulder_length = length('shoulder', joints - shoulder_in, 'shoulder_width')
        else:
            shoulder_length = length('shoulder', None, '')
        shoulder_half = shoulder_in + shoulder_length  # each shoulder joint from the middle
        upper_arm = length(
            'upper_arm',
            0.5 * given['elbow_span'] - shoulder_half if given['elbow_span'] else None,
            'elbow_span and shoulder_width',
        )
        forearm = length(
            'forearm',
            0.5 * (given['wrist_span'] - given['elbow_span'])
            if given['wrist_span'] and given['elbow_span']
            else None,
            'wrist_span and elbow_span',
        )
        hand = length(
            'hand',
            0.5 * (given['arm_span'] - given['wrist_span'])
            if given['arm_span'] and given['wrist_span']
            else None,
            'arm_span and wrist_span',
        )

        # -- The feet --------------------------------------------------------------------------
        feet = ('heel_back', 'toe_base_forward', 'toe_tip_forward')
        if given['foot_length']:
            foot_factor = given['foot_length'] / (
                (share['heel_back'] + share['toe_tip_forward']) * height
            )
        else:
            estimated.append('foot_length')
            foot_factor = 1.0
        heel_back, toe_base, toe_tip = (foot_factor * share[name] * height for name in feet)
        toe_drop = ankle - share['toe_base_height'] * height  # ankle above the base of the toes
        if toe_drop <= 0.0:
            raise ValueError('the ankle would be below the toes: check ankle_height')

        # -- Each segment: where it hangs on its parent, and where it ends ------------------------
        hangs = {  # name of the kind: (where its first joint is on the parent, to its far end)
            'pelvis': ((0.0, 0.0, 0.0), (0.0, 0.0, spine['pelvis'])),
            'l5': ((0.0, 0.0, spine['pelvis']), (0.0, 0.0, spine['l5'])),
            'l3': ((0.0, 0.0, spine['l5']), (0.0, 0.0, spine['l3'])),
            't12': ((0.0, 0.0, spine['l3']), (0.0, 0.0, spine['t12'])),
            't8': ((0.0, 0.0, spine['t12']), (0.0, 0.0, spine['t8'])),
            'neck': ((0.0, 0.0, spine['t8']), (0.0, 0.0, spine['neck'])),
            'head': ((0.0, 0.0, spine['neck']), (0.0, 0.0, spine['head'])),
            'shoulder': ((0.0, shoulder_in, shoulder_up), (0.0, shoulder_length, 0.0)),
            'upper_arm': ((0.0, shoulder_length, 0.0), (0.0, 0.0, -upper_arm)),
            'forearm': ((0.0, 0.0, -upper_arm), (0.0, 0.0, -forearm)),
            'hand': ((0.0, 0.0, -forearm), (0.0, 0.0, -hand)),
            'upper_leg': ((0.0, hip_half, hip - pelvis), (0.0, 0.0, -upper_leg)),
            'lower_leg': ((0.0, 0.0, -upper_leg), (0.0, 0.0, -lower_leg)),
            'foot': ((0.0, 0.0, -lower_leg), (toe_base, 0.0, -toe_drop)),
            'toe': ((toe_base, 0.0, -toe_drop), (toe_tip - toe_base, 0.0, 0.0)),
        }
        total = sum(
            table['segments'][kind]['mass'] for _, _, kind, _ in skeleton.segments().values()
        )
        body = Body(height, mass, pelvis + given['sole_thickness'], estimated=estimated)
        for name, (parent, joint, kind, side) in skeleton.segments().items():
            origin, end = hangs[kind]
            if side == 'right':  # the table is written for the left side: y is to the left
                origin, end = mirror(origin), mirror(end)
            numbers = table['segments'][kind]
            segment_mass = mass * numbers['mass'] / total
            span = sum(value * value for value in end) ** 0.5
            if 'com_from_heel' in numbers:  # the foot: along the sole, at half its height
                along = numbers['com_from_heel'] * (heel_back + toe_tip) - heel_back
                com = (along, 0.0, -0.5 * toe_drop)
                span = heel_back + toe_tip
            else:
                com = tuple(numbers['com'] * value for value in end)
            body.segments[name] = Segment(
                name,
                parent,
                joint,
                origin,
                end,
                segment_mass,
                com,
                inertia(segment_mass, span, numbers['gyration'], end),
            )
        return body


def mirror(point):
    """Give the same point on the other side of the body."""
    return (point[0], -point[1], point[2])


def inertia(mass, length, gyration, end):
    """Give the inertia of a segment about x, y and z, from its radii of gyration.

    `gyration` has the radii about the axis to the front, to the side, and along the segment, as
    shares of its length. A segment runs mostly along one axis of the body, which is found from
    `end`: up or down for most, to the side for a shoulder, to the front for a foot.
    """
    front, side, along = (mass * (radius * length) ** 2 for radius in gyration)
    longest = max(range(3), key=lambda index: abs(end[index]))
    if longest == 2:
        return (front, side, along)
    if longest == 1:  # along y: what was the axis to the side is now the one that points up
        return (front, along, side)
    return (along, side, front)  # along x: what was the axis to the front is now the one up
