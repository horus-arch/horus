"""The scaling: a body stands on the floor and is as tall and as heavy as the subject."""

import math
from pathlib import Path

import pytest

from horus_human_description import body_model, skeleton, subject_file
from horus_human_description.scaling import Proportional

TABLES = Path(__file__).parent.parent / 'config' / 'proportions'
MALE = subject_file.table(str(TABLES / 'male.yaml'))
FEMALE = subject_file.table(str(TABLES / 'female.yaml'))


def scaled(table=MALE, **measurements):
    return Proportional().scale(measurements, table)


def height_of(body, segment, end=False):
    """Height above the floor of the first joint of a segment, or of its far end."""
    return body_model.place(body)[segment][1 if end else 0][2]


def test_height_and_mass_alone_give_a_whole_body():
    body = scaled(height=1.80, mass=80.0)
    assert list(body.segments) == list(skeleton.segments()) and len(body.segments) == 23
    assert height_of(body, 'head', end=True) == pytest.approx(1.80)  # as tall as the subject
    assert sum(segment.mass for segment in body.segments.values()) == pytest.approx(80.0)
    assert height_of(body, 'right_foot') == pytest.approx(0.0367 * 1.80)  # the ankle
    lowest = min(point[2] for ends in body_model.place(body).values() for point in ends)
    assert 0.0 <= lowest < 0.005  # the feet are on the floor, not in it
    assert 'hip_height' not in body.estimated  # it is not a length of its own
    assert {'upper_leg', 'lower_leg', 'ankle', 'shoulder_height', 'hand'} <= set(body.estimated)
    assert 'height' not in body.estimated and 'mass' not in body.estimated


def test_the_mass_of_a_segment_is_its_share_of_the_body():
    body = scaled(height=1.80, mass=80.0)
    assert body.segments['right_upper_leg'].mass == pytest.approx(0.1416 * 80.0)
    assert body.segments['left_lower_leg'].mass == pytest.approx(0.0433 * 80.0)
    woman = scaled(FEMALE, height=1.65, mass=60.0)
    assert sum(segment.mass for segment in woman.segments.values()) == pytest.approx(60.0)
    assert woman.segments['right_upper_leg'].mass == pytest.approx(0.1478 * 60.0, rel=2e-4)


def test_the_two_sides_are_the_same():
    body = scaled(height=1.75, mass=70.0, hip_width=0.30, shoulder_width=0.40)
    for name, right in body.segments.items():
        if name.startswith('right_'):
            left = body.segments['left_' + name[6:]]
            assert right.mass == left.mass and right.inertia == left.inertia
            assert right.origin == pytest.approx((left.origin[0], -left.origin[1], left.origin[2]))
            assert right.end == pytest.approx((left.end[0], -left.end[1], left.end[2]))


def test_a_measured_height_comes_back_exactly():
    body = scaled(
        height=1.76,
        mass=72.0,
        ankle_height=0.08,
        knee_height=0.50,
        hip_height=0.93,
        shoulder_height=1.45,
    )
    assert height_of(body, 'left_foot') == pytest.approx(0.08)
    assert height_of(body, 'left_lower_leg') == pytest.approx(0.50)
    assert height_of(body, 'left_upper_leg') == pytest.approx(0.93)
    assert height_of(body, 'left_upper_arm') == pytest.approx(1.45)  # the shoulder joint
    assert height_of(body, 'head', end=True) == pytest.approx(1.76)
    assert body.segments['right_upper_leg'].end[2] == pytest.approx(-0.43)
    assert not {'upper_leg', 'lower_leg', 'ankle', 'shoulder_height'} & set(body.estimated)


def test_the_widths_and_the_spans_give_the_joints():
    body = scaled(
        height=1.80,
        mass=80.0,
        hip_width=0.30,
        shoulder_width=0.40,
        elbow_span=0.90,
        wrist_span=1.44,
        arm_span=1.80,
        foot_length=0.27,
    )
    joints = body_model.place(body)
    assert joints['left_upper_leg'][0][1] - joints['right_upper_leg'][0][1] == pytest.approx(
        0.66 * 0.30
    )
    assert joints['left_upper_arm'][0][1] - joints['right_upper_arm'][0][1] == pytest.approx(
        0.90 * 0.40
    )
    assert body.segments['left_upper_arm'].end[2] == pytest.approx(-(0.45 - 0.18))
    assert body.segments['left_forearm'].end[2] == pytest.approx(-0.27)
    assert body.segments['left_hand'].end[2] == pytest.approx(-0.18)
    heel = joints['left_foot'][0][0] - 0.0423 / (0.0423 + 0.1280) * 0.27
    assert joints['left_toe'][1][0] - heel == pytest.approx(0.27)  # heel to the tip of the toes


def test_shoes_lift_the_body():
    barefoot = scaled(height=1.80, mass=80.0)
    shod = scaled(height=1.80, mass=80.0, sole_thickness=0.03)
    assert shod.pelvis_height == pytest.approx(barefoot.pelvis_height + 0.03)
    assert height_of(shod, 'head', end=True) == pytest.approx(1.83)


def test_without_a_height_or_a_mass_the_table_gives_them():
    body = scaled()
    assert (body.height, body.mass) == (1.741, 73.0)
    assert {'height', 'mass'} <= set(body.estimated)
    assert (scaled(FEMALE).height, scaled(FEMALE).mass) == (1.735, 61.9)


def test_measurements_that_cannot_be_a_body_are_refused():
    with pytest.raises(ValueError, match='knee_height'):
        scaled(height=1.80, knee_height=0.95, hip_height=0.90)
    with pytest.raises(ValueError, match='not negative'):
        scaled(height=-1.80)
    for wrong in (math.nan, math.inf):  # as a file that was written by hand can have them
        with pytest.raises(ValueError, match='height: a measurement is a number'):
            scaled(height=wrong)
        with pytest.raises(ValueError, match='mass: a measurement is a number'):
            scaled(height=1.80, mass=wrong)
    with pytest.raises(ValueError, match='trunk'):
        scaled(height=1.20, hip_height=1.25, knee_height=0.50)
    with pytest.raises(ValueError, match='elbow_span'):
        scaled(height=1.80, shoulder_width=0.40, elbow_span=0.30)


def test_the_tables_are_whole():
    for table in (MALE, FEMALE):
        kinds = {kind for _, _, kind, _ in skeleton.segments().values()}
        assert kinds == set(table['segments'])
        total = sum(
            table['segments'][kind]['mass'] for _, _, kind, _ in skeleton.segments().values()
        )
        assert total == pytest.approx(1.0, abs=2e-4)
        assert table['sources']['masses'] and table['sources']['lengths']
