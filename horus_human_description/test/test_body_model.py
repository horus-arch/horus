"""The robot description of a body: valid, a positive angle turns a joint as documented; a look."""

from pathlib import Path

import pytest
from urdf_parser_py.urdf import URDF
import yaml

from horus_human_description import body_model, skeleton, subject_file
from horus_human_description.body_look import Look
from horus_human_description.scaling import Proportional

TABLE_FILE = Path(__file__).parent.parent / 'config' / 'proportions' / 'male.yaml'
TABLE = subject_file.table(str(TABLE_FILE))
BODY = Proportional().scale({'height': 1.80, 'mass': 80.0}, TABLE)
ANGLE = 0.3  # [rad]


def moved(joint, segment, end=True):
    """How far a positive angle of one joint moves a segment: (to the front, to the left, up)."""
    before = body_model.place(BODY)[segment][1 if end else 0]
    after = body_model.place(BODY, {joint: ANGLE})[segment][1 if end else 0]
    return tuple(b - a for a, b in zip(before, after, strict=True))


def test_the_description_is_valid_and_has_every_segment_and_joint():
    robot = URDF.from_xml_string(body_model.urdf(BODY))
    assert robot.get_root() == 'human_pelvis'
    segments = [link.name for link in robot.links if link.inertial is not None]
    assert sorted(segments) == sorted('human_' + name for name in skeleton.segments())
    assert len(robot.joints) == 22 * 3 + 1 and len(robot.links) == 23 + 22 * 2 + 1  # and the floor
    assert all(link.name.startswith('human_') for link in robot.links)
    names = {joint.name for joint in robot.joints}
    for joint in ('right_knee', 'left_clavicle', 'l5_s1', 'c1_head', 'right_toe'):
        assert {f'{joint}_{plane}' for plane in skeleton.PLANES} <= names
    assert sum(link.inertial.mass for link in robot.links if link.inertial) == pytest.approx(
        80.0, abs=1e-3
    )
    hinges = [joint for joint in robot.joints if joint.name != 'human_floor']
    assert all(joint.type == 'revolute' for joint in hinges)
    floor = robot.joint_map['human_floor']
    assert floor.type == 'fixed' and floor.parent == 'human_pelvis'
    assert floor.origin.xyz[2] == pytest.approx(-BODY.pelvis_height, abs=1e-5)


def test_the_body_is_drawn_as_a_person_that_is_as_tall_as_the_subject_and_stands_on_the_floor():
    robot = URDF.from_xml_string(body_model.urdf(BODY))
    drawn = {link.name[len('human_') :]: link.visual for link in robot.links if link.visual}
    assert sorted(drawn) == sorted(skeleton.segments())
    placed = body_model.place(BODY)

    def top(name):  # of a ball or of a block that is not turned, above the floor [m]
        visual = drawn[name]
        half = getattr(visual.geometry, 'radius', None) or 0.5 * visual.geometry.size[2]
        return placed[name][0][2] + visual.origin.xyz[2] + half

    def bottom(name):
        return top(name) - (
            2.0 * getattr(drawn[name].geometry, 'radius', 0.0) or drawn[name].geometry.size[2]
        )

    head = drawn['head'].geometry
    assert type(head).__name__ == 'Sphere' and 0.07 < head.radius < 0.14
    assert top('head') == pytest.approx(placed['head'][1][2], abs=1e-4)  # the top of the head
    for side in skeleton.SIDES:
        assert bottom(f'{side}_foot') == pytest.approx(0.0, abs=1e-4)
        assert bottom(f'{side}_toe') == pytest.approx(0.0, abs=1e-4)
        for limb in ('upper_leg', 'lower_leg', 'upper_arm', 'forearm'):
            bar = drawn[f'{side}_{limb}'].geometry
            assert type(bar).__name__ == 'Cylinder'
            assert bar.length == pytest.approx(
                sum(value**2 for value in BODY.segments[f'{side}_{limb}'].end) ** 0.5, abs=1e-4
            )
            assert 0.02 < bar.radius < 0.12
    hips = 2.0 * abs(BODY.segments['right_upper_leg'].origin[1])
    for part in ('pelvis', 'l5', 'l3', 't12', 't8'):  # a trunk, not a thin column
        deep, wide, _ = drawn[part].geometry.size
        assert wide > hips and 0.5 * wide < deep < wide
    # a bar that does not point up or down is turned to where its segment points
    clavicle = drawn['left_shoulder']
    assert clavicle.origin.rpy[0] == pytest.approx(-1.5708, abs=1e-3)


def test_a_sensor_is_a_link_fixed_on_its_segment_as_it_is_strapped():
    mounts = [
        body_model.Mount(
            'imus_right_upper_leg', 'right_upper_leg', (1.5708, -1.5708, 0.0), (0.0, -0.08, -0.2)
        ),
        body_model.Mount('insoles_left', 'left_foot'),
    ]
    robot = URDF.from_xml_string(body_model.urdf(BODY, mounts=mounts))
    thigh = robot.joint_map['imus_right_upper_leg']
    assert thigh.type == 'fixed' and thigh.parent == 'human_right_upper_leg'
    assert thigh.child == 'imus_right_upper_leg'
    assert thigh.origin.rpy == pytest.approx([1.5708, -1.5708, 0.0])
    assert thigh.origin.xyz == pytest.approx([0.0, -0.08, -0.2])
    assert robot.joint_map['insoles_left'].parent == 'human_left_foot'
    segments = [link.name for link in robot.links if link.inertial is not None]
    assert len(segments) == 23  # a sensor has no mass: it is no segment


@pytest.mark.parametrize(
    'mount, said',
    [
        (body_model.Mount('', 'pelvis'), 'empty or twice'),
        (body_model.Mount('human_imu', 'pelvis'), 'begins as the frames of the body'),
        (body_model.Mount('imus_hip', 'hip'), 'which is no segment'),
        (body_model.Mount('imus_pelvis', 'pelvis', (0.0, 0.0)), 'three numbers'),
    ],
)
def test_a_wrong_strapping_is_refused_with_the_reason(mount, said):
    with pytest.raises(ValueError, match=said):
        body_model.check([mount])
    with pytest.raises(ValueError, match='twice'):
        body_model.check(
            [body_model.Mount('imus_pelvis', 'pelvis'), body_model.Mount('imus_pelvis', 'l5')]
        )


def test_the_prefix_names_the_frames():
    robot = URDF.from_xml_string(body_model.urdf(BODY, prefix='subject_', name='s01'))
    assert robot.name == 's01' and robot.get_root() == 'subject_pelvis'


@pytest.mark.parametrize('side', skeleton.SIDES)
def test_flexion_is_positive_on_both_sides(side):
    assert moved(f'{side}_hip_sagittal', f'{side}_upper_leg')[0] > 0.05  # the knee goes forward
    assert moved(f'{side}_knee_sagittal', f'{side}_lower_leg')[0] < -0.05  # the ankle goes back
    assert moved(f'{side}_ankle_sagittal', f'{side}_foot')[2] > 0.01  # the toes go up
    assert moved(f'{side}_toe_sagittal', f'{side}_toe')[2] > 0.005
    assert moved(f'{side}_shoulder_sagittal', f'{side}_upper_arm')[0] > 0.05  # the elbow, forward
    assert moved(f'{side}_elbow_sagittal', f'{side}_forearm')[0] > 0.05
    assert moved(f'{side}_wrist_sagittal', f'{side}_hand')[0] > 0.02


@pytest.mark.parametrize(('side', 'away'), [('right', -1.0), ('left', 1.0)])
def test_abduction_is_away_from_the_middle_on_both_sides(side, away):
    assert away * moved(f'{side}_hip_frontal', f'{side}_upper_leg')[1] > 0.05
    assert away * moved(f'{side}_shoulder_frontal', f'{side}_upper_arm')[1] > 0.05
    assert away * moved(f'{side}_knee_frontal', f'{side}_lower_leg')[1] > 0.05
    assert moved(f'{side}_clavicle_frontal', f'{side}_shoulder')[2] > 0.01  # the shoulder goes up


@pytest.mark.parametrize(('side', 'inward'), [('right', 1.0), ('left', -1.0)])
def test_internal_rotation_turns_the_toes_to_the_middle_on_both_sides(side, inward):
    assert inward * moved(f'{side}_hip_transverse', f'{side}_foot')[1] > 0.01
    assert inward * moved(f'{side}_knee_transverse', f'{side}_foot')[1] > 0.01
    assert inward * moved(f'{side}_ankle_transverse', f'{side}_foot')[1] > 0.01


@pytest.mark.parametrize('joint', ['l5_s1', 'l4_l3', 'l1_t12', 't9_t8', 't1_c7', 'c1_head'])
def test_the_trunk_bends_forward_to_the_right_and_turns_to_the_left(joint):
    assert moved(f'{joint}_sagittal', 'head')[0] > 0.01  # the top of the head goes forward
    assert moved(f'{joint}_frontal', 'head')[1] < -0.01  # and to the right
    if joint not in ('t1_c7', 'c1_head'):  # above them there is no shoulder to see the turn
        assert moved(f'{joint}_transverse', 'right_shoulder')[0] > 0.01  # it goes forward
        assert moved(f'{joint}_transverse', 'left_shoulder')[0] < -0.01


def test_a_joint_turns_only_what_hangs_on_it():
    assert moved('right_knee_sagittal', 'right_upper_leg') == pytest.approx((0.0, 0.0, 0.0))
    assert moved('right_knee_sagittal', 'left_foot') == pytest.approx((0.0, 0.0, 0.0))
    assert moved('right_knee_sagittal', 'right_toe')[0] < -0.05


def write_look(folder, meshes):
    """Write a look for a person of 1.60 m with measured legs, and give its path."""
    path = folder / 'look.yaml'
    path.write_text(
        yaml.safe_dump(
            {
                'proportions': str(TABLE_FILE),
                'anthropometrics': {'height': 1.60, 'hip_height': 0.80, 'knee_height': 0.45},
                'meshes': meshes,
            }
        )
    )
    return path


def drawn(description):
    """The mesh of every link that has one: {link: (file, origin, scale)}."""
    robot = URDF.from_xml_string(description)
    return {
        link.name: (
            link.visual.geometry.filename,
            link.visual.origin.xyz,
            link.visual.geometry.scale,
        )
        for link in robot.links
        if link.visual is not None
    }


def test_a_look_stretches_its_meshes_to_the_subject_and_draws_nothing_else(tmp_path):
    meshes = {
        'upper_leg': 'package://p/thigh.stl',
        'pelvis': {'mesh': 'package://p/trunk.stl', 'origin': [0.0, 0.01, -0.05]},
    }
    look = Look(write_look(tmp_path, meshes), Proportional())
    assert look.body.segments['right_upper_leg'].end[2] == pytest.approx(-0.35)  # 0.80 - 0.45
    shown = drawn(body_model.urdf(BODY, look=look))
    assert sorted(shown) == ['human_left_upper_leg', 'human_pelvis', 'human_right_upper_leg']
    along = (
        -BODY.segments['right_upper_leg'].end[2] / 0.35
    )  # the thigh of the subject, over that of the look
    tall = 1.80 / 1.60  # across the thigh, where it does not reach
    mesh, origin, scale = shown['human_left_upper_leg']
    assert mesh == 'package://p/thigh.stl' and origin == pytest.approx([0.0, 0.0, 0.0])
    assert scale == pytest.approx([tall, tall, along], abs=1e-4)
    assert shown['human_right_upper_leg'][2] == pytest.approx(
        [tall, -tall, along], abs=1e-4
    )  # mirrored
    _, origin, scale = shown['human_pelvis']
    assert origin == pytest.approx([0.0, 0.01 * scale[1], -0.05 * scale[2]], abs=1e-5)


def test_the_meshes_of_a_look_meet_at_the_joints_of_the_subject(tmp_path):
    """The far end of a thigh mesh, made for the person of the look, is the knee of the subject."""
    look = Look(write_look(tmp_path, {'upper_leg': 'package://p/thigh.stl'}), Proportional())
    _, _, scale = drawn(body_model.urdf(BODY, look=look))['human_left_upper_leg']
    knee_in_mesh = look.body.segments['left_upper_leg'].end  # where the mesh has its knee
    knee = [factor * value for factor, value in zip(scale, knee_in_mesh, strict=True)]
    assert knee == pytest.approx(BODY.segments['left_upper_leg'].end, abs=1e-4)


@pytest.mark.parametrize(
    ('meshes', 'said'),
    [
        ({'wing': 'package://p/wing.stl'}, "'wing', which is no segment"),
        ({'pelvis': {'origin': [0.0, 0.0, 0.0]}}, "'pelvis' needs a mesh"),
        ({'pelvis': {'mesh': 'package://p/a.stl', 'origin': [0.0]}}, 'an origin of 3'),
    ],
)
def test_a_wrong_look_is_refused_with_the_reason(tmp_path, meshes, said):
    with pytest.raises(ValueError, match=said):
        Look(write_look(tmp_path, meshes), Proportional())
    with pytest.raises(ValueError, match='cannot be read'):
        Look(tmp_path / 'none.yaml', Proportional())
