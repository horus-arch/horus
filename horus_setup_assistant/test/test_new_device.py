"""A URDF becomes the package of a device, and what was changed by hand in it is not lost."""

import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

from horus_launcher import setups
from horus_setup_assistant import device_model
from horus_setup_assistant import device_package as devices
from horus_setup_assistant.questions import new

LEG = """
<robot name="Knee Exo">
  <link name="thigh"/><link name="shank"/><link name="foot"/>
  <joint name="r_knee_joint" type="revolute">
    <parent link="thigh"/><child link="shank"/><axis xyz="0 1 0"/>
    <limit lower="0.0" upper="1.7" velocity="2" effort="40"/>
  </joint>
  <joint name="ankleR" type="revolute">
    <parent link="shank"/><child link="foot"/><axis xyz="0 1 0"/>
    <limit lower="0.1" upper="0.4" velocity="2" effort="20"/>
  </joint>
  <joint name="spring" type="prismatic">
    <parent link="foot"/><child link="toe"/><mimic joint="ankleR"/>
  </joint>
</robot>
"""
KNEE, ANKLE = 'right_knee_sagittal', 'right_ankle_sagittal'
AXES = '<origin rpy="0 0 1.5708"/><axis xyz="1 0 0"/>'  # of the thigh: y of the pelvis


@pytest.fixture(name='leg')
def fixture_leg(tmp_path):
    """Write the description of a leg."""
    path = tmp_path / 'leg.urdf'
    path.write_text(LEG)
    return path


def answers(monkeypatch, *said):
    """Answer the questions, in their order. Return those that are left."""
    left = list(said)
    monkeypatch.setattr('builtins.input', lambda _: left.pop(0))
    return left


def test_a_joint_gets_the_name_that_horus_has(tmp_path):
    names = {
        'hipR': f'{AXES}',
        'left_hip_abduction': '<axis xyz="0 1 0"/>',  # what it is called counts more
        'L_Shoulder': '<axis xyz="0 0 -1"/>',
        'wheel': '<axis xyz="0 1 0"/>',
    }
    text = '<robot name="x">'
    for name, axis in names.items():
        text += f'<joint name="{name}" type="revolute"><parent link="a"/><child link="{name}"/>'
        text += f'{axis}</joint>'
    path = tmp_path / 'x.urdf'
    path.write_text(f'{text}</robot>')
    joints = device_model.read(path).joints
    assert [device_model.suggest(joint) for joint in joints.values()] == [
        *('right_hip_sagittal', 'left_hip_frontal', 'left_shoulder_transverse', ''),
    ]
    # HORUS counts flexion as positive: a thigh that goes forward turns about minus y
    assert 'turns the other way' in device_model.remark(joints['hipR'], 'right_hip_sagittal')
    assert 'does not turn in' in device_model.remark(
        joints['L_Shoulder'], 'left_shoulder_sagittal'
    )
    assert 'no joint of the person' in device_model.remark(joints['wheel'], 'wheel')
    assert device_model.remark(joints['L_Shoulder'], 'left_shoulder_transverse') == ''
    assert device_model.remark(joints['wheel'], 'right_knee_sagittal') == ''


def test_a_package_that_horus_can_start(leg, tmp_path, monkeypatch):
    folder = new(leg, tmp_path, yes=True)
    assert folder == tmp_path / 'knee_exo'
    assert ElementTree.parse(folder / 'package.xml').getroot().findtext('name') == 'knee_exo'

    monkeypatch.setattr(setups, 'get_package_share_directory', lambda name: str(tmp_path / name))
    plan = setups.read(folder / 'setups' / 'knee_exo.yaml').plan()
    (device,) = plan.devices
    assert (device.name, device.power_at_start, device.off_after_stop) == ('knee_exo', False, -1.0)
    robot = ElementTree.fromstring(xacro.process_file(str(plan.devices[0].description)).toxml())
    assert [joint.get('name') for joint in robot.findall('joint')] == [KNEE, ANKLE, 'spring']
    assert robot.find('joint/mimic').get('joint') == ANKLE
    driven = robot.findall('ros2_control/joint')
    assert [joint.get('name') for joint in driven] == [KNEE, ANKLE]
    assert driven[1].findtext('state_interface/param') == '0.1'  # zero is out of its range

    settings = yaml.safe_load((folder / 'config' / 'controllers.yaml').read_text())
    safety = settings['/**/safety_controller']['ros__parameters']
    assert safety['commands'] == [f'{KNEE}/position', f'{ANKLE}/position']
    assert safety[f'{KNEE}/position'] == {'on_stop': 'keep'}
    behaviors = yaml.safe_load((folder / 'config' / 'behaviors.yaml').read_text())
    home = behaviors['/**/generator_server']['ros__parameters']['home']
    assert home['commands'] == [f'{KNEE}/position', f'{ANKLE}/position']
    assert home[f'{ANKLE}/position'] == {'points': [0.1]}
    assert home['arrive_tolerance'] == 0.1
    assert home['times'] == [3.5]  # 1.7 rad at half of 2 rad/s, for the middle of the movement
    # nothing in it says where it was made
    assert str(tmp_path) not in (folder / devices.ANSWERS).read_text()


def test_a_mesh_is_named_by_its_package(leg, tmp_path):
    here = f'file://{get_package_share_directory("horus_human_description")}/package.xml'
    links = ''.join(
        f'<link name="{name}"><visual><geometry><mesh filename="{file}"/>'
        '</geometry></visual></link>'
        for name, file in (('a', here), ('b', 'package://other/b.stl'), ('c', '/nowhere/c.stl'))
    )
    leg.write_text(LEG.replace('</robot>', f'{links}</robot>'))
    described = device_model.read(leg)
    assert described.loose == ['/nowhere/c.stl']
    folder = new(leg, tmp_path, yes=True)
    copy = (folder / 'urdf' / 'knee_exo_model.urdf').read_text()
    assert 'package://horus_human_description/package.xml' in copy
    manifest = ElementTree.parse(folder / 'package.xml').getroot()
    needs = [need.text for need in manifest.findall('exec_depend')]
    assert {'horus_human_description', 'other'} < set(needs)


def test_the_questions(leg, tmp_path, monkeypatch, capsys):
    left = answers(
        monkeypatch,
        *('My Exo', 'my_exo', 'Our exo'),  # the first is refused
        *('r_knee_joint', ''),  # the ankle has no actuator
        *('effort', '', 'damp', 'keep', '0', '150', '20'),  # no torque, and no stiffness above 0
        *('my_driver/Exo', '1000'),
        *(f'{KNEE}=2.0', f'{KNEE}=0.1', 'manual', 'bend', f'{KNEE}=1.0', ''),
        *('Some <Body>', 'me@example.com', 'MIT', 'yes'),
    )
    folder = new(leg, tmp_path)
    assert left == []
    said = capsys.readouterr().out
    assert f'{KNEE} goes from 0.0 to 1.7' in said
    assert 'there is a manual already' in said
    settings = yaml.safe_load((folder / 'config' / 'controllers.yaml').read_text())
    assert settings['/**/controller_manager']['ros__parameters']['update_rate'] == 1000
    assert settings['/**/safety_controller']['ros__parameters'][f'{KNEE}/effort'] == {
        **{'on_idle': 0.0, 'on_stop': 'keep'}
    }
    pid = settings['/**/pid_controller']['ros__parameters']
    assert pid['gains'][f'safety_controller/{KNEE}']['p'] == 150.0
    assert pid['fallback_controllers'] == ['safety_controller']
    setup = yaml.safe_load((folder / 'setups' / 'my_exo.yaml').read_text())
    assert setup['devices']['my_exo']['load'] == ['pid_controller']
    assert setup['protocols']['start'] == ['Home', 'Bend', 'Manual']
    manifest = ElementTree.parse(folder / 'package.xml').getroot()
    assert manifest.findtext('maintainer') == 'Some <Body>'
    assert 'my_driver' in [need.text for need in manifest.findall('exec_depend')]


def test_what_was_changed_by_hand_stays(leg, tmp_path, monkeypatch, capsys):
    folder = new(leg, tmp_path, yes=True)
    controllers = folder / 'config' / 'controllers.yaml'
    mine = controllers.read_text().replace('500', '400')
    controllers.write_text(mine)
    # another title and another pose; every other answer is the one of before
    enter = [''] * 2
    said = ('Better', *enter, '', '', '', '', '', 'bend', f'{KNEE}=1.0', '', *enter, '', 'yes')
    for _ in range(2):  # the second time nothing is new, and it is still a file changed by hand
        left = answers(monkeypatch, *said)
        assert new(folder) == folder
        assert left == []
        assert controllers.read_text() == mine
        assert 'title: Better' in (folder / 'setups' / 'knee_exo.yaml').read_text()
        assert 'bend:' in (folder / 'config' / 'behaviors.yaml').read_text()
        said = ('', *enter, '', '', '', '', '', '', '', *enter, '', 'yes')
    assert 'DOES NOT FIT' not in capsys.readouterr().out  # the answers change nothing in it
    new(folder, yes=True, overwrite=True)
    assert 'update_rate: 500' in controllers.read_text()

    # a new version of the description: the names and the poses stay
    leg.write_text(LEG.replace('upper="1.7"', 'upper="1.2"'))
    new(leg, tmp_path, yes=True)
    assert 'upper="1.2"' in (folder / 'urdf' / 'knee_exo_model.urdf').read_text()
    assert 'bend:' in (folder / 'config' / 'behaviors.yaml').read_text()


def test_a_kept_file_that_does_not_fit_the_answers_any_more_is_named(leg, tmp_path, capsys):
    folder = new(leg, tmp_path, yes=True)
    copy = folder / 'urdf' / 'knee_exo_model.urdf'
    mine = copy.read_text().replace('effort="40"', 'effort="30"')
    copy.write_text(mine)
    capsys.readouterr()
    # a new version of the description, which this file does not get
    leg.write_text(LEG.replace('upper="1.7"', 'upper="1.2"'))
    new(leg, tmp_path, yes=True)
    said = capsys.readouterr().out
    assert copy.read_text() == mine
    assert 'urdf/knee_exo_model.urdf: YOU changed it' in said
    assert said.count('DOES NOT FIT') == 1
    new(leg, tmp_path, yes=True, overwrite=True)
    assert 'YOU changed it' not in capsys.readouterr().out
    assert 'upper="1.2"' in copy.read_text()


def test_the_poses_follow_a_joint_to_its_new_name(leg, tmp_path, monkeypatch):
    folder = new(leg, tmp_path, yes=True)
    # the joints of the package have the names of HORUS already, not those of the description
    answers(monkeypatch, *[''] * 8, 'bend', f'{KNEE}=1.0 {ANKLE}=0.3', '', *[''] * 3, 'yes')
    new(folder)
    other = 'right_knee_main'
    left = answers(monkeypatch, *[''] * 2, other, *[''] * 10, 'yes')
    new(folder)
    assert left == []
    said = yaml.safe_load((folder / devices.ANSWERS).read_text())['answers']
    assert list(said['joints']) == [other, ANKLE]
    assert said['poses']['bend'] == {other: 1.0, ANKLE: 0.3}


@pytest.mark.parametrize(
    ('old', 'other', 'reason'),
    [
        ('velocity="2" effort="40"', 'effort="40"', 'r_knee_joint: its <limit> has no velocity'),
        ('upper="1.7"', 'upper="0.0"', 'its lower limit is not below the upper one'),
        ('effort="40"', 'effort="0"', 'must be above zero'),
        ('r_knee_joint" type="revolute"', 'k" type="continuous"', 'k: .* no lower, upper'),
        ('revolute', 'fixed', 'no joint that moves'),
        ('<robot', '<robt', 'cannot be read'),
        ('robot', 'machine', 'is not a URDF'),
    ],
)
def test_a_description_that_cannot_work_is_refused(leg, tmp_path, old, other, reason):
    leg.write_text(LEG.replace(old, other))
    with pytest.raises(ValueError, match=reason):
        new(leg, tmp_path, yes=True)
    assert not (tmp_path / 'knee_exo').exists()


def test_answers_that_cannot_work_are_refused(leg, tmp_path):
    described = device_model.read(leg)
    device = devices.suggest(described)
    device.command = 'effort'
    device.on_stop = 'damp'
    device.poses = {'manual': {KNEE: 3.0, 'nose': 1.0}}
    found = '\n'.join(devices.problems(device, described))
    for reason in (
        f'{KNEE} needs a stiffness and a damping',
        "'damp' is not a torque, or keep",
        'it needs a pose `home`',
        "'manual' cannot be the name of a pose",
        f'outside the range of {KNEE}: 0.0 to 1.7',
        'moves nose, which has no actuator',
    ):
        assert reason in found
    (tmp_path / 'answers.yaml').write_text('name: x\n')
    with pytest.raises(ValueError, match='has no answers for a device'):
        new(tmp_path / 'answers.yaml', yes=True)
