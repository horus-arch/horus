"""The file of a subject: what is made for this person, and what a setup gets of it."""

from pathlib import Path
import resource

from ament_index_python.packages import get_package_share_directory
import pytest

from horus_human_description import subject_file

WRITTEN = """proportions: female

uses:    # written by hand
  # the pair with the red mark
  insoles: config/insoles_42.yaml

  my_exo: {thigh_length: 0.42}
anthropometrics: {height: 1.60}
"""
OWN = {'emg': 'config/emg.yaml', 'insoles': '', 'my_exo': {'thigh_length': 0.4, 'side': 'left'}}


def test_what_a_subject_uses_stays_when_the_measurements_are_written(tmp_path):
    file = tmp_path / subject_file.FILE
    file.write_text(WRITTEN)
    used = {'insoles': 'config/insoles_42.yaml', 'my_exo': {'thigh_length': 0.42}}
    assert subject_file.uses(tmp_path) == used
    for height in (1.70, 1.75):  # also the second time, when the file is one of HORUS
        subject_file.write(tmp_path, 'male', {'height': height})
        assert subject_file.uses(tmp_path) == used
        assert subject_file.read(tmp_path)[1]['height'] == height
        assert '# the pair with the red mark' in file.read_text()


def test_joint_limits_and_measurements_do_not_take_each_other_away(tmp_path):
    file = tmp_path / subject_file.FILE
    file.write_text(WRITTEN)
    assert subject_file.limits(tmp_path) == {}
    subject_file.write_limits(tmp_path, {'right_knee_sagittal': {'min': 0.0, 'max': 95.5}})
    subject_file.write_limits(tmp_path, {'left_hip_sagittal': {'max': 80.0}})
    subject_file.write(tmp_path, 'male', {'height': 1.75})
    knee = {'min': 0.0, 'max': 95.5}
    assert subject_file.limits(tmp_path) == {
        'left_hip_sagittal': {'max': 80.0},
        'right_knee_sagittal': knee,
    }
    assert subject_file.read(tmp_path)[1]['height'] == 1.75
    assert '# the pair with the red mark' in file.read_text()
    subject_file.write_limits(tmp_path, {'left_hip_sagittal': {}})  # it was not measured after all
    assert subject_file.limits(tmp_path) == {'right_knee_sagittal': knee}


@pytest.mark.parametrize(
    ('text', 'reason'),
    [
        ('[1, 2]', 'must be joints with their limits'),
        ('{knee: {max: 90}}', 'the body has no joint knee'),
        ('{right_knee_sagittal: 90}', 'must have min, max or both'),
        ('{right_knee_sagittal: {most: 90}}', 'must have min, max or both'),
        ('{right_knee_sagittal: {max: far}}', 'must be numbers from -180 to 180 degrees'),
        ('{right_knee_sagittal: {max: .nan}}', 'must be numbers from -180 to 180 degrees'),
        ('{right_knee_sagittal: {min: 90, max: 0}}', 'a min that is not below its max'),
    ],
)
def test_joint_limits_that_cannot_be_are_refused_and_not_lost(tmp_path, text, reason):
    file = tmp_path / subject_file.FILE
    file.write_text(f'joint_limits: {text}\n')
    with pytest.raises(ValueError, match=reason):
        subject_file.limits(tmp_path)
    with pytest.raises(ValueError, match=reason):
        subject_file.write(tmp_path, 'male', {'height': 1.75})
    assert file.read_text() == f'joint_limits: {text}\n'


@pytest.mark.parametrize('name', subject_file.tables())
def test_every_table_has_the_normal_limits_of_both_sides(name):
    normal = subject_file.normal_limits(subject_file.table(name), name)
    assert 130.0 < normal['right_knee_sagittal']['max'] < 145.0  # in degrees
    assert normal['right_hip_sagittal'] == normal['left_hip_sagittal']
    assert normal['right_hip_sagittal']['min'] < 0.0 < normal['right_hip_sagittal']['max']
    assert set(normal['left_shoulder_sagittal']) == {'max'}  # the source has no other
    assert 'right_knee_frontal' not in normal


def test_what_is_written_in_another_way_stays_too(tmp_path):
    (tmp_path / subject_file.FILE).write_text('uses: {\n  insoles: a.yaml\n}\nproportions: male\n')
    subject_file.write(tmp_path, 'male', {})
    assert subject_file.uses(tmp_path) == {'insoles': 'a.yaml'}


def test_a_full_disk_leaves_the_file_as_it_was(tmp_path):
    file = tmp_path / subject_file.FILE
    file.write_text(WRITTEN)
    soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
    resource.setrlimit(resource.RLIMIT_FSIZE, (10, hard))  # it takes only the first bytes
    try:
        with pytest.raises(OSError):
            subject_file.write(tmp_path, 'male', {'height': 1.70})
        (tmp_path / 'new').mkdir()
        with pytest.raises(OSError):
            subject_file.write_template(tmp_path / 'new')
    finally:
        resource.setrlimit(resource.RLIMIT_FSIZE, (soft, hard))
    assert file.read_text() == WRITTEN
    assert not list(tmp_path.glob('**/*.new')) and not list((tmp_path / 'new').iterdir())


def test_a_new_subject_uses_nothing_special(tmp_path):
    assert subject_file.uses(tmp_path) == {}  # there is no file yet
    subject_file.write_template(tmp_path)
    assert subject_file.uses(tmp_path) == {}
    subject_file.write(tmp_path, 'male', {})
    assert subject_file.uses(tmp_path) == {}


def test_a_setup_gets_what_the_subject_uses_over_its_own():
    used = {'insoles': 'red.yaml', 'my_exo': {'thigh_length': 0.42}, 'of_another_setup': 'x.yaml'}
    assert subject_file.gets(OWN, used) == {
        'emg': 'config/emg.yaml',
        'insoles': 'red.yaml',
        'my_exo': {'thigh_length': 0.42, 'side': 'left'},
    }
    assert subject_file.gets(OWN, {}) == OWN


@pytest.mark.parametrize(
    ('used', 'reason'),
    [
        ({'insoles': {'size': 42}}, 'insoles is a sensor: it takes a file'),
        ({'my_exo': 'exo.yaml'}, 'my_exo is a device: it takes arguments'),
    ],
)
def test_a_part_that_gets_the_wrong_thing_is_refused(used, reason):
    with pytest.raises(ValueError, match=reason):
        subject_file.gets(OWN, used)


@pytest.mark.parametrize('text', ['uses: [a, b]', 'uses: {insoles: 42}', 'uses: {a: }', 'a: ['])
def test_a_wrong_file_is_refused(tmp_path, text):
    (tmp_path / subject_file.FILE).write_text(text)
    with pytest.raises(ValueError, match=str(tmp_path)):
        subject_file.uses(tmp_path)


@pytest.mark.parametrize(
    ('right', 'wrong', 'reason'),
    [
        ('  ankle: 0.0367', '  ankle 0.0367', 'cannot be read'),
        ('  ankle: 0.0367', '  ankles: 0.0367', "has no 'lengths.ankle'"),
        ('  ankle: 0.0367', '  ankle: small', "has no number at 'lengths.ankle'"),
        ('gyration: [0.369, 0.364, 0.162]', 'gyration: [0.3]', "'segments.upper_leg.gyration'"),
        ('segments:', 'segment:', "has no 'segments'"),
    ],
)
def test_a_table_with_a_mistake_is_refused(tmp_path, right, wrong, reason):
    own = Path(get_package_share_directory('horus_human_description'))
    text = (own / 'config' / 'proportions' / 'female.yaml').read_text()
    table = tmp_path / 'mine.yaml'
    table.write_text(text)
    assert subject_file.table(str(table))['lengths']['ankle'] > 0.0
    changed = text.replace(right, wrong, 1)
    assert changed != text
    table.write_text(changed)
    with pytest.raises(ValueError, match=reason):
        subject_file.table(str(table))
