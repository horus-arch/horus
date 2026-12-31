"""The files of the setups: what they say, what is filled in, and what is wrong with them."""

import re
import shutil

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

from horus_launcher import setup_snapshot, setups, subjects
from horus_session.data_storage import DataStorage

LAUNCH = """
title: Simulated exoskeleton
description: The simulated device.
launch: my_package/my.launch.py
arguments: {hw: loopback, web: false, rate: 2.5}
"""
# The files of this package stand for those of a device: any file does.
DEVICE = """
title: My exoskeleton
devices:
  my_exo:
    package: horus_launcher
    description: package.xml
    arguments: {side: left, headless: true}
    controllers: [package.xml]
    behaviors: [package.xml]
    calibration:
      zero: {type: horus_device_calibration/Zero, interface: effort}
sensors:
  emg: {package: horus_launcher, executable: driver}
  person: {package: horus_launcher, executable: person, nodes: [imus, insoles]}
human: [model, imus]
protocols:
  files: [trees/study.xml]
  start:
    - Home: {record: false}
    - Walk: {recovery: Home, needs: [/human/imus/pose]}
settings:
  /**: {data_root: ~/horus_data}
  /human/imus: {source: /sensors/imus/inertial, small: 1e-3}
"""
DRIVER = """
/**:
  ros__parameters:
    size: L
    limit: 1e-3
    api: {key: abc, key_period: 2.0, keyboard: true}
    left: {address: "00:11", Token: def}
"""


@pytest.fixture(name='package')
def fixture_package(tmp_path):
    """Make the share folder of a package with a setup of one device."""
    (tmp_path / 'setups').mkdir()
    (tmp_path / 'trees').mkdir()
    (tmp_path / 'trees' / 'study.xml').write_text('<root/>')
    (tmp_path / 'setups' / 'study.yaml').write_text(DEVICE)
    return tmp_path


def write(package, name, text):
    """Write the file of a setup, and read it."""
    (package / 'setups' / f'{name}.yaml').write_text(text)
    return setups.read(package / 'setups' / f'{name}.yaml')


def test_a_setup_says_what_is_started(package):
    setup = setups.read(package / 'setups' / 'study.yaml')
    assert (setup.name, setup.title, setup.description) == ('study', 'My exoskeleton', '')
    assert setup.command() == [
        *('ros2', 'launch', 'horus_launcher', 'setup.launch.py'),
        f'setup:={package}/setups/study.yaml',
    ]
    plan = setup.plan()
    (device,) = plan.devices
    assert device.name == 'my_exo'
    share = get_package_share_directory('horus_launcher')
    assert str(device.description) == f'{share}/package.xml'  # in the package of the device
    assert device.arguments == {'side': 'left', 'headless': 'true'}  # as xacro reads them
    assert device.start == ['joint_state_broadcaster', 'safety_controller']  # not given
    assert (device.load, plan.simulated) == ([], False)
    assert (device.power_at_start, device.off_after_stop) == (False, -1.0)  # nothing is said
    assert [(one.name, one.nodes) for one in plan.sensors] == [
        ('emg', []),
        ('person', ['imus', 'insoles']),
    ]
    assert list(plan.human) == ['model', 'imus']
    assert not plan.unused
    assert [(one.config, one.remap) for one in plan.sensors] == [(None, {}), (None, {})]


def test_a_driver_that_is_no_lifecycle_node_is_started_and_not_managed(package):
    plan = write(package, 'plain', 'base: study\nsensors: {emg: {lifecycle: false}}').plan()
    assert {one.name: one.lifecycle for one in plan.sensors} == {'emg': False, 'person': True}
    managed = plan.parameters['/horus/lifecycle_manager']['ros__parameters']['node_names']
    assert '/sensors/emg' not in managed  # else it would be reported as gone, for ever
    assert '/sensors/imus' in managed


def test_a_button_names_a_service_of_a_driver(package):
    setup = write(
        package,
        'buttons',
        """
base: study
sensors:
  emg:
    buttons:
      Zero my left foot: ~/zero
      Pair: {service: /other/pair, hint: Press its button first, confirm: true}
  person:
    buttons: {Calibrate: /sensors/imus/calibrate}
""",
    )
    sensors = setup.content['sensors']
    zero, pair = sensors['emg']['buttons'].items()  # in the order of the file
    assert zero == (
        'Zero my left foot',
        {'service': '/sensors/emg/zero', 'hint': '', 'confirm': False},
    )
    assert pair == (
        'Pair',
        {'service': '/other/pair', 'hint': 'Press its button first', 'confirm': True},
    )
    assert sensors['person']['buttons']['Calibrate']['service'] == '/sensors/imus/calibrate'
    # the file that is kept of it says the same
    again = write(package, 'again', yaml.safe_dump(setup.whole(), sort_keys=False))
    assert again.content['sensors'] == sensors


def test_what_is_said_once_reaches_every_node_that_needs_it(package):
    plan = setups.read(package / 'setups' / 'study.yaml').plan()
    given = {node: values['ros__parameters'] for node, values in plan.parameters.items()}
    assert given['/**'] == {'devices': ['my_exo'], 'data_root': '~/horus_data'}
    assert given['/horus/supervisor'] == {
        'tree_files': [f'{package}/trees/study.xml'],  # in the package of the setup
        'protocols': ['Home', 'Walk'],
        'Home': {'record': False},
        'Walk': {'recovery': 'Home', 'needs': ['/human/imus/pose']},
    }
    assert given['/horus/lifecycle_manager'] == {
        'node_names': [
            *('/sensors/emg', '/sensors/imus', '/sensors/insoles'),
            '/human/imus',  # the model is no lifecycle node
            *('/devices/my_exo/calibration', '/devices/my_exo/generator_server'),
        ]
    }
    assert given['/devices/my_exo/generator_server'] == {
        'start_controllers': ['joint_state_broadcaster', 'safety_controller'],
        'power_at_start': False,
        'off_after_stop': -1.0,  # never
    }
    assert given['/devices/my_exo/calibration'] == {
        'calibrations': ['zero'],
        'zero': {'type': 'horus_device_calibration/Zero', 'interface': 'effort'},
        'body': '/human/model/state',  # the safety controller gets its joint limits
    }
    assert given['/human/imus']['small'] == 0.001  # a number, as ROS reads it


def test_a_device_gets_no_joint_limits_of_the_body_when_the_setup_has_none(package):
    text = DEVICE.replace('[model, imus]', '[imus]')
    given = write(package, 'no_body', text).plan().parameters['/devices/my_exo/calibration']
    assert 'body' not in given['ros__parameters']


@pytest.mark.parametrize(('said', 'time'), [('5', 5.0), ('0', 0.0), ('never', -1.0)])
def test_a_setup_says_when_the_actuators_are_on(package, said, time):
    text = f'{{power_at_start: true, off_after_stop: {said}}}'
    plan = write(package, 'power', f'base: study\ndevices: {{my_exo: {text}}}').plan()
    given = plan.parameters['/devices/my_exo/generator_server']['ros__parameters']
    assert (given['power_at_start'], given['off_after_stop']) == (True, time)
    assert type(given['off_after_stop']) is float  # as ROS wants it


def test_a_setup_changes_only_what_differs_from_its_base(package):
    setup = write(
        package,
        'left_out',
        """
base: study
devices:
  my_exo: {arguments: {side: right}, start: [safety_controller], simulation: horus_launcher}
human: []
settings: {/human/imus: {source: /other}}
""",
    )
    assert setup.title == 'My exoskeleton'
    plan = setup.plan()
    (device,) = plan.devices
    assert device.arguments == {'side': 'right', 'headless': 'true'}  # names are merged,
    assert device.start == ['safety_controller']  # and a list is replaced
    assert plan.simulated
    assert plan.parameters['/human/imus']['ros__parameters'] == {'source': '/other', 'small': 1e-3}
    assert plan.parameters['/horus/supervisor']['ros__parameters']['protocols'] == ['Home', 'Walk']
    assert plan.unused == ['/human/imus']  # it has settings, and does not run


def test_a_base_can_be_given_by_its_path(package, tmp_path_factory):
    far = tmp_path_factory.mktemp('far') / 'own.yaml'
    far.write_text(f'base: {package}/setups/study.yaml\ntitle: Mine\n')
    setup = setups.read(far)
    assert (setup.title, list(setup.content['devices'])) == ('Mine', ['my_exo'])
    assert setup.plan().trees == [package / 'trees' / 'study.xml']  # where the base has it
    (package / 'other.yaml').write_text('base: setups/study.yaml\n')  # from the file that says it
    assert list(setups.read(package / 'other.yaml').content['devices']) == ['my_exo']


def test_a_setup_can_leave_out_a_part_of_its_base(package):
    base = write(package, 'all', 'base: study').plan()
    without = write(package, 'one_less', 'base: study\nsensors: {person: null}').plan()
    assert [sensor.name for sensor in base.sensors] == ['emg', 'person']
    assert [sensor.name for sensor in without.sensors] == ['emg']  # null takes one name away,
    assert write(package, 'none', 'base: study\nsensors: null').plan().sensors == []  # or all


def test_a_setup_can_have_sensors_and_no_device(package):
    plan = write(package, 'sensors_only', 'base: study\ndevices: null').plan()
    assert (plan.devices, plan.simulated) == ([], False)
    assert [sensor.name for sensor in plan.sensors] == ['emg', 'person']
    given = {node: values['ros__parameters'] for node, values in plan.parameters.items()}
    assert given['/**'] == {'data_root': '~/horus_data'}  # ROS cannot read a list with nothing
    assert given['/horus/lifecycle_manager']['node_names'] == [
        *('/sensors/emg', '/sensors/imus', '/sensors/insoles', '/human/imus')
    ]
    assert not [node for node in given if node.startswith('/devices/')]

    text = """
base: study
devices: null
sensors: {emg: {lifecycle: false}, person: null}
human: [model]
settings: {/human/imus: null}
"""
    alone = write(package, 'plain_sensor', text).plan()
    assert alone.parameters['/horus/lifecycle_manager'] == {'ros__parameters': {}}  # nor this one

    with pytest.raises(ValueError, match='needs `devices` or `sensors`'):
        write(package, 'nothing', 'base: study\ndevices: null\nsensors: null')


def test_a_file_can_be_in_another_package_or_anywhere(package, tmp_path):
    setup = write(
        package,
        'other',
        f"""
base: study
devices:
  my_exo:
    behaviors: [package.xml, $(find-pkg-share horus_launcher)/package.xml, {tmp_path}/more.yaml]
""",
    )
    with pytest.raises(ValueError, match=r'my_exo.behaviors: there is no file .*more.yaml'):
        setup.plan()
    (tmp_path / 'more.yaml').write_text('')
    share = get_package_share_directory('horus_launcher')
    files = [f'{share}/package.xml', f'{share}/package.xml', f'{tmp_path}/more.yaml']
    assert [str(file) for file in setup.plan().devices[0].behaviors] == files


@pytest.mark.parametrize(
    ('text', 'reason'),
    [
        ('title: nothing in it\n', 'needs `devices` or `sensors`, or a `launch` file'),
        ('- not\n- a setup\n', 'is not a setup'),
        ('devices: [unclosed\n', 'cannot be read'),
        ('base: nobody\n', "there is no setup 'nobody'"),
        ('base: nobody.yaml\n', 'nobody.yaml cannot be read'),
        ('base: wrong\n', 'is its own base'),
        ('base: study\nlaunch: a/b.launch.py\n', 'not both'),
        ('launch: only_a_package\n', '`launch` must be'),
        ('launch: a/b.launch.py\narguments: [a, b]\n', '`arguments` must be names'),
        ('base: study\nsensor: {}\n', "unknown 'sensor', did you mean 'sensors'"),
        (
            'base: study\ndevices: {my_exo: {behaviour: []}}\n',
            "devices.my_exo: unknown 'behaviour', did you mean 'behaviors'",
        ),
        ('base: study\ndevices: {other: {}}\n', 'devices.other needs `package`'),
        ('base: study\ndevices: {my_exo: {start: []}}\n', 'must have safety_controller'),
        (
            'base: study\ndevices: {my_exo: {power_at_start: "on"}}\n',
            'my_exo.power_at_start must be true or false',
        ),
        ('base: study\ndevices: {my_exo: {off_after_stop: -2}}\n', 'must be a time in seconds'),
        ('base: study\ndevices: {my_exo: {off_after_stop: true}}\n', 'must be a time in seconds'),
        ('base: study\nsensors: {emg: {executable: ""}}\n', 'sensors.emg needs `executable`'),
        ('base: study\nhuman: [emgs]\n', "`human`: unknown 'emgs', did you mean 'emg'"),
        ('base: study\nhuman: [{gait: {package: x}}]\n', 'human: gait needs `executable`'),
        ('base: study\nhuman: [{gait: {executable: x}}]\n', 'human: gait needs `package`'),
        ('base: study\nhuman: [{gait: {pkg: x}}]\n', "gait: unknown 'pkg'"),
        (
            'base: study\nhuman: [{model: {package: x, executable: x}}]\n',
            'the body model of HORUS cannot be replaced',
        ),
        ('base: study\nprotocols: {start: Home}\n', '`protocols.start` must be a list'),
        ('base: study\nprotocols: {start: [Home: {need: []}]}\n', "did you mean 'needs'"),
        (
            'base: study\nprotocols: {start: [Home: {record: "no"}]}\n',
            'Home.record must be true or false',
        ),
        ('base: study\nsettings: {emg: {}}\n', 'emg is not the full name of a node'),
        ('base: study\nsettings: {/sensors/emg: {}}\n', '/sensors/emg is a driver: .* `config`'),
        ('base: study\nsensors: {emg: {remap: {a: b}}}\n', 'b is not the full name of a topic'),
        ('base: study\nsensors: {emg: {lifecycle: "no"}}\n', 'lifecycle must be true or false'),
        ('base: study\nsensors: {emg: {buttons: [~/a]}}\n', 'buttons must be names'),
        ('base: study\nsensors: {emg: {buttons: {A: {hint: x}}}}\n', 'A needs `service`'),
        ('base: study\nsensors: {emg: {buttons: {A: zero}}}\n', 'zero is not ~/<name>, or'),
        (
            'base: study\nsensors: {emg: {buttons: {A: {service: ~/a, ask: true}}}}\n',
            "A: unknown 'ask'",
        ),
        (
            'base: study\nsensors: {person: {buttons: {A: ~/a}}}\n',
            'which node .* such as /sensors/imus/calibrate',
        ),
    ],
)
def test_a_wrong_file_is_refused_with_the_reason(package, text, reason):
    with pytest.raises(ValueError, match=reason):
        write(package, 'wrong', text)


@pytest.mark.parametrize(
    ('text', 'reason'),
    [
        ('sensors: {emg: {config: no.yaml}}', 'sensors.emg.config: there is no file .*no.yaml'),
        ('sensors: {emg: {config: package.xml}}', 'cannot be read|is not a settings file'),
        (
            'sensors: {emg: {remap: {~/joints: /human/joint_states}}}\nhuman: [joint_angles]',
            'sensors.emg gives /human/joint_states, and so does joint_angles',
        ),
        ('devices: {my_exo: {package: no_such_package}}', "'no_such_package' is not installed"),
        ('devices: {my_exo: {simulation: no_simulator}}', "'no_simulator' is not installed"),
        ('sensors: {emg: {package: no_driver}}', "'no_driver' is not installed"),
        ('human: [{gait: {package: no_such, executable: x}}]', "'no_such' is not installed"),
        ('devices: {my_exo: {description: no.urdf}}', 'description: there is no file .*no.urdf'),
        ('protocols: {files: [no.xml]}', '`protocols.files`: there is no file .*no.xml'),
        ('settings: {/a: {b: $(env HOME)}}', 'only .*find-pkg-share <package>. works'),
    ],
)
def test_what_is_not_there_is_said_before_the_start(package, text, reason):
    setup = write(package, 'wrong', f'base: study\n{text}\n')
    with pytest.raises(ValueError, match=reason):
        setup.plan()


def test_the_name_of_a_file_is_the_name_of_its_setup(package):
    with pytest.raises(ValueError, match='in its name'):
        write(package, 'f g', DEVICE)


def test_a_setup_can_have_its_own_launch_file(tmp_path):
    (tmp_path / 'exo.yaml').write_text(LAUNCH)
    setup = setups.read(tmp_path / 'exo.yaml')
    assert setup.command() == [
        *('ros2', 'launch', 'my_package', 'my.launch.py'),
        'hw:=loopback',
        'web:=false',  # as launch reads it, not as Python writes it
        'rate:=2.5',
    ]
    with pytest.raises(ValueError, match='its own launch file'):
        setup.plan()


def test_the_setups_of_several_folders_are_found_also_next_to_a_wrong_file(tmp_path):
    first, second = tmp_path / 'first', tmp_path / 'second'
    first.mkdir()
    second.mkdir()
    (first / 'exo.yaml').write_text(LAUNCH)
    (first / 'wrong.yaml').write_text('title: nothing in it\n')
    (first / 'notes.txt').write_text('not a setup')
    (second / 'exo.yaml').write_text('launch: other/other.launch.py\n')  # the name is taken
    (second / 'real.yaml').write_text('launch: device/device.launch.py\n')
    found, problems = setups.find([first, second, tmp_path / 'missing'])
    assert sorted(found) == ['exo', 'real']
    assert found['exo'].launch == 'my_package/my.launch.py'
    assert len(problems) == 2
    assert any('wrong.yaml' in problem for problem in problems)
    assert any('already a setup exo' in problem for problem in problems)


def test_a_setup_is_found_by_its_file_or_by_its_name(package, monkeypatch):
    path = package / 'setups' / 'study.yaml'
    assert setups.get(str(path)).name == 'study'
    monkeypatch.setattr(setups, 'folders', lambda: [package / 'setups'])
    assert setups.get('study').path == path
    with pytest.raises(ValueError, match="there is no setup 'other': there is study"):
        setups.get('other')
    (package / 'setups' / 'other.yaml').write_text('title: nothing in it\n')
    with pytest.raises(ValueError, match='needs `devices`'):  # there is one, and it is wrong
        setups.get('other')


def test_a_driver_has_its_own_settings_file(package, tmp_path):
    file = tmp_path / 'driver.yaml'
    file.write_text(DRIVER)
    remap = '{~/joint_states: /human/joint_states}'
    setup = write(
        package, 'own', f'base: study\nsensors: {{emg: {{config: {file}, remap: {remap}}}}}\n'
    )
    plan = setup.plan()
    emg, person = plan.sensors
    assert (emg.config, person.config) == (file, None)
    assert emg.remap == {'~/joint_states': '/human/joint_states'}
    assert '/sensors/emg' not in plan.parameters  # HORUS gives it nothing

    kept, settings = setup_snapshot.write(setup, plan)
    try:
        assert 'abc' not in settings.read_text()
        copy = (kept.parent / 'used' / 'sensors' / 'emg.yaml').read_text()
        assert yaml.safe_load(copy)['/**']['ros__parameters'] == {
            'size': 'L',
            'limit': 0.001,
            # what the name says is a key is not in a trial
            'api': {
                'key': setup_snapshot.HIDDEN,
                'key_period': setup_snapshot.HIDDEN,
                'keyboard': True,
            },
            'left': {'address': '00:11', 'Token': setup_snapshot.HIDDEN},
        }
        assert setups.read(kept).plan() == plan  # and the driver still gets it, from its own file
    finally:
        shutil.rmtree(kept.parent)


@pytest.mark.parametrize(
    ('node', 'fits'),
    [
        ('/**', True),
        ('/sensors/emg', True),
        ('/sensors/*', True),
        ('/**/emg', True),
        ('sensors: {emg', True),  # a namespace with its nodes in it
        ('emg', False),  # without its namespace, which ROS passes over and says nothing
        ('/*', False),
        ('/sensors/emg_node', False),
    ],
)
def test_settings_that_ros_would_not_give_to_the_driver_are_refused(package, node, fits):
    end = '}' if '{' in node else ''
    text = f'{node}: {{ros__parameters: {{size: L}}}}{end}\n'
    (package / 'driver.yaml').write_text(text)
    config = f'{package}/driver.yaml'
    setup = write(package, 'own', f'base: study\nsensors: {{emg: {{config: {config}}}}}\n')
    if fits:
        assert setup.plan()
        return
    with pytest.raises(ValueError, match=r'the driver is /sensors/emg here: .* /\*\*'):
        setup.plan()


@pytest.fixture(name='study')
def fixture_study(package, tmp_path):
    """Make a setup with a subject S01, who has a driver file and a length of their own."""
    (tmp_path / 'own.yaml').write_text(DRIVER)
    data = tmp_path / 'data'
    store = DataStorage(data)
    for name in ('S01', 'S02'):
        store.create(name)
    uses = f'uses: {{emg: {tmp_path}/own.yaml, my_exo: {{side: right}}, boots: x.yaml}}\n'
    (store.subjects / 'S01' / 'subject.yaml').write_text(uses)
    return write(package, 'for_people', f'base: study\nsettings: {{/**: {{data_root: {data}}}}}\n')


def test_a_node_about_the_person_that_horus_does_not_have(package):
    """It comes up in its place of the list, and one can take the place of a node of HORUS."""
    human = (
        'base: study\nhuman:\n'
        '  - {gait: {package: horus_launcher, executable: gait_node, remap: {angles: /human/x}}}\n'
        '  - imus\n'
        '  - {emg: {package: horus_launcher, executable: my_emg}}\n'
        'settings: {/human/gait: {small: 2}}\n'
    )
    setup = write(package, 'own_node', human)
    plan = setup.plan()
    gait, imus, emg = plan.human.values()
    assert (gait.package, gait.executable) == ('horus_launcher', 'gait_node')
    assert gait.remap == {'angles': '/human/x'}
    assert (imus.executable, emg.executable) == ('imu', 'my_emg')
    given = {node: one['ros__parameters'] for node, one in plan.parameters.items()}
    nodes = given['/horus/lifecycle_manager']['node_names']
    assert [one for one in nodes if one.startswith('/human')] == [
        '/human/gait',
        '/human/imus',
        '/human/emg',
    ]
    assert given['/human/gait'] == {'small': 2} and plan.unused == []

    kept, _ = setup_snapshot.write(setup, plan)
    try:
        assert setups.read(kept).plan() == plan
    finally:
        shutil.rmtree(kept.parent)


def test_a_setup_is_started_with_what_the_subject_uses(study, tmp_path):
    assert subjects.known(study) == (['S01', 'S02'], '')
    worn, name, others = subjects.choose(study, 'S01')
    assert (name, others) == ('S01', ['boots'])  # which this setup does not have
    plan = worn.plan()
    assert plan.sensors[0].config == tmp_path / 'own.yaml'
    assert plan.devices[0].arguments == {'side': 'right', 'headless': 'true'}
    assert study.plan().devices[0].arguments['side'] == 'left'  # the setup itself did not change

    kept, _ = setup_snapshot.write(worn, plan)
    try:
        parts = yaml.safe_load((kept.parent / 'used' / 'parts.yaml').read_text())
        assert parts['own']['my_exo'] == {'side': 'left', 'headless': True}
        assert parts['started_with']['my_exo'] == {'side': 'right', 'headless': True}
        assert setups.read(kept).plan() == plan  # as it ran, with nobody to choose
    finally:
        shutil.rmtree(kept.parent)


def test_without_a_name_the_subject_is_the_one_of_the_last_time(study):
    assert subjects.choose(study)[1] == ''
    subjects.select(study, 'S01')
    assert subjects.known(study)[1] == 'S01'
    worn, name, _ = subjects.choose(study)
    assert (name, worn.content['devices']['my_exo']['arguments']['side']) == ('S01', 'right')
    worn, name, _ = subjects.choose(study, 'none')
    assert (name, worn) == ('', study)
    assert subjects.choose(study, 'S02')[0] == study  # who uses nothing special
    assert 'subject:=S02' in study.command('S02')


def test_a_subject_that_cannot_be_used_is_said_before_the_start(study, tmp_path):
    with pytest.raises(ValueError, match="there is no subject 'S03' in .*data"):
        subjects.choose(study, 'S03')
    assert subjects.choose(study, 'S03', create=True)[1] == 'S03'
    with pytest.raises(ValueError, match='letters, digits'):
        subjects.choose(study, '../x', create=True)
    file = tmp_path / 'data' / 'subjects' / 'S03' / 'subject.yaml'
    file.write_text('uses: {emg: no.yaml}\n')
    with pytest.raises(ValueError, match='there is no file .*no.yaml'):
        subjects.choose(study, 'S03')[0].plan()
    file.write_text('uses: {emg: {rate: 5}}\n')
    with pytest.raises(ValueError, match='emg is a sensor'):
        subjects.choose(study, 'S03')
    (tmp_path / 'own_launch.yaml').write_text(LAUNCH)
    with pytest.raises(ValueError, match='own launch file: select the subject when it runs'):
        subjects.choose(setups.read(tmp_path / 'own_launch.yaml'), 'S01')


def test_a_setup_that_runs_writes_everything_it_uses(package):
    more = 'base: study\nprotocols: {start: [Home]}\nsettings: {/human/imus: {small: 2}}\n'
    setup = write(package, 'more', more)
    kept, settings = setup_snapshot.write(setup, setup.plan())
    folder = kept.parent
    try:
        assert kept.name == 'more.yaml'
        parameters = yaml.safe_load(settings.read_text())
        assert parameters['/human/imus']['ros__parameters']['small'] == 2
        assert (folder / 'used' / 'trees' / 'study.xml').read_text() == '<root/>'
        # two files with one name are both there
        copies = sorted(file.name for file in (folder / 'used' / 'devices' / 'my_exo').iterdir())
        assert copies == ['package.xml', 'package_2.xml']
        versions = yaml.safe_load((folder / 'used' / 'versions.yaml').read_text())
        assert re.fullmatch(r'\d+\.\d+\.\d+ \S+', versions['horus_launcher'])  # with its commit
        assert re.fullmatch(r'\d+\.\d+\.\d+', versions['controller_manager'])
        # the file needs no base any more, and starts the same
        again = setups.read(kept)
        assert (again.name, again.plan()) == ('more', setup.plan())
    finally:
        shutil.rmtree(folder)
