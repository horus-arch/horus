"""The setups that can be started: each is one file that says what HORUS runs.

    <share of a package>/setups/<name>.yaml

    title: My exoskeleton
    description: The exoskeleton of our lab, with EMG.
    devices:
      my_exo:
        package: my_exo                  # its files are found by their usual names
        power_at_start: false            # the operator switches the actuators on
        off_after_stop: 5.0              # [s] after a stop they go off; without it: never
    sensors:
      emg: {package: my_emg_driver, executable: driver, config: config/emg.yaml}
    human: [model, emg]                  # the nodes about the person that it needs
    protocols:
      files: [trees/study.xml]
      start: [Home, Walk]
    settings:                            # of the nodes of HORUS, only what differs
      /human/emg: {source: /sensors/emg/emg}

Without `devices` it only has sensors, to record a person. A setup that names a `launch` file
instead is started with that file. A package says that it has setups by the resource `horus_setups`
of the ament index. Nothing here knows ROS nodes: it reads the files, and says what is wrong with
them. `setup.launch.py` starts them.
"""

import copy
from dataclasses import dataclass, field, replace
import difflib
import math
from pathlib import Path
import re

from ament_index_python import get_resources
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
import yaml

from horus_human_description import subject_file as subjects_file

RESOURCE = 'horus_setups'  # of the ament index: the packages that have setups
FOLDER = 'setups'  # in the share folder of such a package

# What a setup, a device, a sensor, the protocols and one protocol can say.
SETUP = (
    'title description base launch arguments devices sensors human protocols settings'
).split()
DEVICE = (
    'package description arguments controllers start load behaviors calibration simulation '
    'power_at_start off_after_stop'
).split()
SENSOR = ['package', 'executable', 'nodes', 'config', 'remap', 'lifecycle', 'buttons']
BUTTON = ['service', 'hint', 'confirm']  # for the operator: a service that a driver offers
OWN = ['package', 'executable', 'remap']  # a node about the person that HORUS does not have
PROTOCOLS = ['files', 'start']
PROTOCOL = ['needs', 'recovery', 'record']
# The nodes about the person that HORUS has: (package, executable). A setup can name others.
HUMAN = {
    'model': ('horus_human_description', 'human_model'),
    'emg': ('horus_human', 'emg'),
    'imus': ('horus_human', 'imu'),
    'joint_angles': ('horus_estimators', 'joint_angles'),
    'body_pose': ('horus_estimators', 'body_pose'),
}
SESSION = '/horus/session'  # the node that keeps the subjects
DATA = '~/horus_data'  # folder of the subjects, when the setup names no other
JOINTS = '/human/joint_states'  # of the node `joint_angles`, or of a sensor that measures them
SAFETY = 'safety_controller'  # the only one that writes to the hardware
NEVER = 'never'  # of `off_after_stop`: the actuators stay on


class Loader(yaml.SafeLoader):
    """Reads numbers as ROS does: 1e-3 is one, which YAML for Python takes for a text."""


Loader.add_implicit_resolver(
    'tag:yaml.org,2002:float',
    re.compile(r'^[-+]?[0-9]+(\.[0-9]*)?[eE][-+]?[0-9]+$'),
    list('-+0123456789'),
)


# -- What a setup starts ------------------------------------------------------------------------


@dataclass
class Device:
    """One device, under /devices/<name>."""

    name: str
    description: Path  # read with xacro
    arguments: dict  # of the description
    controllers: list  # settings files of the controller manager and of the controllers
    start: list  # controllers that are started, in this order
    load: list  # controllers that are only loaded: a behavior switches them on
    behaviors: list  # settings files of its generator server
    simulation: str  # package with its own ros2_control_node and clock, empty for a real device
    power_at_start: bool  # the actuators are on when it has started
    off_after_stop: float  # so long after a stop the actuators go off [s], negative: never


@dataclass
class Sensor:
    """One program with the drivers of sensors, under /sensors."""

    name: str
    package: str
    executable: str
    nodes: list  # that the program has. Empty: one, with the name of the sensor
    config: Path | None  # the settings file of the driver, None: what its program starts with
    remap: dict  # topics that it publishes under another name
    lifecycle: bool  # false: HORUS starts its program, and does not manage it


@dataclass
class Human:
    """One node about the person, /human/<name>. All but `model` are lifecycle nodes."""

    package: str
    executable: str
    remap: dict = field(default_factory=dict)  # topics that it reads or publishes by another name


@dataclass
class Plan:
    """Everything that a setup starts, with every name and file checked."""

    devices: list
    sensors: list
    human: dict  # the nodes about the person, by name
    trees: list  # files with the protocols
    packages: list  # of the devices, their simulations, the sensors, and the nodes of others
    parameters: dict  # by node of HORUS, as in a settings file of ROS
    unused: list  # nodes with settings that this setup does not start

    @property
    def simulated(self):
        """Whether a simulation gives the time."""
        return any(device.simulation for device in self.devices)


@dataclass
class Setup:
    """One setup: what it is called, and what its file says."""

    name: str  # the name of its file, which the operator's choice uses
    title: str  # for people
    description: str  # for people, one sentence
    path: Path  # its file
    launch: str = ''  # <package>/<launch file>, for a setup that has its own
    arguments: dict = field(default_factory=dict)  # of that launch file, by name
    content: dict = field(default_factory=dict)  # the file, with what its base says
    own: dict = field(default_factory=dict)  # what a subject can replace, as the file says it

    @property
    def data_root(self):
        """Folder of the subjects of this setup."""
        settings = _packages(self.content.get('settings', {}), str(self.path))
        fitting = [node for node in settings if _fits(node, SESSION)]
        fitting.sort(key=lambda node: node == SESSION)  # what is said for this node alone wins
        said = [settings[node]['data_root'] for node in fitting if 'data_root' in settings[node]]
        return [DATA, *said][-1]

    def parts(self):
        """Give what a subject can replace: the file of a sensor, the arguments of a device."""
        return {
            **{name: one.get('config') or '' for name, one in self.content['sensors'].items()},
            **{name: one['arguments'] for name, one in self.content['devices'].items()},
        }

    def for_subject(self, used):
        """Give this setup with what a subject uses, by the names of its sensors and devices.

        Raise ValueError when that cannot be used.
        """
        content = copy.deepcopy(self.content)
        for name, value in subjects_file.gets(self.own, used).items():
            if isinstance(value, dict):
                content['devices'][name]['arguments'] = value
            elif value:
                content['sensors'][name]['config'] = value
        return replace(self, content=content)

    def command(self, subject=''):
        """Give the command that starts this setup."""
        if self.launch:
            arguments = [f'{name}:={value}' for name, value in self.arguments.items()]
            return ['ros2', 'launch', *self.launch.split('/', 1), *arguments]
        arguments = [f'setup:={self.path}']
        if subject:
            arguments.append(f'subject:={subject}')
        return ['ros2', 'launch', 'horus_launcher', 'setup.launch.py', *arguments]

    def whole(self):
        """Give the content of a file that says all of it, without a base."""
        content = copy.deepcopy(self.content)
        content['protocols']['start'] = [
            {name: values} if values else name
            for name, values in content['protocols']['start'].items()
        ]
        content['human'] = [
            {name: values} if values else name for name, values in content['human'].items()
        ]
        return content

    def plan(self):
        """Say what it starts. Raise ValueError with the reason when something is not there."""
        if self.launch:
            raise ValueError(f'{self.path}: it has its own launch file, {self.launch}')
        content = _packages(copy.deepcopy(self.content), str(self.path))
        devices = [_device(name, given) for name, given in content['devices'].items()]
        sensors = [_sensor(name, given) for name, given in content['sensors'].items()]
        human = {
            name: Human(**given) if given else Human(*HUMAN[name])
            for name, given in content['human'].items()
        }
        gives = [f'sensors.{one.name}' for one in sensors if JOINTS in one.remap.values()]
        if gives and 'joint_angles' in human:
            raise ValueError(
                f'{gives[0]} gives {JOINTS}, and so does joint_angles: '
                'take joint_angles out of `human`'
            )
        packages = [
            *(device['package'] for device in content['devices'].values()),
            *(device.simulation for device in devices if device.simulation),
            *(sensor.package for sensor in sensors),
            *(given['package'] for given in content['human'].values() if given),
        ]
        for package in packages:
            _share(package)
        trees = [_there('/', file, '`protocols.files`') for file in content['protocols']['files']]
        parameters = _parameters(content, devices, sensors, trees)
        nodes = _nodes(devices, sensors, human)
        unused = [node for node in content['settings'] if node not in nodes and '*' not in node]
        return Plan(devices, sensors, human, trees, packages, parameters, unused)


# -- Reading a file -----------------------------------------------------------------------------


def read(path):
    """Read the file of a setup. Raise ValueError with the reason when it is not one."""
    path = Path(path).expanduser().absolute()
    name = path.stem
    if re.fullmatch(r'[A-Za-z0-9_-]{1,64}', name) is None:
        raise ValueError(f'{path}: a setup has letters, digits, "_" and "-" in its name')
    try:
        content = _load(path, [])
        launch = str(content.get('launch') or '')
        if launch and content.get('devices'):
            raise ValueError('it has `devices`, or its own `launch` file, not both')
        if launch and not all(launch.partition('/')):
            raise ValueError('`launch` must be <package>/<launch file>')
        if not launch:
            _normalize(content)
    except ValueError as problem:
        raise ValueError(f'{path}: {problem}') from problem
    setup = Setup(
        name=name,
        title=str(content.get('title') or name),
        description=str(content.get('description') or ''),
        path=path,
        launch=launch,
        arguments=_written(_names(content.get('arguments'), '`arguments`')),
        content=content,
    )
    return setup if launch else replace(setup, own=copy.deepcopy(setup.parts()))


def _load(path, seen):
    """Read a file, and put it over the setup that it names as its `base`."""
    if path in seen:
        raise ValueError(f'the setup {path.stem} is its own base')
    try:
        content = yaml.load(path.read_text(), Loader)  # noqa: S506, a safe loader
    except (OSError, yaml.YAMLError) as problem:
        raise ValueError(f'{path.name} cannot be read: {problem}') from problem
    if not isinstance(content, dict):
        raise ValueError(f'{path.name} is not a setup')
    _known(content, SETUP, 'the setup')
    protocols = content.get('protocols')
    if isinstance(protocols, dict) and 'files' in protocols:
        # Now: a file is relative to the package of the setup that names it, also in a base.
        root = path.parent.parent if path.parent.name == FOLDER else path.parent
        files = _list(protocols['files'], '`protocols.files`')
        protocols['files'] = [str(_file(root, file)) for file in files]
    base = content.pop('base', None)
    if base is None:
        return content
    return merge(_load(_find(str(base), path.parent), [*seen, path]), content)


def _find(name, folder):
    """Find the file of a setup: by its path, or by its name next to another one or installed."""
    if name.endswith('.yaml'):
        return folder / name
    for where in (folder, *folders()):
        if (where / f'{name}.yaml').is_file():
            return where / f'{name}.yaml'
    raise ValueError(f"there is no setup '{name}' for its `base`")


def merge(below, above):
    """Put settings over others: names are merged, lists and values replaced, null takes away."""
    if not isinstance(below, dict) or not isinstance(above, dict):
        return above
    merged = {**below, **above}
    for name in below.keys() & above.keys():
        merged[name] = merge(below[name], above[name])
    return {name: value for name, value in merged.items() if value is not None}


def _normalize(content):
    """Check the form of every part, and fill in what is not given."""
    content['devices'] = _names(content.get('devices'), '`devices`')
    content['sensors'] = _names(content.get('sensors'), '`sensors`')
    if not content['devices'] and not content['sensors']:
        raise ValueError('it needs `devices` or `sensors`, or a `launch` file')
    for name, device in content['devices'].items():
        where = f'devices.{name}'
        device = content['devices'][name] = _names(device, where)
        _known(device, DEVICE, where)
        _needs(device, 'package', where)
        device.setdefault('description', f'urdf/{name}.urdf.xacro')
        device.setdefault('controllers', ['config/controllers.yaml'])
        device.setdefault('start', ['joint_state_broadcaster', SAFETY])
        device.setdefault('behaviors', ['config/behaviors.yaml'])
        for key in ('controllers', 'start', 'load', 'behaviors'):
            device[key] = _list(device.get(key), f'{where}.{key}')
        for key in ('arguments', 'calibration'):
            device[key] = _names(device.get(key), f'{where}.{key}')
        if SAFETY not in device['start']:
            raise ValueError(f'{where}.start must have {SAFETY}: nothing else may move a device')
        power = device.setdefault('power_at_start', False)
        device['power_at_start'] = _yes_or_no(power, f'{where}.power_at_start')
        time = device.setdefault('off_after_stop', NEVER)
        if time != NEVER and (type(time) not in (int, float) or not 0 <= time < math.inf):
            raise ValueError(f'{where}.off_after_stop must be a time in seconds, or {NEVER}')
    for name, sensor in content['sensors'].items():
        where = f'sensors.{name}'
        sensor = content['sensors'][name] = _names(sensor, where)
        _known(sensor, SENSOR, where)
        _needs(sensor, 'package', where)
        _needs(sensor, 'executable', where)
        sensor['nodes'] = _list(sensor.get('nodes'), f'{where}.nodes')
        sensor['remap'] = _remap(sensor, where)
        sensor['lifecycle'] = _yes_or_no(sensor.get('lifecycle', True), f'{where}.lifecycle')
        sensor['buttons'] = _buttons(name, sensor, f'{where}.buttons')
    content['human'] = _human(_list(content.get('human'), '`human`'))
    protocols = content['protocols'] = _names(content.get('protocols'), '`protocols`')
    _known(protocols, PROTOCOLS, '`protocols`')
    for key in PROTOCOLS:
        _needs(protocols, key, '`protocols`')
    protocols['start'] = _protocols(_list(protocols['start'], '`protocols.start`'))
    settings = content['settings'] = _names(content.get('settings'), '`settings`')
    for node, values in settings.items():
        if not node.startswith('/'):
            raise ValueError(f'settings: {node} is not the full name of a node, as /human/emg is')
        if node.startswith('/sensors/'):
            raise ValueError(
                f'settings: {node} is a driver: its settings are in its own file, '
                'which `config` of the sensor names'
            )
        settings[node] = _names(values, f'settings.{node}')


def _human(given):
    """Read the nodes about the person: {name: what is said of it}, in the order of the list.

    Nothing is said of a node that HORUS has. Any other one names its package, and one with the
    name of a node of HORUS takes its place.
    """
    human = _named(given, '`human`', OWN)
    for name, node in human.items():
        where = f'human: {name}'
        if not node:
            _known([name], list(HUMAN), '`human`')
            continue
        if re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', name) is None:
            raise ValueError(f'{where}: a node has letters, digits and "_" in its name')
        if name == 'model':
            raise ValueError(f'{where}: the body model of HORUS cannot be replaced')
        _needs(node, 'package', where)
        _needs(node, 'executable', where)
        node['remap'] = _remap(node, where)
    return human


def _protocols(given):
    """Read the protocols that can be started: {name: its settings}, in the order of the list."""
    protocols = _named(given, 'protocols.start', PROTOCOL)
    for name, settings in protocols.items():
        if 'record' in settings:
            _yes_or_no(settings['record'], f'protocols.start: {name}.record')
    return protocols


def _named(given, where, keys):
    """Read a list of names, some with settings: {name: its settings}, in the order of the list."""
    named = {}
    for one in given:
        name, settings = one, {}
        if isinstance(one, dict) and len(one) == 1:
            name, settings = next(iter(one.items()))
            settings = _names(settings, f'{where}: {name}')
            _known(settings, keys, f'{where}: {name}')
        if not isinstance(name, str):
            raise ValueError(f'{where}: {one} is not a name, or a name with its settings')
        named[name] = settings
    return named


def _remap(given, where):
    """Read the topics that get another name: {name in the program: full name}."""
    remap = _names(given.get('remap'), f'{where}.remap')
    for other in remap.values():
        if not str(other).startswith('/'):
            raise ValueError(f'{where}.remap: {other} is not the full name of a topic')
    return remap


def _buttons(sensor, given, where):
    """Read the buttons of a sensor: {what the operator reads: its service, hint and confirm}.

    A service is `~/calibrate`, which is private to the driver, or a full name. In a program with
    several nodes it has the full name, which says to which of them the button belongs.
    """
    buttons = {}
    for name, button in _names(given.get('buttons'), where).items():
        this = f'{where}.{name}'
        button = _names({'service': button} if isinstance(button, str) else button, this)
        _known(button, BUTTON, this)
        _needs(button, 'service', this)
        service = str(button['service'])
        nodes = [f'/sensors/{node}' for node in given['nodes']]
        if nodes and not any(service.startswith(f'{node}/') for node in nodes):
            raise ValueError(
                f'{this}: {service} does not say which node of the program has it: '
                f'write its full name, such as {nodes[0]}/calibrate'
            )
        if service.startswith('~/'):
            service = f'/sensors/{sensor}{service[1:]}'
        if not service.startswith('/'):
            raise ValueError(f'{this}: {service} is not ~/<name>, or the full name of a service')
        buttons[name] = {
            'service': service,
            'hint': str(button.get('hint') or ''),
            'confirm': _yes_or_no(button.get('confirm', False), f'{this}.confirm'),
        }
    return buttons


def _yes_or_no(given, where):
    """Give a value that is true or false. A text such as "false" would count as true."""
    if not isinstance(given, bool):
        raise ValueError(f'{where} must be true or false')
    return given


def _names(given, where):
    """Give settings by name, none when nothing is given."""
    if given is None:
        return {}
    if not isinstance(given, dict):
        raise ValueError(f'{where} must be names with their values')
    return {str(name): value for name, value in given.items()}


def _list(given, where):
    """Give a list, empty when nothing is given."""
    if given is None:
        return []
    if not isinstance(given, list):
        raise ValueError(f'{where} must be a list')
    return given


def _needs(given, key, where):
    """Refuse a part without something that has no default."""
    if not given.get(key):
        raise ValueError(f'{where} needs `{key}`')


def _known(given, names, where):
    """Refuse a name that means nothing: it is a mistake, and nobody would notice it."""
    for name in given:
        if name not in names:
            close = difflib.get_close_matches(str(name), names, 1)
            hint = f"did you mean '{close[0]}'?" if close else f'it can have {", ".join(names)}'
            raise ValueError(f"{where}: unknown '{name}', {hint}")


# -- From the file to what is started -----------------------------------------------------------


def _share(package):
    """Give the share folder of a package."""
    try:
        return Path(get_package_share_directory(package))
    except (PackageNotFoundError, ValueError) as problem:
        raise ValueError(f"the package '{package}' is not installed") from problem


def _packages(value, where):
    """Replace $(find-pkg-share <package>) in every text, as in a launch file."""
    if isinstance(value, dict):
        return {key: _packages(one, where) for key, one in value.items()}
    if isinstance(value, list):
        return [_packages(one, where) for one in value]
    if isinstance(value, str):
        found = re.sub(
            r'\$\(find-pkg-share ([^)]*)\)', lambda name: str(_share(name[1].strip())), value
        )
        if '$(' in found:
            raise ValueError(f'{where}: {value}: only $(find-pkg-share <package>) works here')
        return found
    return value


def _file(root, given):
    """Give the path of a file, which is relative to a folder unless it says otherwise."""
    given = str(given)
    return given if given.startswith('$(') else Path(root) / Path(given).expanduser()


def _there(root, given, where):
    """Give the path of a file that must exist."""
    path = Path(_file(root, given))
    if not path.is_file():
        raise ValueError(f'{where}: there is no file {path}')
    return path


def _device(name, given):
    """Find the files of a device."""
    root = _share(given['package'])
    where = f'devices.{name}'

    def files(key):
        return [_there(root, file, f'{where}.{key}') for file in given[key]]

    off = given['off_after_stop']
    return Device(
        name=name,
        description=_there(root, given['description'], f'{where}.description'),
        arguments=_written(given['arguments']),
        controllers=files('controllers'),
        start=given['start'],
        load=given['load'],
        behaviors=files('behaviors'),
        simulation=given.get('simulation') or '',
        power_at_start=given['power_at_start'],
        off_after_stop=-1.0 if off == NEVER else float(off),
    )


def _sensor(name, given):
    """Give one program with drivers, and find its settings file."""
    config = None
    if given.get('config'):
        where = f'sensors.{name}.config'
        config = _there(_share(given['package']), given['config'], where)
        nodes = [f'/sensors/{node}' for node in (given['nodes'] or [name])]
        entries = list(_entries(settings_of(config, where)))
        if not any(_fits(entry, node) for entry in entries for node in nodes):
            # ROS would say nothing, and start the driver without its settings
            raise ValueError(
                f'{where}: {config} has settings of {", ".join(entries) or "no node"}, and the '
                f'driver is {", ".join(nodes)} here: write them under /**, which is any node'
            )
    return Sensor(
        name=name,
        package=given['package'],
        executable=given['executable'],
        nodes=given['nodes'],
        config=config,
        remap=given['remap'],
        lifecycle=given['lifecycle'],
    )


def settings_of(file, where):
    """Read a settings file of ROS."""
    try:
        content = yaml.load(file.read_text(), Loader)  # noqa: S506, a safe loader
    except (OSError, yaml.YAMLError) as problem:
        raise ValueError(f'{where}: {file} cannot be read: {problem}') from problem
    if not isinstance(content, dict):
        raise ValueError(f'{where}: {file} is not a settings file of ROS')
    return content


def _entries(content, name=''):
    """Give the nodes that a settings file names. A namespace can be a level of its own."""
    for key, value in content.items():
        if key == 'ros__parameters':
            yield name
        elif isinstance(value, dict):
            yield from _entries(value, f'{name}/{str(key).strip("/")}')


def _fits(entry, node):
    """Whether an entry of a settings file is for a node: * is one name in it, ** is any."""
    any_name = {'*': '/[^/]+', '**': '(/[^/]+)*'}
    parts = [any_name.get(part, f'/{re.escape(part)}') for part in entry.split('/')[1:]]
    return re.fullmatch(''.join(parts), node) is not None


def _written(arguments):
    """Write values as launch and xacro read them: true, not True."""
    return {
        name: str(value).lower() if isinstance(value, bool) else str(value)
        for name, value in arguments.items()
    }


def _nodes(devices, sensors, human):
    """Give every node that can have settings in a setup: not a driver, nor one of ros2_control."""
    return [
        *_lifecycle(devices, [], human),
        *('/human/model', '/horus/supervisor', '/horus/session', '/horus/lifecycle_manager'),
    ]


def _lifecycle(devices, sensors, human):
    """Give the lifecycle nodes, in the order in which they are brought up."""
    return [
        # first the sensors, then what makes data about the person of them,
        *(
            f'/sensors/{node}'
            for one in sensors
            if one.lifecycle
            for node in (one.nodes or [one.name])
        ),
        *(f'/human/{node}' for node in human if node != 'model'),
        # then what each device measures, and last what moves it
        *(f'/devices/{device.name}/calibration' for device in devices),
        *(f'/devices/{device.name}/generator_server' for device in devices),
    ]


def _parameters(content, devices, sensors, trees):
    """Give the parameters of every node of HORUS: what is said once is filled in where it goes."""
    protocols = content['protocols']
    managed = _lifecycle(devices, sensors, content['human'])
    given = {
        # a list in a settings file of ROS cannot be empty
        **({'/**': {'devices': [device.name for device in devices]}} if devices else {}),
        '/horus/supervisor': {
            'tree_files': [str(file) for file in trees],
            'protocols': list(protocols['start']),
            **{name: values for name, values in protocols['start'].items() if values},
        },
        '/horus/lifecycle_manager': {'node_names': managed} if managed else {},
    }
    for device in devices:
        given[f'/devices/{device.name}/generator_server'] = {
            'start_controllers': device.start,
            'power_at_start': device.power_at_start,
            'off_after_stop': device.off_after_stop,
        }
    body = {'body': '/human/model/state'} if 'model' in content['human'] else {}
    for name, device in content['devices'].items():
        calibrations = device['calibration'] or {}
        values = {'calibrations': list(calibrations), **calibrations} if calibrations else {}
        if values or body:
            given[f'/devices/{name}/calibration'] = {**values, **body}
    parameters = merge(given, content['settings'])
    return {node: {'ros__parameters': values} for node, values in parameters.items()}


# -- The setups of the packages -----------------------------------------------------------------


def folders():
    """Give the setup folder of every package that says it has setups."""
    return [
        Path(get_package_share_directory(package)) / FOLDER
        for package in sorted(get_resources(RESOURCE))
    ]


def find(where):
    """Read every setup of some folders: (setups by name, what could not be read).

    The first setup of a name wins; a second one with that name is a problem.
    """
    setups, problems = {}, []
    for folder in where:
        for path in sorted(Path(folder).expanduser().glob('*.yaml')):
            try:
                setup = read(path)
            except ValueError as problem:
                problems.append(str(problem))
                continue
            if setup.name in setups:
                problems.append(f'{path}: there is already a setup {setup.name}')
            else:
                setups[setup.name] = setup
    return setups, problems


def get(name):
    """Read one setup: by the path of its file, or by its name in the installed packages."""
    if '/' in name or name.endswith('.yaml'):
        return read(name)
    setups, problems = find(folders())
    if name not in setups:
        broken = [problem for problem in problems if f'/{name}.yaml' in problem]
        names = ', '.join(sorted(setups)) or 'none'
        raise ValueError(broken[0] if broken else f"there is no setup '{name}': there is {names}")
    return setups[name]
