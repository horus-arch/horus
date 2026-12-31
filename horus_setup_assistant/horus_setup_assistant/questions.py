"""The questions of `horus new`: every one has an answer already, and Enter takes it."""

from pathlib import Path
import subprocess

from horus_setup_assistant import device_model
from horus_setup_assistant import device_package as devices

STATES = {
    'new': 'new',
    'same': 'as it is',
    'changed': 'made again',
    'by hand': 'changed by hand: it stays',
    'behind': 'changed by hand: it stays, and DOES NOT FIT your answers',
}


def _ask(question, answer='', check=None):
    """Ask until `check` takes the answer. It returns the value, or raises ValueError."""
    while True:
        shown = f' [{answer}]' if answer not in ('', None) else ''
        said = input(f'{question}{shown}: ').strip() or str(answer if answer is not None else '')
        try:
            return check(said) if check else said
        except ValueError as error:
            print(f'  {error}')


def _one_of(*names):
    def check(said):
        found = [name for name in names if name.startswith(said.lower())]
        if not said or len(found) != 1:
            raise ValueError(f'one of: {", ".join(names)}')
        return found[0]

    return check


def _name(what, taken=()):
    def check(said):
        if not devices.NAME.fullmatch(said):
            raise ValueError(f'{what} has small letters, digits and _, such as my_exo')
        if said in taken:
            raise ValueError(f'there is a {said} already')
        return said

    return check


def _above_zero(said):
    try:
        value = float(said)
    except ValueError:
        value = 0.0
    if value <= 0.0:
        raise ValueError('a number above zero')
    return value


def _torque(said):
    if said == devices.KEEP:
        return said
    try:
        return float(said)
    except ValueError:
        raise ValueError(f'a torque [Nm], or {devices.KEEP}') from None


def _pose(device, described):
    """Read `joint=angle joint=angle`."""
    limits = {name: one.limits for name, one in devices.of_model(device, described).items()}

    def check(said):
        pose = {}
        for one in said.split():
            name, _, angle = one.partition('=')
            if name not in limits:
                raise ValueError(f"no joint '{name}': {', '.join(limits)}")
            try:
                pose[name] = float(angle)
            except ValueError:
                raise ValueError(f"'{one}' is not <joint>=<angle in rad>") from None
            low, high = limits[name]['lower'], limits[name]['upper']
            if not low <= pose[name] <= high:
                raise ValueError(f'{name} goes from {low} to {high}')
        return pose

    return check


def _git(what):
    """Give the name or the address that git has, which most people have set."""
    try:
        done = subprocess.run(
            ['git', 'config', '--get', f'user.{what}'], capture_output=True, text=True, check=False
        )
    except OSError:
        return ''
    return done.stdout.strip()


def _ask_joints(device, described):
    print('\nThe joints. HORUS calls a joint <side>_<joint>_<plane>, such as right_knee_sagittal.')
    before = {one.urdf: name for name, one in device.joints.items()}
    if described.controlled:
        moved = [name for name, joint in described.joints.items() if joint.commands]
    else:
        names = list(described.joints)
        print(f'  {len(names)} joints move: {", ".join(names)}')

        def check(said):
            chosen = [name.strip() for name in said.replace(',', ' ').split()]
            wrong = [name for name in chosen if name not in names]
            if wrong or not chosen:
                raise ValueError(f'names of the list, with a space between: {" ".join(wrong)}')
            return chosen

        asked = [name for name in names if name in before or name in device.joints]
        moved = _ask('Which ones have an actuator?', ' '.join(asked or names), check)
    joints, renamed = {}, {}
    for name in moved:
        # the name that it had in HORUS: a copy of the description has these already
        old = before.get(name) or (name if name in device.joints else None)
        suggested = old or device_model.suggest(described.joints[name])
        called = _ask(f'  {name} is', suggested or name, _name('a joint', joints))
        joints[called] = device.joints[old] if old else devices.Joint(name)
        if name != called:  # else the name that was given stays known
            joints[called].urdf = name
        if old:
            renamed[old] = called
    for title, pose in device.poses.items():  # the poses follow a joint to its new name
        device.poses[title] = {
            renamed.get(name, name): angle
            for name, angle in pose.items()
            if name in renamed or name not in device.joints
        }
    device.joints = joints


def _ask_command(device, described):
    print('\nHow the driver takes a command. In torque a joint gives way when the person pushes.')
    chosen = _ask('position or effort (torque)', device.command, _one_of(*devices.COMMANDS))
    device.command = chosen
    if not device.torque:
        print('  After a stop, and between behaviors, each joint keeps its position.')
        return
    print(
        '  What a joint in torque gets when no behavior moves it. At 0 it is free, and a raised\n'
        '  leg falls. With `keep` the last torque stays.'
    )
    device.on_idle = _ask('  while no behavior moves it [Nm]', device.on_idle, _torque)
    device.on_stop = _ask('  after a stop [Nm]', device.on_stop, _torque)
    print(
        '  How hard it goes to a position, and brakes. They depend on the actuator and the leg:\n'
        '  there is no answer to take. Try them without a person, from low to high. Too low, and\n'
        '  the weight of the leg keeps a joint from its pose: the behavior then fails.'
    )
    for name, one in device.joints.items():
        one.stiffness = _ask(f'  {name}: stiffness [Nm/rad]', one.stiffness, _above_zero)
        one.damping = _ask(f'  {name}: damping [Nm s/rad]', one.damping, _above_zero)


def _ask_driver(device, described):
    if described.controlled:
        print('\nThe description has its ros2_control part, with the driver. It stays as it is.')
    else:
        print('\nThe driver, as ros2_control names it. Until there is one, its mock.')

        def check(said):
            if not all(said.partition('/')):
                raise ValueError('<package>/<class>')
            return said

        device.driver = _ask('driver', device.driver, check)
    device.rate = int(_ask('rate of the control loop [Hz]', device.rate, _above_zero))


def _ask_poses(device, described):
    print('\nThe poses. Each is a behavior and a protocol: home, and others such as sit.')
    print('  As <joint>=<angle in rad>, with a space between. A joint without one is at zero.')

    def written(pose):
        return ' '.join(f'{name}={angle}' for name, angle in device.poses[pose].items())

    for name in list(device.poses):
        device.poses[name] = _ask(f'  {name}', written(name), _pose(device, described))
    while True:
        name = _ask('  another pose (its name, or Enter)', '', lambda said: said)
        if not name:
            return
        try:
            _name('a pose', [*device.poses, 'manual'])(name)
        except ValueError as error:
            print(f'  {error}')
            continue
        device.poses[name] = _ask(f'  {name}', '', _pose(device, described))


def _ask_all(device, described):
    device.title = _ask('What the operator reads', device.title)
    _ask_joints(device, described)
    _ask_command(device, described)
    _ask_driver(device, described)
    _ask_poses(device, described)
    print('\nFor package.xml.')
    device.author = _ask('author', device.author)
    device.email = _ask('email', device.email)
    device.license = _ask('license', device.license)


def _notes(device, described):
    """Say what works, but is probably not what was meant."""
    found = [
        device_model.remark(joint, name)
        for name, joint in devices.of_model(device, described).items()
    ]
    found += [
        f'the mesh {mesh} is in no installed package: other computers do not find it'
        for mesh in described.loose
    ]
    if device.torque and device.driver == devices.MOCK and not described.controlled:
        found.append('its mock has no physics: a torque moves nothing, so the behaviors will fail')
    return [one for one in found if one]


def _begin(source, into, arguments, asks):
    """Find out what was given: a description, answers, or the package of a device."""
    source = Path(source).expanduser()
    if source.is_dir():
        if not (source / devices.ANSWERS).is_file():
            raise ValueError(f'{source} was not made by `horus new`: it has no {devices.ANSWERS}')
        source, into = source / devices.ANSWERS, source.resolve().parent
    if source.suffix in ('.yaml', '.yml'):
        device = devices.load(source)
        device.arguments |= arguments
        path = devices.find(device.model, source.parent)
        return device, device_model.read(path, device.arguments), into
    described = device_model.read(source, arguments)
    device = devices.suggest(described)
    if asks:
        name = _ask('Name of the device', device.name, _name('the name of a device'))
        device = devices.suggest(described, name)
    old = Path(into).expanduser() / device.name / devices.ANSWERS
    if old.is_file():  # a new version of the description: everything else stays
        print(f'{old.parent} is there: its answers are taken.')
        before = devices.load(old)
        before.model, before.arguments = device.model, arguments
        return before, described, into
    device.arguments = arguments
    device.author, device.email = _git('name') or device.author, _git('email') or device.email
    return device, described, into


def new(source, into='.', yes=False, overwrite=False, arguments=None):
    """Make the package of a device, or make it again. Raise ValueError with what is wrong.

    `source` is a URDF or xacro file, a file with answers, or a package that this made. With `yes`
    nothing is asked: what the source does not say gets its usual answer.
    """
    try:
        device, described, into = _begin(source, into, dict(arguments or {}), not yes)
        if not yes:
            _ask_all(device, described)
        package = devices.Package(device, described, Path(into).expanduser())
        print(f'\n{package.folder.resolve()}')
        for place in package.files:
            state = package.state(place)
            made = state in devices.MINE and overwrite
            print(f'  {place:<40}{"made again, your changes go" if made else STATES[state]}')
        for note in _notes(device, described):
            print(f'  note: {note}')
        if not yes and _ask('Write them?', 'yes', _one_of('yes', 'no')) == 'no':
            return None
    except EOFError:
        raise ValueError('nobody answers here: add --yes, or give a file with answers') from None
    behind = [place for place in package.files if package.state(place) == 'behind']
    package.write(overwrite)
    if behind and not overwrite:
        print(
            f'\n{", ".join(behind)}: YOU changed it, so it was not made again, and it lacks what '
            'changed in the answers. Change it by hand too, or add --overwrite: your changes go.'
        )
    print(
        '\nBuild it, and start it:\n'
        f'  colcon build --packages-select {device.name} && source install/setup.bash\n'
        f'  ros2 launch horus_bringup setup.launch.py setup:={device.name}\n'
        f'  horus actuators {device.name} on && horus run Home        # in another terminal'
    )
    return package.folder
