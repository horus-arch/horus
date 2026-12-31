"""Writes everything that a setup runs with into one folder, as long as it runs.

    <folder>/<setup>.yaml            the setup, with what its base says and what the subject uses;
                                     it can be started again
    <folder>/used/parts.yaml         what the setup itself says of what a subject can replace, and
                                     what it was started with
    <folder>/used/settings.yaml      the parameters of every node of HORUS
    <folder>/used/versions.yaml      the version of each package, and the commit it is built from
    <folder>/used/devices/<device>/  the settings of its controllers and its behaviors
    <folder>/used/sensors/<name>.yaml  the settings of its driver, without its keys and passwords
    <folder>/used/trees/             the protocols

The nodes of HORUS read the settings there, and the session copies the folder into each trial. A
driver reads its own file.
"""

import os
from pathlib import Path
import re
import shutil
import tempfile
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from ament_index_python.resources import get_resource, get_resources
import yaml

from horus_launcher import setups
from horus_session.data_storage import PARTS

VERSION = 'horus_version'  # of the ament index: which source a package is built from
STOCK = [  # what every setup uses, and what does not say its commit
    'controller_manager',
    'horus_msgs',
    'human_msgs',
    'robot_state_publisher',
]
SECRET = re.compile(  # a word of the name of a setting whose value nobody else may read
    r'(^|[_.])(key|apikey|token|password|secret|credentials?|licen[cs]e)([_.]|$)', re.IGNORECASE
)
HIDDEN = 'not kept'  # stands in the copy for such a value


class Writer(yaml.SafeDumper):
    """Writes a settings file as ROS reads it: without references between its parts."""

    def ignore_aliases(self, _data):
        """Write everything out."""
        return True


def _dump(content, file):
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(yaml.dump(content, Dumper=Writer, sort_keys=False, allow_unicode=True))


def _copy(files, folder):
    """Copy files into a folder. One with the name of another gets a number."""
    folder.mkdir(parents=True, exist_ok=True)
    for file in map(Path, files):
        target, count = folder / file.name, 1
        while target.exists():
            count += 1
            target = folder / f'{file.stem}_{count}{file.suffix}'
        shutil.copyfile(file, target)


def without_secrets(settings):
    """Give settings with the value hidden where the name says that it is a key or a password."""
    if not isinstance(settings, dict):
        return settings
    return {
        name: HIDDEN if SECRET.search(str(name)) else without_secrets(value)
        for name, value in settings.items()
    }


def versions(packages):
    """Give the version of some packages and of everything of HORUS, by name.

    A package that calls horus_package() also has the commit that it is built from, with `-dirty`
    when files were changed after it.
    """
    found = {name: get_resource(VERSION, name)[0].strip() for name in get_resources(VERSION)}
    for package in packages:
        if package not in found:
            manifest = Path(get_package_share_directory(package)) / 'package.xml'
            found[package] = ElementTree.parse(manifest).findtext('version', '').strip()  # noqa: S314
    return {'ros': os.environ.get('ROS_DISTRO', ''), **dict(sorted(found.items()))}


def write(setup, plan):
    """Write the folder. Return the file of the setup in it, and the one of the settings."""
    folder = Path(tempfile.mkdtemp(prefix=f'horus_{setup.name}_'))
    used = folder / 'used'
    _dump(setup.whole(), folder / f'{setup.name}.yaml')
    _dump({'own': setup.own, 'started_with': setup.parts()}, used / PARTS)
    _dump(plan.parameters, used / 'settings.yaml')
    for device in plan.devices:
        _copy([*device.controllers, *device.behaviors], used / 'devices' / device.name)
    for sensor in plan.sensors:
        if sensor.config is not None:
            settings = setups.settings_of(sensor.config, f'sensors.{sensor.name}.config')
            _dump(without_secrets(settings), used / 'sensors' / f'{sensor.name}.yaml')
    _copy(plan.trees, used / 'trees')
    _dump(versions([*STOCK, *plan.packages]), used / 'versions.yaml')
    return folder / f'{setup.name}.yaml', used / 'settings.yaml'
