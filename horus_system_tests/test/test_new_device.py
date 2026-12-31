"""A device made by `horus new` runs as it was written: `how` is `position` or `torque`.

In position it is a small leg on the mock of ros2_control. In torque it is the simulated
exoskeleton, whose description stays in its own package, with the physics of MuJoCo.
"""

import atexit
import os
from pathlib import Path
import shutil
import tempfile
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import launch_testing.actions
import yaml

from horus_commander import Horus
from horus_setup_assistant import device_model
from horus_setup_assistant import device_package as devices

FOLDER = Path(tempfile.mkdtemp())
atexit.register(shutil.rmtree, FOLDER, ignore_errors=True)
KNEE = 'right_knee_sagittal'
LEG = """
<robot name="new_exo">
  <link name="new_exo_thigh"/><link name="new_exo_shank"/>
  <joint name="kneeR" type="revolute">
    <parent link="new_exo_thigh"/><child link="new_exo_shank"/><axis xyz="0 1 0"/>
    <limit lower="0.0" upper="1.7" velocity="2" effort="40"/>
  </joint>
</robot>
"""


def make(how):
    """Make the package, and put it where an installed one would be."""
    if how == 'torque':
        source = f'{get_package_share_directory("horus_sim")}/urdf/exo.urdf.xacro'
        arguments = {'hw': 'mujoco', 'headless': 'true'}
    else:
        source, arguments = FOLDER / 'leg.urdf', {}
        source.write_text(LEG)
    described = device_model.read(source, arguments)
    device = devices.suggest(described, 'new_exo')
    device.arguments = arguments
    if how == 'torque':
        device.command = 'effort'
        for name, joint in device.joints.items():
            joint.stiffness, joint.damping = (60.0, 2.0) if 'ankle' in name else (400.0, 30.0)
    device.poses = {'home': {KNEE: 0.1}, 'bend': {KNEE: 0.8}}
    share = FOLDER / 'install' / 'share'
    package = devices.Package(device, described, share)
    package.write()
    for kind in ('packages', 'horus_setups'):  # what its CMakeLists.txt does
        index = share / 'ament_index' / 'resource_index' / kind
        index.mkdir(parents=True)
        (index / 'new_exo').touch()
    if how == 'torque':  # the one line that is written by hand
        file = package.folder / 'setups' / 'new_exo.yaml'
        setup = yaml.safe_load(file.read_text())
        setup['devices']['new_exo']['simulation'] = 'mujoco_ros2_control'
        file.write_text(yaml.safe_dump(setup))
    os.environ['AMENT_PREFIX_PATH'] = f'{share.parent}:{os.environ["AMENT_PREFIX_PATH"]}'


def start(context):
    """Start its setup by its name, with a data folder of the test."""
    make(LaunchConfiguration('how').perform(context))
    file = FOLDER / 'test.yaml'
    file.write_text(f'base: new_exo\nsettings: {{/**: {{data_root: {FOLDER}/data}}}}\n')
    return [
        IncludeLaunchDescription(
            f'{get_package_share_directory("horus_bringup")}/launch/setup.launch.py',
            launch_arguments={'setup': str(file), 'web': 'false'}.items(),
        )
    ]


def generate_test_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('how', default_value='position'),
            OpaqueFunction(function=start),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestNewDevice(unittest.TestCase):
    def test_it_goes_to_its_poses_and_moves_by_hand(self):
        with Horus('test') as horus:
            horus.ready(60.0)
            self.assertEqual(sorted(horus.protocols), ['Bend', 'Home', 'Manual'])
            self.assertEqual(
                list(horus.state.actuators_off), ['new_exo']
            )  # until the operator does
            horus.device('new_exo').actuators_on()
            for protocol in ('Home', 'Bend', 'Home'):
                outcome = horus.run(protocol, timeout=30.0)
                self.assertTrue(outcome.succeeded, outcome.reason)
            with horus.program('new_exo') as legs:
                # here it keeps its pose after a behavior: after a protocol, nothing holds a
                # leg in torque. A spring without a gravity compensation sags under its weight.
                for behavior, angle in (('home', 0.1), ('bend', 0.8), ('home', 0.1)):
                    legs.run(behavior)
                    self.assertAlmostEqual(legs.positions[KNEE], angle, delta=0.1)
                legs.start('manual')
                legs.set({f'{KNEE}/position': 0.5}, duration=1.0)
                horus._wait(lambda: abs(legs.positions[KNEE] - 0.5) < 0.1, 'it stays', 8.0)
            self.assertEqual(list(horus.state.faults), [])
