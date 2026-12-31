"""Every protocol that a demo offers runs to its end, on the setup as it is shipped.

`base` is `demo` or `demo_sim`. The test is only the operator: it changes where the data go.
"""

import atexit
from pathlib import Path
import shutil
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import launch_testing.actions
from std_srvs.srv import Trigger
import yaml

from horus_commander import Horus, HorusError

sys.path.insert(0, str(Path(__file__).parent))
from system import CLOSE, KNEE, NO_ANGLES  # noqa: E402

OTHER = 'left_knee_sagittal'
FOLDER = Path(tempfile.mkdtemp())
atexit.register(shutil.rmtree, FOLDER, ignore_errors=True)


def generate_test_description():
    share = get_package_share_directory

    def start(context):
        base = LaunchConfiguration('base').perform(context)
        setup = {
            'base': f'{share("horus_bringup")}/setups/{base}.yaml',
            'devices': {'exo': {'arguments': {'headless': True}}},
            'settings': {'/**': {'data_root': str(FOLDER / 'data')}},
        }
        file = FOLDER / f'shipped_{base}.yaml'
        file.write_text(yaml.safe_dump(setup))
        return [
            IncludeLaunchDescription(
                f'{share("horus_bringup")}/launch/setup.launch.py',
                launch_arguments={'setup': str(file), 'web': 'false'}.items(),
            )
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument('base', default_value='demo'),
            OpaqueFunction(function=start),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestProtocols(unittest.TestCase):
    """One test: they are run one after the other, as in a session with a subject."""

    def ends(self, horus, protocol, timeout=40.0):
        """Wait for the end of a protocol, and check that it did what it says and left a trial."""
        outcome = horus.wait(timeout)
        self.assertTrue(outcome.succeeded, f'{protocol}: {outcome.reason}')
        self.assertIn(outcome.problem, ('', NO_ANGLES))
        self.assertTrue((Path(outcome.folder) / 'recording.mcap').is_file(), outcome)
        self.done.append(protocol)

    def test_every_protocol_runs(self):
        self.done = []
        with Horus('test') as horus:
            horus.ready(60.0)
            horus.select('S01', create=True)
            legs = horus.device('exo')
            offered = horus.protocols
            for protocol in ('Home', 'Walk'):
                horus.start(protocol)
                self.ends(horus, protocol)

            horus.start('Manual')
            self.by_hand(horus, legs, {KNEE: 0.8})
            horus.stop()
            self.assertEqual(horus.wait(5.0).reason, 'the operator: stop')
            self.done.append('Manual')

            horus.start('KneeRange')  # each knee through all that the subject takes, then Done
            for knee in (KNEE, OTHER):
                self.by_hand(horus, legs, {knee: 1.0})
                self.by_hand(horus, legs, {knee: 0.1})
            horus._ask(Trigger, '/devices/exo/calibration/finish', Trigger.Request())
            self.ends(horus, 'KneeRange')
            ranges = horus.calibrations()['/devices/exo/calibration']
            ranges = [one for one in ranges if one.calibration == 'knee_range']
            self.assertEqual([one.applied for one in ranges], [True, True])
            data = Path(horus.trial).parents[3]
            for one in ranges:
                result = yaml.safe_load((data / one.file).read_text())
                self.assertAlmostEqual(result['result']['highest'], 1.0, delta=CLOSE)
            horus.start('Home')  # the limits of the subject do not stand in its way
            self.ends(horus, 'Home')

            horus.start('ZeroAndWalk')
            self.ends(horus, 'ZeroAndWalk')
            cell = horus.calibrations()['/devices/exo/calibration']
            cell = [one for one in cell if one.calibration == 'load_zero']
            self.assertEqual([(one.calibrated, one.applied) for one in cell], [(True, True)])
            trial = yaml.safe_load((Path(horus.trial) / 'trial.yaml').read_text())
            zeroed = 'calibration load_zero of right_shank_load_cell in /devices/exo/calibration'
            said = [event['text'] for event in trial['events']]
            self.assertIn(f'{zeroed}: {cell[0].file}', said)
            self.assertEqual(set(self.done), set(offered))  # a new one needs a line here

    def by_hand(self, horus, legs, angles):
        """Move joints as the sliders of the page do, and wait until they are there."""
        values = {f'{joint}/position': angle for joint, angle in angles.items()}
        end = time.monotonic() + 15.0
        while True:  # until the behavior has started
            try:
                legs.set(values, duration=1.0)
                break
            except HorusError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.1)
        while any(abs(legs.positions[joint] - angle) > CLOSE for joint, angle in angles.items()):
            self.assertLess(time.monotonic(), end, legs.positions)
            time.sleep(0.02)
