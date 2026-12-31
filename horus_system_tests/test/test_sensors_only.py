"""A setup without a device, as `demo_sensors` is shipped: it records the sensors of a person.

The test is only the operator: it changes where the data go.
"""

import atexit
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing.actions
import yaml

from horus_commander import Horus, HorusError, Recording

FOLDER = Path(tempfile.mkdtemp())
atexit.register(shutil.rmtree, FOLDER, ignore_errors=True)
SENSORS = ('/sensors/emg/emg', '/sensors/imus/inertial', '/human/imus/inertial')


def generate_test_description():
    share = get_package_share_directory
    setup = {
        'base': f'{share("horus_bringup")}/setups/demo_sensors.yaml',
        'settings': {'/**': {'data_root': str(FOLDER / 'data')}},
    }
    file = FOLDER / 'shipped_sensors.yaml'
    file.write_text(yaml.safe_dump(setup))
    launch = IncludeLaunchDescription(
        f'{share("horus_bringup")}/launch/setup.launch.py',
        launch_arguments={'setup': str(file), 'web': 'false'}.items(),
    )
    return LaunchDescription([launch, launch_testing.actions.ReadyToTest()])


class TestSensorsOnly(unittest.TestCase):
    def record(self, horus, seconds):
        """Record for some time."""
        horus.start('Record')
        time.sleep(seconds)
        self.assertEqual((horus.mode, list(horus.state.may_move)), ('RUN', []))

    def test_the_sensors_are_recorded_until_the_operator_stops(self):
        with Horus('test') as horus:
            horus.ready(60.0)
            self.assertEqual(horus.protocols, ['Record'])
            horus.select('S01', create=True)
            horus.calibrate('/human/imus', 'pose')

            self.record(horus, 3.0)
            horus.stop()
            outcome = horus.wait(10.0)
            self.assertEqual((outcome.reason, outcome.problem), ('the operator: stop', ''))
            recording = Recording(outcome.folder)
            for topic in (*SENSORS, '/human/joint_states'):
                self.assertGreater(len(recording.table(topic)['time']), 100, topic)
            self.assertFalse([one for one in recording.topics if one.startswith('/devices/')])

            # In the console Ctrl-C ends it, and says where the recording is.
            console = subprocess.Popen(
                ['horus', 'run', 'Record'],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            self.assertIn('Record runs', console.stdout.readline())
            time.sleep(1.0)
            console.send_signal(signal.SIGINT)
            said, wrong = console.communicate(timeout=20)
            self.assertEqual((console.returncode, wrong), (130, ''))
            self.assertIn('/human/emg/envelope', Recording(said.strip()).topics)

            # Without a device an emergency stop ends it too, and a reset has nothing to start.
            self.record(horus, 1.0)
            horus.emergency_stop()
            self.assertFalse(horus.wait(20.0).succeeded)
            with self.assertRaises(HorusError):
                horus.start('Record')
            horus.reset()
            self.record(horus, 1.0)
            horus.stop()
            self.assertEqual(horus.wait(10.0).problem, '')
            with self.assertRaisesRegex(HorusError, 'exo'), horus.program('exo'):
                pass
