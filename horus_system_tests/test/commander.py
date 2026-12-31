"""What the tests of the class Horus and of the console share: the system, and its operator.

The setup with two devices as it is shipped, with a data folder of the test, a sensor that is
critical, a node about the person that is not one of HORUS, and a driver that is no lifecycle node.
"""

from pathlib import Path
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing.actions
from system import CLOSE
import yaml

from horus_commander import Horus, HorusError

DATA = Path(tempfile.mkdtemp()) / 'data'
ELBOW = 'right_elbow_sagittal'
ARM = 'right_biceps_brachii'  # the channel of the stimulator
NOBODY = 'the operator is not connected'
EMG, ACTIVATION = '/sensors/emg', '/human/emg'
TALKER = '/sensors/talker'  # a node that knows nothing of HORUS, as the driver of somebody else
IMUS, GYRO = '/sensors/imus', 'Calibrate gyroscopes'
OWN = '/human/my_angles'  # any lifecycle node will do: here the one of HORUS, under another name
SETUP = f"""
base: {get_package_share_directory('horus_system_tests')}/setups/two_devices.yaml
sensors:
  person:
    buttons:
      {GYRO}: {{confirm: true}}
  talker:
    package: demo_nodes_cpp
    executable: talker
    lifecycle: false
    remap: {{chatter: {TALKER}/chatter}}
    buttons:
      Not there: ~/calibrate
      No trigger: ~/get_parameters
human:
  - model
  - emg
  - imus
  - my_angles:
      package: horus_estimators
      executable: joint_angles
      remap: {{joint_states: {OWN}/joint_states}}
settings:
  /**: {{data_root: {DATA}}}
  /horus/supervisor: {{critical: [{EMG}, {ACTIVATION}]}}
  {OWN}:
    source: /human/imus/inertial
    method: {{type: horus_estimators/SegmentDifference}}
"""


def describe():
    """Start the system."""
    file = DATA.parent / 'test.yaml'
    file.write_text(SETUP)
    setup = IncludeLaunchDescription(
        f'{get_package_share_directory("horus_bringup")}/launch/setup.launch.py',
        launch_arguments={'setup': str(file), 'web': 'false'}.items(),
    )
    return LaunchDescription([setup, launch_testing.actions.ReadyToTest()])


class WithHorus(unittest.TestCase):
    """The system runs, and `horus` is its operator."""

    @classmethod
    def setUpClass(cls):
        cls.horus = horus = Horus('test')
        # nobody was there yet: HORUS waits for an operator, and the first command is one
        horus._wait(
            lambda: horus._supervisor and list(horus._supervisor.waiting) == [NOBODY],
            lambda: f'it waits for something else: {horus.problems}',
            60.0,
        )
        cls.first = (horus.mode, horus.run('Home', timeout=30.0))

    @classmethod
    def tearDownClass(cls):
        cls.horus.close()

    def setUp(self):
        """Bring it to standby, as an operator does."""
        self.horus.attend()
        deadline = time.monotonic() + 60.0
        while True:  # its nodes are still starting at first
            try:
                if self.horus.mode == 'EMERGENCY_STOP':
                    self.horus.reset()
                self.horus.ready(5.0)
                # the session closes the trial of the test before a moment after its file
                return self.horus._wait(
                    lambda: self.horus._session and not self.horus._session.trial, 'a trial runs'
                )
            except HorusError:
                if time.monotonic() > deadline:
                    raise

    def trial(self):
        """Read the file of the last trial, once it is closed."""
        file = Path(self.horus.trial) / 'trial.yaml'
        for _ in range(100):
            data = yaml.safe_load(file.read_text())
            if data['outcome'] != 'open':
                return data
            time.sleep(0.05)
        self.fail(f'it is not closed: {data}')

    def says(self, device, what):
        end = time.monotonic() + 8.0
        while device.state != what:
            self.assertLess(time.monotonic(), end, device.state)
            time.sleep(0.02)

    def arrives(self, arm, angle):
        end = time.monotonic() + 8.0
        while abs(arm.positions[ELBOW] - angle) > CLOSE:
            self.assertLess(time.monotonic(), end, arm.positions)
            time.sleep(0.05)
