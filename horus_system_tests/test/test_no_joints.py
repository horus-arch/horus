"""A device without joints, such as a stimulator alone, works: alive is its hardware."""

import atexit
from pathlib import Path
import shutil
import sys
import tempfile

from control_msgs.msg import DynamicJointState

from horus_msgs.srv import SetInputs

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import Command  # noqa: E402

WIDTH = 'right_biceps_brachii/pulse_width'
CURRENT = 'right_biceps_brachii/current'


def generate_test_description():
    """The simulated exoskeleton, and the arm without its elbow: only the stimulation channel."""
    folder = Path(tempfile.mkdtemp())
    atexit.register(shutil.rmtree, folder, ignore_errors=True)
    safety = folder / 'safety.yaml'
    safety.write_text(f"""
/**/safety_controller:
  ros__parameters:
    type: horus_control/SafetyController
    commands: [{WIDTH}, {CURRENT}]
    {WIDTH}: {{min: 0.0, max: 0.0003, on_stop: 0.0}}
    {CURRENT}: {{min: 0.0, max: 0.06, on_stop: 0.0}}
""")
    behaviors = folder / 'behaviors.yaml'
    behaviors.write_text(f"""
/**/generator_server:
  ros__parameters:
    behaviors: [manual]
    manual:
      generator: horus_generators/Manual
      commands: [{WIDTH}, {CURRENT}]
      {WIDTH}: {{rate: 0.0003}}
      {CURRENT}: {{rate: 0.06}}
""")
    arm = {
        'package': 'horus_sim',
        'description': 'urdf/arm.urdf.xacro',
        'arguments': {'elbow': False},
        'controllers': ['config/arm_controllers.yaml', str(safety)],
        'behaviors': [str(behaviors)],
        'power_at_start': True,
    }
    return system.describe('demo', devices={'arm': arm})


class TestNoJoints(system.System):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.values = {}
        cls.node.create_subscription(
            DynamicJointState, '/devices/arm/dynamic_joint_states', cls.on_values, 10
        )
        cls.arm_setter = cls.node.create_client(
            SetInputs, '/devices/arm/generator_server/set_inputs'
        )

    @classmethod
    def on_values(cls, msg):
        for name, given in zip(msg.joint_names, msg.interface_values, strict=True):
            for interface, value in zip(given.interface_names, given.values, strict=True):
                cls.values[f'{name}/{interface}'] = value

    def setUp(self):
        """Wait for standby: no protocol is run first, as the arm has no home."""
        type(self).page = True
        self.wait(lambda: self.mode == 'STANDBY', f'it does not leave INIT: {self.state}', 60.0)
        self.wait(lambda: self.state.operator_connected, 'no operator')

    def test_it_is_ready_and_takes_a_stimulation(self):
        self.start_soon('ManualArm')  # its safety controller may not have said its limits yet
        self.wait(lambda: list(self.state.may_move) == ['arm'], 'the arm may not move')
        self.by_hand({WIDTH: 0.0002}, client=self.arm_setter)
        self.wait(lambda: abs(self.values.get(WIDTH, 0.0) - 0.0002) < 1e-9, 'no stimulation')
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
        self.wait_mode('STANDBY')
        self.wait(lambda: self.values.get(WIDTH) == 0.0, 'the stimulation does not end')
