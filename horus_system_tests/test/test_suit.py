"""A sensor that gives the joint angles itself: HORUS uses them, and calculates none.

It is the setup `suit`, whose suit has its own settings file and another name for its topic.
"""

from pathlib import Path
import sys

from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).parent))
import system  # noqa: E402
from system import KNEE, Command  # noqa: E402

ANGLES = '/human/joint_states'


def generate_test_description():
    return system.describe('suit')


class TestSuit(system.System):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.angles = {}  # of the person, as everybody reads them [rad]
        cls.shown = {}  # of the picture of the body [rad]
        cls.node.create_subscription(
            JointState,
            ANGLES,
            lambda m: cls.angles.update(zip(m.name, m.position, strict=True)),
            10,
        )
        cls.node.create_subscription(
            JointState,
            '/human/joint_states_shown',
            lambda m: cls.shown.update(zip(m.name, m.position, strict=True)),
            10,
        )

    def test_the_angles_of_the_suit_are_those_of_the_person(self):
        self.wait(lambda: KNEE in self.angles, 'the suit gives no angles')
        names = dict(self.node.get_topic_names_and_types())
        self.assertNotIn('/sensors/suit/joint_states', names)
        writers = self.node.get_publishers_info_by_topic(ANGLES)
        self.assertEqual([one.node_name for one in writers], ['suit'])  # nobody else writes there
        nodes = self.node.get_node_names()
        self.assertNotIn('joint_angles', nodes)

        self.walk()
        self.assertAlmostEqual(self.angles[KNEE], self.knee, delta=0.1)
        self.wait(lambda: self.shown.get(KNEE, 0.0) > 0.4, 'the body in the picture does not move')
        self.assertEqual(len(self.shown), 66)  # also what the suit does not measure
        self.assertEqual(self.shown['left_elbow_sagittal'], 0.0)
        self.assertEqual(self.ask(Command.COMMAND_STOP), '')
