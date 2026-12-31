"""Whether a trial has any joint angle of the person.

A sensor that is not calibrated gives no angles, but the messages come all the same, without a
joint. Nobody would see it before the data are opened, so the session looks.
"""

import math

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

TOPIC = '/human/joint_states'  # from the node that calculates them, or from a driver


class ByHand(MutuallyExclusiveCallbackGroup):
    """A group that the executor leaves alone: its messages are taken by hand."""

    def can_execute(self, _entity):
        """Say no: the executor does not wait for them."""
        return False


class JointAngleCheck:
    """Looks for an angle in the messages of a trial, until there was one.

    The messages come 100 times per second. An executor that wakes up for each of them needs a
    quarter of a processor core more, so the last one is taken from here, when somebody looks.
    """

    def __init__(self, node):
        """Listen with this node."""
        self.node = node
        self.seen = False  # an angle came since the trial began
        self.subscription = node.create_subscription(
            JointState,
            TOPIC,
            lambda _msg: None,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=ByHand(),
        )

    def begin(self):
        """Begin with a trial. What came before it does not count."""
        self.take()
        self.seen = False

    def look(self):
        """Look at the last message, unless an angle came already."""
        self.seen = self.seen or self.take()

    def missing(self):
        """Say, at the end of a trial, whether somebody gives the angles and none came."""
        self.look()
        return not self.seen and self.node.count_publishers(TOPIC) > 0

    def take(self):
        """Take the last message. Return whether it has an angle."""
        with self.subscription.handle:
            taken = self.subscription.handle.take_message(JointState, False)
        return taken is not None and any(map(math.isfinite, taken[0].position))
