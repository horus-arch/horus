"""The messages that are sent once, such as where the cells of an insole are.

A node sends them when it starts, and the middleware gives the last one to everybody who comes
later. The recorder of the session waits, paused, since before the first trial: it got them then,
and threw them away. So they are kept here, and written into a recording of their own when a trial
starts: what somebody who comes at that moment would get.
"""

from collections import deque
from pathlib import Path
import shutil
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import rosbag2_py
from rosbag2_py._storage import QoS
from rosidl_runtime_py.utilities import get_message

SEVERAL = 50  # messages that are kept of a topic with several publishers, such as /tf_static
SOON = 1.0  # a message that was kept for who comes later arrives within this time [s]


class LatchedMessages:
    """The last messages of every topic whose publishers keep them for who comes later."""

    def __init__(self, node, wanted):
        """Listen with this node. `wanted` says of a topic whether it is recorded."""
        self.node = node
        self.wanted = wanted
        self.kept = {}  # by topic: its type, its last messages, and since when we listen [s]
        self.unknown = set()  # types of messages that are not installed here

    def look(self):
        """Find the topics that appeared, and listen to them."""
        for topic, kind in self.new():
            self.listen(topic, kind)

    def new(self):
        """Give the topics that nobody listens to here yet, each with its type."""
        found = []
        for topic, types in self.node.get_topic_names_and_types():
            if topic in self.kept or types[0] in self.unknown or not self.wanted(topic):
                continue
            publishers = self.node.get_publishers_info_by_topic(topic)
            if any(
                one.qos_profile.durability != DurabilityPolicy.TRANSIENT_LOCAL
                for one in publishers
            ):
                continue
            if publishers:
                found.append((topic, types[0]))
        return found

    def listen(self, topic, kind):
        """Keep the last messages of a topic, as they arrive: nobody reads them here."""
        try:
            message = get_message(kind)
        except (AttributeError, ModuleNotFoundError, ValueError):
            self.unknown.add(kind)
            self.node.get_logger().warning(f'{topic} is not kept: {kind} is not installed')
            return
        last = deque(maxlen=SEVERAL)
        self.kept[topic] = (kind, last, time.monotonic())
        qos = QoSProfile(
            depth=SEVERAL,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.node.create_subscription(message, topic, lambda msg: last.append(msg), qos, raw=True)

    def write(self, folder, file):
        """Write them into `file`, a recording. `folder` is where it is made, and is replaced.

        Of a topic with one publisher only the last message counts. With several, nobody says from
        whom a message came, so all that were kept are written, in their order.
        Return the topics that appeared so late that their messages did not arrive yet.
        """
        late = [topic for topic, _ in self.new()]
        shutil.rmtree(folder, ignore_errors=True)
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=str(folder), storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''),
        )
        now = self.node.get_clock().now().nanoseconds
        for topic, (kind, last, since) in sorted(self.kept.items()):
            publishers = self.node.get_publishers_info_by_topic(topic)
            if not publishers:
                continue  # who sent it is gone
            if not last:
                if time.monotonic() - since < SOON:
                    late.append(topic)
                continue
            fields = publishers[0].topic_type_hash  # a reader sees that they changed since then
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=0,
                    name=topic,
                    type=kind,
                    serialization_format='cdr',
                    offered_qos_profiles=[QoS(SEVERAL).reliable().transient_local()],
                    type_description_hash=str(fields) if fields.version > 0 else '',
                )
            )
            for message in list(last)[-1:] if len(publishers) == 1 else last:
                writer.write(topic, message, now)
        writer.close()
        shutil.move(next(Path(folder).glob('*.mcap')), file)
        shutil.rmtree(folder, ignore_errors=True)
        return sorted(late)
