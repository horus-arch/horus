"""A command that is not a joint, which on a stop keeps its value."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))
import channel_robot  # noqa: E402


def generate_test_description():
    return channel_robot.describe('keep')


class TestChannelKeep(channel_robot.Stops):
    STOP = 'keep'
