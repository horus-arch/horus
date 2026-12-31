"""A command that is not a joint, which on a stop becomes zero."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))
import channel_robot  # noqa: E402


def generate_test_description():
    return channel_robot.describe(0.0)


class TestChannelZero(channel_robot.Channel):
    STOP = 0.0
