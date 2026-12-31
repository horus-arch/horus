"""Whether a HORUS runs already: a second one would move the same devices.

    python3 -m horus_launcher.check_running     # its end code is 0 when none runs, else RUNS

A program of its own, because `setup.launch.py` asks before anything of ROS is started.
"""

import sys
import time

import rclpy

from horus_msgs.msg import SupervisorState

STATE = '/horus/supervisor/state'  # every HORUS has one supervisor, which speaks all the time
RUNS = 3  # no code that Python itself ends with, as 1 after an error
LISTEN = 1.5  # so long a supervisor that is there would be heard at the latest [s]


def heard(node, patience=LISTEN):
    """Whether a supervisor speaks. It returns as soon as one does."""
    messages = []
    node.create_subscription(SupervisorState, STATE, messages.append, 1)
    end = time.monotonic() + patience
    while not messages and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return bool(messages)


def main():
    """Listen, and say it with the end code."""
    rclpy.init()
    node = rclpy.create_node('horus_running', enable_rosout=False, start_parameter_services=False)
    found = heard(node)
    node.destroy_node()
    rclpy.shutdown()
    return RUNS if found else 0


if __name__ == '__main__':
    sys.exit(main())
