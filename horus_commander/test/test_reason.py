"""Why a behavior ended, when its end arrives before the news of the stop."""

import threading
import time
from types import SimpleNamespace
import unittest

from action_msgs.msg import GoalStatus
from rclpy.task import Future

from horus_commander.horus import Goal, Horus, HorusError
from horus_msgs.msg import SupervisorState


def cancelled(mode):
    """Give a behavior that was cancelled while HORUS was in this mode, and that HORUS."""
    horus = object.__new__(Horus)  # without ROS
    horus._news, horus._inside = threading.Condition(), 0
    horus._supervisor = SupervisorState(mode=mode, reason='start')
    goal = object.__new__(Goal)  # without the server of a device
    goal._there = lambda: True
    goal.what, goal._horus, goal._result = 'exo walk', horus, Future()
    result = SimpleNamespace(message='')
    goal._result.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED, result=result))
    return goal, horus


class TestReason(unittest.TestCase):
    def test_the_stop_that_is_heard_later_is_the_reason(self):
        goal, horus = cancelled(SupervisorState.MODE_RUN)

        def stop():
            with horus._news:
                horus._supervisor = SupervisorState(
                    mode=SupervisorState.MODE_EMERGENCY_STOP, reason='the stop of a friend'
                )
                horus._news.notify_all()

        threading.Timer(0.1, stop).start()
        with self.assertRaisesRegex(HorusError, r'cancelled \(the stop of a friend\)'):
            goal.wait()

    def test_without_a_stop_it_does_not_wait_long(self):
        goal, _ = cancelled(SupervisorState.MODE_RUN)
        since = time.monotonic()
        with self.assertRaisesRegex(HorusError, 'exo walk: cancelled$'):
            goal.wait()
        self.assertLess(time.monotonic() - since, 1.0)

    def test_outside_a_protocol_it_does_not_wait(self):
        goal, _ = cancelled(SupervisorState.MODE_STANDBY)
        since = time.monotonic()
        with self.assertRaises(HorusError):
            goal.wait()
        self.assertLess(time.monotonic() - since, 0.2)
