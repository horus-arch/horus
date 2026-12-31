"""How long it waits for a service that works before it answers, such as a driver that connects."""

import threading
from types import SimpleNamespace
import unittest

from rclpy.task import Future
from std_srvs.srv import Trigger

from horus_commander.horus import Horus, HorusError


def work(programs, answer=None):
    """Call a service, with how many programs are seen behind its name at each look.

    With an `answer`, the service gives it at the last look.
    """
    horus = object.__new__(Horus)  # without ROS
    horus._news, horus._inside, horus.timeout = threading.Condition(), 0, 1.0
    future, looks = Future(), list(programs)

    def count(_):
        if len(looks) == 1 and answer:
            future.set_result(answer)
        return looks.pop(0) if len(looks) > 1 else looks[0]

    horus.node = SimpleNamespace(count_services=count)
    horus._client = lambda *_: SimpleNamespace(
        wait_for_service=lambda _: True, call_async=lambda _: future
    )
    return horus._work(Trigger, '/sensors/imus/calibrate', Trigger.Request())


class TestWork(unittest.TestCase):
    def test_it_waits_as_long_as_the_program_lives(self):
        done = Trigger.Response(success=True, message='7 sensors')
        self.assertEqual(work([1, 1, 1, 1], done).message, '7 sensors')

    def test_a_program_that_died_before_is_seen_for_a_while(self):
        self.assertTrue(work([2, 2, 1, 1], Trigger.Response(success=True)).success)

    def test_a_program_that_dies_and_is_started_again_ends_the_wait(self):
        for programs in ([1, 1, 2], [2, 1, 2], [1, 0]):
            with self.subTest(programs), self.assertRaisesRegex(HorusError, 'its node is gone'):
                work(programs)
