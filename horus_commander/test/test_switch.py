"""How a device learns that it could not be switched, when several devices fail together."""

import threading
import time
import unittest

from horus_commander.horus import Device, Horus, HorusError
from horus_msgs.msg import DeviceState, SupervisorState


def device(name, reason):
    """Give a device of a HORUS that answers every request to switch it with this reason."""
    horus = object.__new__(Horus)  # without ROS
    horus._news, horus._supervisor_at = threading.Condition(), time.monotonic()
    horus._inside = 0
    horus._supervisor, horus.timeout = SupervisorState(reason='ready'), 1.0

    def command(*_, **__):
        horus._supervisor = SupervisorState(reason=reason)

    horus._command = command
    made = object.__new__(Device)
    made.name, made._horus = name, horus
    made._state = DeviceState(state=DeviceState.STATE_READY)
    return made


class TestSwitch(unittest.TestCase):
    def test_each_device_finds_itself_in_the_reason(self):
        both = 'exo could not be switched off: a; stim could not be switched off: b'
        for name in ('exo', 'stim'):
            since = time.monotonic()
            with self.subTest(name), self.assertRaisesRegex(HorusError, f'{name} could not be'):
                device(name, both).off()
            self.assertLess(time.monotonic() - since, 1.0)

    def test_the_failure_of_another_device_is_not_its_own(self):
        device('arm', 'left_arm could not be switched on: a').on()
