"""What is said about the recording of something that ended."""

import threading
import unittest

from horus_commander.horus import Horus
from horus_msgs.msg import SessionState, SupervisorState

RUN, STANDBY = SupervisorState.MODE_RUN, SupervisorState.MODE_STANDBY


class TestOutcome(unittest.TestCase):
    def recorded(self, tree, not_recorded, ready=False):
        """Run something that the session does not record, and give what is said of its trial."""
        horus = object.__new__(Horus)  # without ROS
        horus._news, horus._supervisor = threading.Condition(), None
        horus._ended, horus._folder, horus._waits = None, '/before', ready
        horus._on_session(SessionState(folder='/before', problem='of the trial before'))
        horus._on_supervisor(SupervisorState(mode=RUN, tree=tree, not_recorded=not_recorded))
        horus._on_supervisor(SupervisorState(mode=STANDBY, not_recorded=['Home']))
        return horus._recorded()

    def test_a_protocol_that_is_not_recorded_lacks_nothing(self):
        self.assertEqual(self.recorded('Home', ['Home']), ('', ''))
        self.assertEqual(self.recorded('Home', ['Home'], ready=True), ('', ''))

    def test_what_should_have_a_trial_says_that_it_has_none(self):
        missed = ('', 'no recorder was ready: nothing is recorded')
        self.assertEqual(self.recorded('Walk', ['Home']), missed)
        self.assertEqual(self.recorded('Home', []), missed)  # a program with that name
