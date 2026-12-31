"""The lines that somebody types while a protocol runs are marks of its trial."""

import contextlib
import io
import os
import pty
import sys
import unittest
from unittest import mock

from horus_commander.cli import mark_lines, parser, typed
from horus_commander.horus import HorusError
from horus_msgs.msg import Mark


class Trial:
    """A HORUS whose trial ends after the second mark."""

    def __init__(self):
        self.marks = []

    def mark(self, text):
        if len(self.marks) == 2:
            raise HorusError('no trial is recorded')
        self.marks.append(text)
        return Mark(number=len(self.marks), seconds=1.234, text=text.strip())


class TestMarks(unittest.TestCase):
    def test_every_line_is_a_mark_until_the_trial_ends(self):
        trial, said = Trial(), io.StringIO()
        with contextlib.redirect_stdout(said):
            mark_lines(trial, ['\n', 'heel pain\n', 'more\n'])
        self.assertEqual(
            said.getvalue().splitlines(),
            ['mark 1 at 1.23 s', 'mark 2 at 1.23 s: heel pain', 'no mark: no trial is recorded'],
        )

    def test_in_the_background_the_terminal_belongs_to_the_shell(self):
        keyboard, terminal = pty.openpty()
        groups = [0, 0, os.getpgrp(), os.getpgrp()]  # of who is in front: the shell, then we are
        with (
            open(terminal) as stdin,
            mock.patch.object(sys, 'stdin', stdin),
            mock.patch('os.tcgetpgrp', lambda _: groups.pop(0)),
        ):
            os.write(keyboard, b'heel pain\n')
            self.assertEqual(next(typed()), 'heel pain\n')
        self.assertEqual(groups, [])  # it did not read before
        os.close(keyboard)

    def test_a_terminal_that_no_shell_shares_is_read(self):
        keyboard, terminal = pty.openpty()  # not the one that controls this program
        with open(terminal) as stdin, mock.patch.object(sys, 'stdin', stdin):
            os.write(keyboard, b'heel pain\n')
            self.assertEqual(next(typed()), 'heel pain\n')
        os.close(keyboard)

    def test_a_mark_needs_no_text(self):
        given = parser().parse_args(['mark'])
        self.assertEqual((given.text, given.number), ('', 0))
        given = parser().parse_args(['mark', 'heel pain', '--number', '2'])
        self.assertEqual((given.text, given.number), ('heel pain', 2))
