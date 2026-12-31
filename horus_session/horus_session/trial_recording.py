"""Gives every trial its recording: one recorder for the whole session, one file for each trial.

The recorder waits. A trial starts it, and at the end it is stopped. It then says which file it
closed, and that file belongs to the trial that ended. This class keeps the order: which trial is
recorded, which one waits for its file, and what a recording lacks when the recorder was late, slow
or gone, or when messages are missing in it.
"""

import contextlib
from pathlib import Path
import re
import time

from std_msgs.msg import String
from std_srvs.srv import Trigger
import yaml

from horus_session.recorder import NODE, newest

SETTLE = 1.0  # a recorder has found every topic this long after its service appeared [s]
CLOSE_TIME = 3.0  # a recorder that did not hand over the file of a trial by then is a problem [s]
LATE = 0.2  # a recording that starts later than this after its trial says so [s]
AGAIN = 1.0  # until a recorder that could not be started is tried again [s]
NOT_HANDED = 'there is no recording: the recorder did not hand it over'
# topics that never pause: not the times of the triggers that a sensor sent or got
STEADY = re.compile('/devices/[^/]+/joint_states|/sensors/.+(?<!/trigger)')
PERIODS = 10  # a gap is also longer than this many times the period of its topic


def gaps(about, longest):
    """Say where messages are missing for more than `longest` [s].

    `about` is what the recorder wrote about the recording.
    """
    return [
        f'{topic}: nothing for {one["gap"]:.2f} s, {one["gap_at"]:.1f} s after the start'
        for topic, one in about['topics'].items()
        if STEADY.fullmatch(topic) and one['messages'] and one['period'] > 0.0
        if one['gap'] > max(longest, PERIODS * one['period'])
    ]


class TrialRecording:
    """The recordings of the trials, one after the other."""

    def __init__(self, node, recorder, changed, max_gap=0.05):
        """Reach the recorder through `node`.

        `changed` is called when the recorder writes a trial, and when a trial got its file. A
        steady topic without a message for longer than `max_gap` [s] has a gap.
        """
        self.node = node
        self.recorder = recorder
        self.changed = changed
        self.max_gap = max_gap
        self.trial = None  # that is recorded, or waits for the recorder
        self.last = None  # the same, or the one before it: `problems` are about this one
        self.begun = False  # the recorder was free when the trial started
        self.asked = 0.0  # when the recorder was asked to start [s since 1970]
        self.writes = False  # it answered: what is sent now is in the recording of the trial
        self.closing = None  # the trial that ended, and waits for its file
        self.closing_until = 0.0  # how long it waits [s]
        self.late = None  # the trial whose file is not there after that time
        self.waiting_since = None  # since when the trial waits for the recorder [s]
        self.ready_since = None  # since when the service of the recorder is there [s]
        self.broken = False  # the disk was full: the next file may have no beginning
        self.failed = ''  # what went wrong with the recorder during the trial
        self.problems = []  # what the last recording lacks
        self.trouble = ''  # why no recorder can be started
        self.start_at = 0.0  # not before this time is it tried again [s]
        self.record = node.create_client(Trigger, f'/{NODE}/start')
        self.finish = node.create_client(Trigger, f'/{NODE}/stop')
        node.create_subscription(String, f'/{NODE}/closed', self.on_file, 10)

    @property
    def problem(self):
        """What the last recording lacks, as one text, empty when nothing."""
        return '; '.join(self.problems)

    @property
    def holder(self):
        """The trial whose recording the recorder has, or None."""
        recorded = self.trial if self.waiting_since is None else None
        return self.late or self.closing or recorded  # in the order in which they ended

    def ready(self):
        """Whether the recorder waits, and has had the time to find every topic."""
        return (
            self.recorder.alive()
            and self.ready_since is not None
            and time.monotonic() - self.ready_since >= SETTLE
        )

    def free(self):
        """Whether the recorder can record a trial now: it has none to hand over any more."""
        return self.ready() and not self.broken and self.closing is None and self.late is None

    def begin(self):
        """Record from now on. Called before all else of a trial: the device may move already."""
        self.begun = self.free()
        if self.begun:
            self.start_recording()

    def start_recording(self):
        """Ask the recorder to write from now on."""
        self.asked = time.time()
        self.record.call_async(Trigger.Request()).add_done_callback(self.on_start)

    def on_start(self, answer):
        """Say that the recorder writes the trial now, unless it answers about one that is over."""
        if self.trial is not None and self.holder is self.trial and answer.result().success:
            self.writes = True
            self.changed()

    def of(self, trial):
        """Say whose recording it is. When the recorder was not free, the trial waits for it."""
        self.trial = self.last = trial
        self.failed, self.problems = '', []
        if self.begun:
            self.recorder.hold(trial)
        else:
            self.waiting_since = time.monotonic()

    def end(self):
        """End the recording of the trial, and ask the recorder for its file."""
        trial, self.trial = self.trial, None
        self.writes = False
        failed, self.failed = self.failed, ''  # the trial says it; the next one starts clean
        if self.waiting_since is not None:
            self.lacks(trial, 'nothing was recorded: the recorder was not ready during the trial')
            self.waiting_since = None
        elif not failed:
            self.closing = trial
            self.closing_until = time.monotonic() + CLOSE_TIME
            self.finish.call_async(Trigger.Request())

    def on_file(self, msg):
        """Take the file that the recorder closed: it is the recording of the trial that ended."""
        trial = self.late or self.closing  # in the order in which they ended
        if trial is None:
            return
        if self.give(trial, msg.data):
            self.look_into(trial, Path(msg.data).with_suffix('.yaml'))
        else:
            self.lacks(trial, 'there is no recording')
        if trial is self.late:
            self.late = None
        else:
            self.closing = None
        self.changed()

    def give(self, trial, file):
        """Move the recording into its trial. Return whether the trial has one."""
        there = trial.keep(file)
        self.recorder.hold()
        if there and trial is self.late:
            trial.event('the recorder handed the recording over now: it is there')
            missing = self.about(trial, NOT_HANDED)
            self.problems = [problem for problem in self.problems if problem != missing]
        return there

    def look_into(self, trial, about):
        """Say what is missing in a recording, from the file that the recorder wrote `about` it."""
        try:
            what = yaml.safe_load(about.read_text())
            missing = gaps(what, self.max_gap)
            if (late := what['start'] - self.asked) > LATE:
                missing.insert(0, f'the recorder was busy: it started {late:.1f} s late')
            about.unlink()
        except (OSError, yaml.YAMLError, KeyError, TypeError) as problem:
            missing = [f'nobody knows whether the recording is complete: {problem}']
        for what in missing:
            self.lacks(trial, what)

    def check(self, quiet, room=True):
        """Look at the recorder and at the clock. `quiet`: a recorder may be started.

        Only while no device moves: a program that joins can disturb the reference of a device.
        Without `room` on the disk none is started. The recorder opens its next file long before
        the next trial: one that was opened on a full disk has no beginning, and nobody could read
        that trial. So there is a new recorder when there is room again.
        """
        now = time.monotonic()
        quiet = quiet and room
        self.broken = self.broken or not room
        if self.broken and quiet and self.holder is None:
            self.recorder.stop()
            self.broken = False
        if not self.recorder.alive():
            if self.recorder.process is not None:
                self.lost()
            if quiet and now >= self.start_at:
                self.ready_since = None
                self.start(now)
        elif self.ready_since is None and self.record.service_is_ready():
            self.ready_since = now
        if self.closing is not None and now > self.closing_until:
            self.lacks(self.closing, NOT_HANDED)
            self.late, self.closing = self.closing, None
            self.changed()
        if self.waiting_since is not None and self.free():
            self.start_recording()
            self.recorder.hold(self.trial)
            late = now - self.waiting_since
            if late > LATE:
                self.lacks(self.trial, f'the recording started {late:.1f} s after the trial')
            self.waiting_since = None

    def start(self, now):
        """Start a recorder. What it cannot do is said, and tried again a little later."""
        try:
            for file in self.recorder.start():
                self.node.get_logger().warning(f'a recording that belongs to no trial: {file}')
            self.trouble = ''
        except OSError as problem:
            if not self.trouble:
                self.node.get_logger().error(f'no recorder can be started: {problem}')
            self.trouble = f'no recorder can be started: {problem}'
            self.start_at = now + AGAIN

    def lost(self):
        """Handle a recorder that ended by itself: keep what it recorded."""
        self.writes = False
        trial = self.holder
        if trial is not None:
            there = self.give(trial, newest(self.recorder.bag))
            what = 'the rest of the trial is not recorded' if there else 'there is no recording'
            self.lacks(trial, f'the recorder stopped by itself: {what}')
            self.closing = self.late = None
        if self.trial is not None:
            self.failed = f'the recorder stopped during {self.trial.name}'
        self.node.get_logger().error('the recorder stopped by itself')
        self.ready_since = None
        self.recorder.process = None  # a new one is started when no device may move

    def lacks(self, trial, what):
        """Write into a trial what its recording lacks, and say it until the next trial starts."""
        trial.event(what)
        self.node.get_logger().error(f'trial {trial.name}: {what}')
        self.problems.append(self.about(trial, what))

    def about(self, trial, what):
        """Give the text of a problem: with the name of the trial, when it is not the last one."""
        return what if trial is self.last else f'{trial.name}: {what}'

    def stop(self):
        """Stop the recorder, when the session ends, and keep the file that it closes."""
        self.recorder.stop()
        if self.holder is not None:
            self.give(self.holder, newest(self.recorder.bag))
        for trial in (self.late, self.closing, self.trial):
            if trial is not None and not trial.recorded():
                trial.event('there is no recording')
        with contextlib.suppress(OSError):  # the next session tries it again
            self.recorder.clear()
