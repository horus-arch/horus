"""Which recording belongs to which trial, with a recorder that is late, slow or gone."""

from pathlib import Path
import struct
import subprocess
import sys
from types import SimpleNamespace

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).parent.parent))
from horus_session import trial_recording as module  # noqa: E402
from horus_session.recorder import Recorder  # noqa: E402
from horus_session.trial_recording import (  # noqa: E402
    AGAIN,
    CLOSE_TIME,
    LATE,
    SETTLE,
    TrialRecording,
)


class Client:
    """A service of the recorder. It answers yes when the test says so."""

    def __init__(self, name, calls, waiting):
        self.name, self.calls, self.waiting = name, calls, waiting

    def service_is_ready(self):
        return True

    def call_async(self, _request):
        self.calls.append(self.name)
        return SimpleNamespace(add_done_callback=self.waiting.append)


class Node:
    """The node of the session: what was asked of the recorder, and what was said."""

    def __init__(self):
        self.calls, self.said, self.waiting = [], [], []

    def create_client(self, _kind, name):
        return Client(name.rsplit('/', 1)[-1], self.calls, self.waiting)

    def answer(self):
        """Let the recorder answer what it was asked."""
        while self.waiting:
            self.waiting.pop(0)(SimpleNamespace(result=lambda: SimpleNamespace(success=True)))

    def create_subscription(self, *_arguments):
        pass

    def get_logger(self):
        return SimpleNamespace(error=self.said.append, warning=self.said.append)


def ends(recorder):
    """Let the program of the recorder end by itself."""
    recorder.process.kill()
    recorder.process.wait()


class Trial:
    """A trial: its file, and what was written into it."""

    def __init__(self, folder, name):
        self.name, self.events, self.file = name, [], None
        self.folder = folder / name
        self.folder.mkdir()
        (self.folder / 'trial.yaml').touch()

    def event(self, text):
        self.events.append(text)

    def recorded(self):
        return self.file is not None

    def keep(self, file):
        self.file = self.file or file
        return self.recorded()


def mcap(recorder, name, messages=True):
    """Write a file of the recorder: its header, and what follows."""
    recorder.bag.mkdir(parents=True, exist_ok=True)
    file = recorder.bag / name
    kinds = (0x01, 0x06) if messages else (0x01, 0x0F)
    file.write_bytes(b'\x89MCAP0\r\n' + b''.join(struct.pack('<BQ', kind, 0) for kind in kinds))
    return file


@pytest.fixture
def clock(monkeypatch):
    """Give the time, which only the test moves."""
    now = SimpleNamespace(time=100.0)
    monkeypatch.setattr(module.time, 'monotonic', lambda: now.time)
    return now


@pytest.fixture
def one(tmp_path, clock, monkeypatch):
    """Give a recording whose recorder is ready. Its program only waits: it records nothing."""
    monkeypatch.chdir(tmp_path)  # where the files are that the recorder hands over
    run = subprocess.Popen
    monkeypatch.setattr(subprocess, 'Popen', lambda _, **options: run(['sleep', '60'], **options))
    one = TrialRecording(Node(), Recorder(tmp_path / '.recorder', [], []), lambda: None)
    one.check(quiet=True)  # it starts
    one.check(quiet=True)  # its service is there
    assert not one.free()
    clock.time += SETTLE
    assert one.free()
    yield one
    one.recorder.stop()


def start(one, name):
    trial = Trial(one.recorder.staging.parent, name)
    one.begin()
    one.of(trial)
    return trial


def hand_over(one, file, late=0.0, **topics):
    """Let the recorder close a file, and say what is in it: of each topic its period and gap."""
    about = {
        '/' + name.replace('__', '/'): {'messages': 9, 'period': period, 'gap': gap, 'gap_at': 2.0}
        for name, (period, gap) in topics.items()
    }
    text = yaml.safe_dump({'start': one.asked + late, 'topics': about})
    Path(file).with_suffix('.yaml').write_text(text)
    one.on_file(SimpleNamespace(data=file))


def test_a_trial_gets_the_file_that_the_recorder_closed(one):
    trial = start(one, 'A')
    assert one.node.calls == ['start']
    one.end()
    assert one.node.calls == ['start', 'stop']
    assert one.closing is trial and not one.free()
    hand_over(one, 'a.mcap')
    assert trial.file == 'a.mcap' and one.free() and not one.problem and not trial.events


def test_a_trial_is_recorded_from_the_answer_of_the_recorder_to_its_end(one):
    said = []
    one.changed = lambda: said.append(one.writes)
    start(one, 'A')
    assert not one.writes  # it was asked, and may be busy: a trigger would come too early
    one.node.answer()
    assert one.writes and said == [True]
    one.end()
    assert not one.writes
    hand_over(one, 'a.mcap')
    start(one, 'B')
    one.end()
    start(one, 'C')  # the recorder still has the file of B
    one.node.answer()  # about B, which is over
    assert not one.writes
    hand_over(one, 'b.mcap')
    one.check(quiet=False)
    one.node.answer()
    assert one.writes
    ends(one.recorder)
    one.check(quiet=False)
    assert not one.writes


def test_a_file_that_comes_late_still_goes_to_its_own_trial(one, clock):
    first = start(one, 'A')
    one.end()
    clock.time += CLOSE_TIME + 0.1
    one.check(quiet=True)
    assert 'did not hand it over' in one.problem
    second = start(one, 'B')  # the recorder still has the file of the first one
    assert one.node.calls.count('start') == 1 and not one.problem
    clock.time += LATE + 0.1
    hand_over(one, 'a.mcap')
    assert first.file == 'a.mcap' and 'it is there' in first.events[-1]
    one.check(quiet=False)
    assert one.node.calls.count('start') == 2
    assert 'the recording started 0.3 s after the trial' in second.events
    assert one.recorder.held() == second.folder  # for a session that comes after this one
    one.end()
    hand_over(one, 'b.mcap')
    assert second.file == 'b.mcap'


def test_a_recording_in_which_messages_are_missing_says_so(one):
    trial = start(one, 'A')
    one.end()
    hand_over(
        one,
        'a.mcap',
        devices__exo__joint_states=(0.002, 0.48),
        devices__exo__safety_controller__reference=(0.01, 3.0),  # it may pause
        sensors__emg__emg=(0.0067, 0.04),  # some packets later, as often without a wire
        sensors__scale__weight=(1.0, 3.0),
        sensors__imus__inertial=(0.0167, 14.8),
        sensors__imus__trigger=(0.5, 14.8),  # a time for each pulse, and nothing between them
    )
    assert trial.file == 'a.mcap' and trial.events == [
        '/devices/exo/joint_states: nothing for 0.48 s, 2.0 s after the start',
        '/sensors/imus/inertial: nothing for 14.80 s, 2.0 s after the start',
    ]
    assert one.problem == '; '.join(trial.events)


def test_a_recorder_that_starts_late_or_says_nothing_of_a_file_is_a_problem(one):
    start(one, 'A')
    one.end()
    hand_over(one, 'a.mcap', late=0.5)
    assert one.problem == 'the recorder was busy: it started 0.5 s late'
    start(one, 'B')
    one.end()
    one.on_file(SimpleNamespace(data='b.mcap'))
    assert 'nobody knows whether the recording is complete' in one.problem


def test_a_trial_that_ends_before_the_recorder_is_ready_has_no_recording(one, clock):
    ends(one.recorder)
    one.check(quiet=True)
    trial = start(one, 'A')
    one.end()
    assert 'nothing was recorded' in one.problem and trial.events and one.closing is None


def test_a_problem_does_not_hide_another_one(one, clock):
    start(one, 'A')
    one.lacks(one.trial, 'the disk is full')
    one.end()
    clock.time += CLOSE_TIME + 0.1
    one.check(quiet=True)
    assert 'the disk is full' in one.problem and 'did not hand it over' in one.problem
    hand_over(one, 'a.mcap')  # it comes late: only this problem is solved
    assert one.problem == 'the disk is full'


def test_the_recorder_says_whose_recording_it_has_until_the_trial_got_it(one):
    trial = start(one, 'A')
    assert one.recorder.held() == trial.folder
    one.end()
    assert one.recorder.held() == trial.folder
    hand_over(one, 'a.mcap')
    assert one.recorder.held() is None


def test_a_session_that_ends_just_after_a_trial_gives_it_its_recording(one):
    """The recorder closed the file already, and nobody took its message about it."""
    trial = start(one, 'A')
    one.end()
    file = mcap(one.recorder, 'bag_1.mcap')
    mcap(one.recorder, 'bag_2.mcap', messages=False)  # the next one, closed later
    one.stop()
    assert trial.file == file and not trial.events


def test_a_trial_that_was_never_recorded_says_so_when_the_session_ends(one):
    ends(one.recorder)
    trial = start(one, 'A')
    one.stop()
    assert trial.events == ['there is no recording']


def test_a_recorder_that_cannot_be_started_is_tried_again(one, clock, monkeypatch):
    one.recorder.stop()

    def full():
        raise OSError(28, 'No space left on device')

    with monkeypatch.context() as patched:
        patched.setattr(one.recorder, 'start', full)
        one.check(quiet=True)
        one.check(quiet=True)
        assert 'No space left' in one.trouble and len(one.node.said) == 1
    one.check(quiet=True)
    assert not one.recorder.alive()  # not at once
    clock.time += AGAIN
    one.check(quiet=True)
    assert one.recorder.alive() and not one.trouble


def test_after_a_full_disk_the_next_trial_gets_a_new_recorder(one, clock):
    trial = start(one, 'A')
    first = one.recorder.process
    one.check(quiet=False, room=False)
    one.end()
    one.check(quiet=True, room=True)
    assert one.recorder.process is first  # it still has the recording of A
    hand_over(one, 'a.mcap')
    assert trial.file == 'a.mcap' and not one.free()  # its next file has no beginning
    one.check(quiet=False)
    assert one.recorder.process is first  # not while a device moves
    one.check(quiet=True)
    assert one.recorder.process is not first and one.recorder.alive()
    one.check(quiet=True)
    clock.time += SETTLE
    assert one.free() and not one.node.said


def test_a_recording_that_nobody_got_is_said_when_the_recorder_starts(one):
    one.recorder.stop()
    mcap(one.recorder, 'bag_1.mcap')
    one.check(quiet=True)
    assert 'unassigned' in one.node.said[-1]


def test_a_recorder_that_ends_leaves_what_it_has(one):
    trial = start(one, 'A')
    part = mcap(one.recorder, 'part.mcap')
    ends(one.recorder)
    one.check(quiet=False)
    assert trial.file == part
    assert 'stopped by itself' in one.problem and 'during A' in one.failed
    assert not one.recorder.alive()  # another one only when nothing moves
    one.end()
    assert one.closing is None  # nobody is there who could hand something over
    one.check(quiet=True)
    assert one.recorder.alive()
