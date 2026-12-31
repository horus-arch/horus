"""The recorder, `recorder_node.cpp`, as one program for the whole session.

It is started once, before anything moves, and waits. A trial starts it through its service, and at
the end it is stopped: it closes its file and opens the next one. The file that it closed holds
that trial, and is moved into its folder.

So a trial is recorded from its first moment, and no program joins while a device moves. When a
recorder was started during a walk, the reference of the device sometimes paused long enough to
stop it; the cause is not known yet.

What a recorder that waits does not write: messages that were sent once before the trial, such as
the robot description. They are kept in `latched_messages.py`.

A recording is never deleted. When the session ends in the middle of a trial, a note next to the
file says whose it is, and the next session moves it there. One that belongs to no trial is kept
in the folder `unassigned` of the data.
"""

import contextlib
import ctypes
from datetime import datetime
import os
from pathlib import Path
import re
import shutil
import signal
import struct
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml

from horus_session.data_storage import FILE, beside

NODE = 'session_recorder'  # name of the node of the recorder, and the start of its services
STOP_TIME = 10.0  # the recorder has this time to close its file when it is stopped [s]
UNASSIGNED = 'unassigned'  # folder, among the data, of the recordings that belong to no trial
MAGIC = 8  # bytes at the start of an MCAP file, before its first record
MESSAGE, CHUNK, DATA_END = 0x05, 0x06, 0x0F  # records of an MCAP file; a chunk has messages
# Cyclone DDS: what arrives while the recorder waits for the processor. It gets as much of this as
# the computer allows (net.core.rmem_max). What the user sets for it in the environment wins.
BUFFER = (
    '<CycloneDDS><Domain><Internal><SocketReceiveBufferSize max="64MB"/></Internal></Domain>'
    '</CycloneDDS>'
)


def _end_with_parent():
    """Make the recorder stop, and close its file, when the program that started it dies."""
    os.setsid()
    with contextlib.suppress(OSError, AttributeError):
        ctypes.CDLL('libc.so.6').prctl(1, signal.SIGINT)  # PR_SET_PDEATHSIG


def has_messages(file):
    """Whether a recording has any message. The recorder always has a next file open, without one.

    Only the start of the file is read, so it is quick, and the file may be cut anywhere. One that
    cannot be read counts as if it had some, so that nobody deletes it.
    """
    try:
        with open(file, 'rb') as data:
            data.seek(MAGIC)
            while len(head := data.read(9)) == 9:
                kind, length = struct.unpack('<BQ', head)
                if kind in (MESSAGE, CHUNK):
                    return True
                if kind == DATA_END:
                    return False
                data.seek(length, os.SEEK_CUR)
    except OSError:
        return True
    return False


def recordings(folder):
    """Give the recording files of a folder that have messages, the oldest first."""
    files = [file for file in Path(folder).glob('*.mcap') if has_messages(file)]
    return sorted(files, key=lambda file: file.stat().st_mtime)


def newest(folder):
    """Give the newest recording file of a folder that has messages, or None."""
    return next(reversed(recordings(folder)), None)


class Recorder:
    """The recorder program, and the folder that it writes into."""

    def __init__(self, staging, topics, not_recorded):
        """Write into `staging`/bag.

        `topics` and `not_recorded` are regular expressions; a topic name is one too. Without
        `topics` every topic is recorded. What matches `not_recorded` is left out in both cases.
        """
        self.staging = Path(staging)
        self.bag = self.staging / 'bag'
        self.note = self.staging / 'trial'  # says whose recording is in the folder
        self.topics = list(topics)
        self.not_recorded = list(not_recorded)
        self.process = None

    def start(self):
        """Start the recorder. It waits for a trial.

        Return the recordings that an earlier one left and no trial got: where they are kept.
        """
        self.stop()
        kept = self.clear()
        self.staging.mkdir(parents=True, exist_ok=True)
        settings = self.staging / 'recorder.yaml'
        given = {
            'folder': str(self.bag),
            'topics': self.topics or [''],
            'not_recorded': self.not_recorded or [''],
        }
        settings.write_text(yaml.safe_dump({'/**': {'ros__parameters': given}}))
        program = f'{get_package_prefix("horus_session")}/lib/horus_session/recorder'
        command = [program, '--ros-args', '-r', f'__node:={NODE}', '--params-file', str(settings)]
        buffers = [BUFFER, os.environ.get('CYCLONEDDS_URI')]
        with open(self.staging / 'recorder.log', 'w') as log:
            self.process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                preexec_fn=_end_with_parent,
                env={**os.environ, 'CYCLONEDDS_URI': ','.join(filter(None, buffers))},
            )
        return kept

    def clear(self):
        """Empty the folder of the recorder. A recording that no trial got is kept elsewhere.

        Return where those are. When one cannot be moved, nothing is deleted: OSError.
        """
        kept = []
        for file in recordings(self.bag):
            time = datetime.fromtimestamp(file.stat().st_mtime).strftime('%Y-%m-%d_%H-%M-%S')
            target, count = self.staging.parent / UNASSIGNED / f'{time}.mcap', 1
            while target.exists():
                count += 1
                target = target.with_name(f'{time}_{count}.mcap')
            with beside(target) as new:
                shutil.move(file, new)
            kept.append(target)
        shutil.rmtree(self.bag, ignore_errors=True)
        return kept

    def hold(self, trial=None):
        """Write down whose recording the recorder has: of this trial, or of none.

        It is for the next session, when this one ends before the trial got its file.
        """
        with contextlib.suppress(OSError):
            if trial is None:
                self.note.unlink()
            else:
                with beside(self.note) as new:
                    new.write_text(os.path.relpath(trial.folder, self.staging.parent))

    def held(self):
        """Give the folder of the trial whose recording an earlier session left, or None."""
        with contextlib.suppress(OSError, UnicodeDecodeError):
            folder = self.staging.parent / self.note.read_text()
            if (folder / FILE).is_file():
                return folder
        return None

    def records(self, topic):
        """Whether a topic is recorded: the expressions as the recorder reads them."""
        hidden = any(part.startswith('_') for part in topic.split('/'))
        chosen = not self.topics or any(re.search(one, topic) for one in self.topics)
        return chosen and not hidden and not any(re.search(o, topic) for o in self.not_recorded)

    def alive(self):
        """Whether the recorder runs."""
        return self.process is not None and self.process.poll() is None

    def stop(self):
        """Stop the recorder. It closes the file that it writes."""
        if self.process is None:
            return
        if self.process.poll() is None:
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(STOP_TIME)
            except subprocess.TimeoutExpired:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.process = None
