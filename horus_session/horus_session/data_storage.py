"""Where the data is kept: a folder per subject, a folder per trial, and the file of each trial.

    <root>/subjects/<subject>/trials/<trial>/trial.yaml
                                             recording.mcap
                                             once.mcap
                                             parameters.yaml
                                             calibrations/<calibration>/<unit>.yaml
                                             <device>.urdf
                                             setup/
    <root>/unassigned/<time>.mcap

The calibration files of a subject are next to the trials, in <subject>/calibrations. The nodes
that calibrate write them there and load them from there; a trial names the ones that were in use
when it started, and has a copy of them. <root>/.subject names the subject that is selected, so
that a session that starts again comes back with it. A recording that belongs to no trial is kept
in <root>/unassigned.

Nothing here knows ROS, so it can be tested and read without it.
"""

from collections import Counter
import contextlib
from datetime import datetime
import os
from pathlib import Path
import re
import shutil
import time

import yaml

NO_SUBJECT = 'no_subject'  # folder of the trials that were recorded without a subject
NOBODY = 'none'  # says "no subject" where an empty name means the one that was selected last
OPEN = 'open'  # outcome of a trial that is still recorded
INTERRUPTED = 'interrupted'  # outcome of a trial that was found open: the session ended during it
FILE = 'trial.yaml'
MEASUREMENTS = 'subject.yaml'  # the body measurements of a subject, in its folder
RECORDING = 'recording.mcap'
SENT_ONCE = 'once.mcap'  # what was sent once before the trial, and is not in its recording
PARAMETERS = 'parameters.yaml'  # every setting of the nodes of HORUS
CALIBRATIONS = 'calibrations'  # folder with the calibrations that were in use when it started
NOT_SAVED = 'not saved'  # in a trial: a unit is calibrated, but its result is in no file
PARTS = 'parts.yaml'  # among what a setup uses: what of it a subject can replace
SETUP = 'setup'  # folder with the settings and the versions that the trial ran with
SELECTED = '.subject'  # the name of the subject that is selected, in the root folder


def valid(name):
    """Whether a name can be a subject: letters, digits, "_" and "-", as it names a folder."""
    return re.fullmatch(r'[A-Za-z0-9_-]{1,64}', name) is not None and name not in (
        NO_SUBJECT,
        NOBODY,
    )


def now():
    """Give the time of the computer as text, with the time zone."""
    return datetime.now().astimezone().isoformat(timespec='milliseconds')


@contextlib.contextmanager
def beside(file):
    """Write a file in one step: the block writes the path that it gets, which then replaces it.

    So a reader never finds half of the file, and what was there stays when it cannot be written,
    on a full disk for example. That raises OSError. The folder of the file is made.
    """
    new = file.with_name(file.name + '.new')
    try:
        file.parent.mkdir(parents=True, exist_ok=True)
        yield new
        os.replace(new, file)
    finally:
        with contextlib.suppress(OSError):
            new.unlink()


class Trial:
    """One trial: its folder, and its file, which is written again after every change.

    A file that cannot be written ends nothing: `unsaved` says why, and the next `save` writes
    everything that happened.
    """

    def __init__(self, folder, data):
        """Take the folder of the trial and the content of its file."""
        self.folder = Path(folder)
        self.data = data
        self.began = time.monotonic()  # when it started, if it starts now [s]
        self.unsaved = ''  # why its file does not have everything, empty when it has

    @property
    def name(self):
        """Name of the trial, which is also the name of its folder."""
        return self.data['trial']

    def event(self, text):
        """Add something that the system did, with the time."""
        self.data['events'].append({'time': now(), 'text': text})
        self.save()

    def mark(self, text=''):
        """Add a moment that the operator marked: this one. Return what was written."""
        marks = self.data['marks']
        seconds = round(time.monotonic() - self.began, 3)
        marks.append({'number': len(marks) + 1, 'time': now(), 'seconds': seconds, 'text': text})
        self.save()
        return marks[-1]

    def write_mark(self, number, text):
        """Write the text of a mark. Return what is written now, or nothing: no such mark."""
        for mark in self.data['marks']:
            if mark['number'] == number:
                mark['text'] = text
                self.save()
                return mark
        return None

    def close(self, outcome):
        """Write how and when the trial ended."""
        self.data['stop'] = now()
        self.data['outcome'] = outcome
        self.save()

    def recorded(self):
        """Whether its recording is there."""
        return (self.folder / RECORDING).is_file()

    def keep(self, recording):
        """Move a recording file into the trial, which has one at most.

        Return whether the trial has a recording: this one, or one that was there already. A
        file that was not moved stays where it is.
        """
        target = self.folder / RECORDING
        if recording is not None and not target.exists():
            with contextlib.suppress(OSError), beside(target) as new:
                shutil.move(recording, new)
        return self.recorded()

    def save(self):
        """Write the file, in one step."""
        text = yaml.safe_dump(self.data, sort_keys=False, allow_unicode=True)
        try:
            with beside(self.folder / FILE) as new:
                new.write_text(text)
            self.unsaved = ''
        except OSError as problem:
            self.unsaved = problem.strerror or str(problem)


class DataStorage:
    """The folders of the subjects and of their trials."""

    def __init__(self, root):
        """Use this folder, and make it when it does not exist."""
        self.root = Path(root).expanduser()
        self.subjects = self.root / 'subjects'
        self.staging = (
            self.root / '.recorder'
        )  # where a recording is, before its trial has a folder
        self.subjects.mkdir(parents=True, exist_ok=True)

    def has(self, subject):
        """Whether a subject exists."""
        return valid(subject) and (self.subjects / subject).is_dir()

    def names(self):
        """Give the names of the subjects, sorted, without the folder of trials of nobody."""
        return sorted(
            folder.name
            for folder in self.subjects.iterdir()
            if folder.is_dir() and valid(folder.name)
        )

    def create(self, subject):
        """Make a subject. Return False when the name cannot be one."""
        if not valid(subject):
            return False
        (self.subjects / subject / 'trials').mkdir(parents=True, exist_ok=True)
        return True

    def select(self, subject):
        """Remember the subject that is selected; empty: none. The file is replaced at once."""
        with beside(self.root / SELECTED) as new:
            new.write_text(subject + '\n')

    def selected(self):
        """Give the subject that was selected last, if it still exists; else empty."""
        with contextlib.suppress(OSError, UnicodeDecodeError):
            subject = (self.root / SELECTED).read_text().strip()
            if self.has(subject):
                return subject
        return ''

    def keep_measurements(self, subject, folder):
        """Copy the body measurements of a subject into a trial: they can change after it."""
        file = self.subjects / subject / MEASUREMENTS if subject else None
        if file is not None and file.is_file():
            shutil.copyfile(file, Path(folder) / MEASUREMENTS)

    def keep_calibrations(self, used, folder):
        """Copy the calibrations in use into <folder>/calibrations/<calibration>/<unit>.yaml.

        `used` is as in `open_trial`. The raw data of a result, next to it with the ending .mcap,
        is copied too. The files are named after what they are, without a date. When several nodes
        have a calibration of the same name, its folder begins with the name of the node.
        Return what could not be copied, as text.
        """
        nodes = Counter(name for calibrations in used.values() for name in calibrations)
        missing = []
        for node, calibrations in used.items():
            for name, units in calibrations.items():
                if nodes[name] > 1:
                    name = f'{node.strip("/").replace("/", "_")}_{name}'
                for unit, file in units.items():
                    if file in (None, NOT_SAVED):
                        continue
                    result = self.root / file
                    raw = result.with_suffix('.mcap')
                    target = Path(folder) / CALIBRATIONS / name / f'{unit}.yaml'
                    try:
                        with beside(target) as new:
                            shutil.copyfile(result, new)
                        if raw.is_file():
                            with beside(target.with_suffix('.mcap')) as new:
                                shutil.copyfile(raw, new)
                    except OSError as problem:
                        missing.append(f'there is no copy of calibration {file}: {problem}')
        return missing

    def open_trial(
        self,
        subject,
        protocol,
        devices,
        topics,
        not_recorded,
        calibrations=None,
        setup='',
        changed=None,
    ):
        """Make the folder and the file of a trial that starts now, and return the trial.

        `calibrations` says what each node uses: {node: {calibration: {unit: file}}}. `setup` is
        the file of the setup that runs; its folder, with what belongs to it, is copied into the
        trial. `changed` has the settings that are other ones since: {node: {setting: value}}.
        """
        trials = self.subjects / (subject or NO_SUBJECT) / 'trials'
        stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        name, count = stamp, 1
        while (trials / name).exists():  # two trials in the same second
            count += 1
            name = f'{stamp}_{count}'
        folder = trials / name
        trial = Trial(
            folder,
            {
                'trial': name,
                'subject': subject,
                'protocol': protocol,
                'devices': list(devices),
                'setup': Path(setup).stem,
                'changed_settings': changed or {},
                'calibrations': calibrations or {},
                'start': now(),
                'stop': '',
                'outcome': OPEN,
                'recording': {
                    'file': RECORDING,
                    'sent_once': SENT_ONCE,
                    'topics': list(topics) or 'all',
                    'not_recorded': list(not_recorded),
                },
                'events': [],
                'marks': [],
            },
        )
        trial.save()  # it makes the folder
        if setup:
            try:
                shutil.copytree(Path(setup).parent, folder / SETUP)
            except (OSError, shutil.Error) as problem:
                trial.event(f'the settings of the setup are not kept: {problem}')
        return trial

    def close_leftovers(self, recording=None, owner=None):
        """Close the trials that a session left open when it ended.

        `recording` is the recording file that was left behind too, and `owner` the folder of the
        trial that it belongs to: that one gets it, also when it is closed or its file is broken.
        Return the folders of the trials that were open, the oldest first, and what is wrong with
        files that cannot be read or written.
        """
        closed, problems = [], []
        left = Trial(owner, {}) if owner is not None else None
        late = left is not None and not left.recorded() and left.keep(recording)
        files = self.subjects.glob(f'*/trials/*/{FILE}')
        for file in sorted(files, key=lambda file: file.parent.name):  # its name is its time
            try:
                data = yaml.safe_load(file.read_text())
                if not isinstance(data, dict) or not isinstance(data.get('events'), list):
                    raise ValueError('it is not the file of a trial')
            except (OSError, ValueError, yaml.YAMLError) as problem:
                problems.append(f'{file} cannot be read: {" ".join(str(problem).split())}')
                continue
            trial = Trial(file.parent, data)
            if data.get('outcome') == OPEN:
                trial.event('the session ended while this trial was recorded')
                if not trial.recorded():
                    trial.event('there is no recording')
                trial.close(INTERRUPTED)
                closed.append(trial.folder)
            elif late and trial.folder == owner:
                trial.event('its recording was found when the next session started: it is there')
            if trial.unsaved:
                problems.append(f'{file} cannot be written: {trial.unsaved}')
        for file in self.subjects.glob(f'*/trials/*/{FILE}.new'):
            with contextlib.suppress(OSError):
                file.unlink()
        return closed, problems
