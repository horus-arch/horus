"""Read what was recorded of a trial: a table for each topic, all on the same clock.

    trial = Recording('horus_data/subjects/S01/trials/2026-12-31_10-00-00')
    knee = trial.table('/devices/exo/joint_states')
    knee['time'], knee['right_knee_sagittal/position']
    trial.write()                          # every table as a CSV file

It needs no HORUS that runs. The time of every table is in seconds since the trial started, as the
time of the marks. It is the moment at which a value was measured, when its message says it, and
otherwise the moment at which the message arrived.
"""

from bisect import bisect
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re
import statistics

from ament_index_python import get_package_share_directory
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import yaml

from horus_commander.horus import HorusError

CLOCK = '/clock'  # says what time it is in a simulation
FIRST = 1e9  # a time before this one [s] counts from the start of a simulation, not from 1970
ESTIMATE = 'human_msgs/msg/EstimateInfo'  # says how late the topic is that it is named after
SIDES = {1: 'left_', 2: 'right_'}  # human_msgs/Muscle

# In these fields a message says for whom its other lists of the same length are, one by one.
NAMES = ('name', 'joint_names', 'interface_names', 'dof_names', 'inputs')
# They add nothing to the name of a column: each value in them has a name of its own.
SILENT = ('interface_values', 'values')


def name_of(message):
    """Give the name of an element of a list, such as a channel, and the field that has it."""
    for field in ('name', 'child_frame_id', 'key'):
        name = getattr(message, field, '')
        if name and isinstance(name, str):
            return name, field
    muscle = getattr(message, 'muscle', None)
    return (SIDES.get(muscle.side, '') + muscle.name, 'muscle') if muscle else ('', '')


def is_message(value):
    """Whether a value has fields."""
    return hasattr(value, 'get_fields_and_field_types')


def installed(kind):
    """Give the class of a type of message, and the hash of its fields."""
    package, _, name = kind.split('/')
    try:
        file = Path(get_package_share_directory(package)) / 'msg' / f'{name}.json'
        return get_message(kind), json.loads(file.read_text())['type_hashes'][0]['hash_string']
    except (LookupError, AttributeError, ModuleNotFoundError, OSError, ValueError):
        raise HorusError(f'{kind} is not installed') from None


class Rows:
    """The rows of one table while its messages are read. A value may be in some of them only."""

    def __init__(self, on_the_clock):
        """`on_the_clock` turns the time that a message says into the time of the computer."""
        self.on_the_clock = on_the_clock
        self.time, self.received = [], []  # of each row [s]
        self.columns = {}  # by name: the rows that have it, and their values
        self.fields = {}  # of each class of message: their names and types
        self.after = []  # of each message that says when it was measured: when it arrived [s]
        self.arrived, self.here = 0.0, {}  # the message that is read now: its rows by their time

    def add(self, message, arrived):
        """Take one message, which arrived at this time [s]."""
        self.arrived, self.here = arrived, {}
        self._take(message, '', arrived)
        measured = [time for time in self.here if time != arrived]
        if measured:
            self.after.append(arrived - max(measured))

    def _put(self, name, value, time):
        """Write one value into the row of its time."""
        row = self.here.get(time)
        if row is None:
            row = self.here[time] = len(self.time)
            self.time.append(time)
            self.received.append(self.arrived)
        rows, values = self.columns.setdefault(name, ([], []))
        count = 1
        while rows and rows[-1] == row:  # the message says this name more than once
            count += 1
            rows, values = self.columns.setdefault(f'{name}#{count}', ([], []))
        rows.append(row)
        values.append(value)

    def _take(self, message, owner, time, names=(), known=''):
        """Write every field of a message, but not the one that is `known` already.

        `owner` begins the names of its columns, and `names` are for whom its lists are.
        """
        header = getattr(message, 'header', None)
        if header is not None and (header.stamp.sec or header.stamp.nanosec):
            stamp = header.stamp.sec + header.stamp.nanosec / 1e9
            time = self.on_the_clock(stamp, self.arrived)
        own = [getattr(message, one, None) for one in NAMES]
        names = next((one for one in own if isinstance(one, list) and one), names)
        rate = getattr(message, 'sample_rate', 0.0)
        kind_of = type(message)
        if kind_of not in self.fields:
            self.fields[kind_of] = tuple(message.get_fields_and_field_types().items())
        for field, kind in self.fields[kind_of]:
            value = getattr(message, field)
            if value is names or field == known or (isinstance(value, str) and not value):
                continue  # an empty text or list has no column, unless another message fills it
            column = owner + field
            if field == 'header':
                if value.frame_id:
                    self._put(f'{owner}frame_id', value.frame_id, time)
            elif is_message(value):
                self._take(value, f'{column}/', time, names)
            elif isinstance(value, (str, bool, int, float)):
                self._put(column, value, time)
            elif kind == 'octet':  # a number, such as the level of a diagnosis
                self._put(column, value[0], time)
            elif not len(value):
                continue
            elif 'uint8' in kind or 'octet' in kind:  # bytes, such as a picture or an identity
                self._put(column, bytes(value).hex(), time)
            elif is_message(value[0]):
                self._take_all(value, field, owner, time, names)
            elif 'string' in kind and len(names) != len(value):
                self._put(column, '; '.join(value), time)
            elif rate > 0.0 and 'string' not in kind:  # part of a signal: each has its time
                for i, one in enumerate(value):
                    self._put(column, one, time + i / rate)
            else:
                named = len(names) == len(value)
                for i, one in enumerate(value):
                    name = f'{owner}{names[i]}' if named else column
                    last = field if named else str(i)
                    self._put(name if named and field in SILENT else f'{name}/{last}', one, time)

    def _take_all(self, messages, field, owner, time, names):
        """Write a list of messages, each with its name when it has one of its own."""
        own, known = zip(*map(name_of, messages), strict=True)
        in_time = hasattr(messages[0], 'time_from_start')  # the points of a movement
        if not in_time and len(names) == len(messages):
            own, known = names, [''] * len(messages)
        elif in_time or not all(own) or len(set(own)) < len(own):
            own, known = zip(*((f'{field}/{i}', '') for i in range(len(messages))), strict=True)
        for name, one, field_of_it in zip(own, messages, known, strict=True):
            self._take(one, f'{owner}{name}/', time, names, field_of_it)


class Recording:
    """What was recorded of one trial."""

    def __init__(self, folder):
        """Open the folder of a trial."""
        self.folder = Path(folder).expanduser()
        try:
            self.about = yaml.safe_load((self.folder / 'trial.yaml').read_text())
            self._start = datetime.fromisoformat(self.about['start']).timestamp()
            of = self.about['recording']
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as problem:
            raise HorusError(f'{self.folder} is no trial: {problem}') from None
        files = [self.folder / of[one] for one in ('sent_once', 'file') if of.get(one)]
        self.files = [file for file in files if file.is_file()]
        if self.folder / of['file'] not in self.files:
            raise HorusError(f'{self.folder} has no recording')
        self.topics = {}  # the type of each, by its name
        self._hashes = {}  # of the fields that a message of the topic had then
        for file in self.files:
            for one in self._open(file).get_all_topics_and_types():
                self.topics[one.name] = one.type
                self._hashes[one.name] = one.type_description_hash
        self.topics = dict(sorted(self.topics.items()))
        self._simulated = None  # the times of the simulation, and those of the computer

    @staticmethod
    def _open(file, topic=None):
        """Open a recording, to read one topic of it."""
        reader = rosbag2_py.SequentialReader()
        try:
            reader.open_uri(str(file))
        except RuntimeError as problem:
            raise HorusError(f'{file} cannot be read: {problem}') from None
        if topic:
            reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
        return reader

    def messages(self, topic):
        """Give the messages of a topic, each with the time at which it arrived [s]."""
        if topic not in self.topics:
            raise HorusError(f'{topic} was not recorded')
        kind, fields = installed(self.topics[topic])
        if self._hashes[topic] and self._hashes[topic] != fields:
            what = f'the fields of {self.topics[topic]} are other ones since this was recorded'
            raise HorusError(f'{what}: read it with the version of then')
        for file in self.files:
            reader = self._open(file, topic)
            while reader.has_next():
                _, data, arrived = reader.read_next()
                yield arrived / 1e9, deserialize_message(data, kind)

    def _on_the_clock(self, stamp, arrived):
        """Turn the time in a message into the time of the computer [s]."""
        if stamp >= FIRST:
            return stamp
        if self._simulated is None:
            clock = self.messages(CLOCK) if CLOCK in self.topics else ()
            said = [(now.clock.sec + now.clock.nanosec / 1e9, at) for at, now in clock]
            self._simulated = [one[0] for one in said], [one[1] for one in said]
        simulated, computer = self._simulated
        if not simulated:
            return arrived  # nobody says how the two belong together
        after = bisect(simulated, stamp)
        if after in (0, len(simulated)):  # outside: as fast as the computer
            near = min(after, len(simulated) - 1)
            return computer[near] + stamp - simulated[near]
        first, last = simulated[after - 1], simulated[after]
        part = (stamp - first) / (last - first)
        return computer[after - 1] + part * (computer[after] - computer[after - 1])

    def _read(self, topic):
        """Read a topic. Give its rows, and its columns as `table` does."""
        rows = Rows(self._on_the_clock)
        for arrived, message in self.messages(topic):
            rows.add(message, arrived)
        order = np.argsort(np.array(rows.time), kind='stable')
        columns = {
            'time': np.array(rows.time)[order] - self._start,
            'received': np.array(rows.received)[order] - self._start,
        }
        for name, (at, values) in rows.columns.items():
            texts = isinstance(values[0], str)
            column = np.full(len(rows.time), '' if texts else math.nan, object if texts else float)
            column[at] = values
            # a value of the message that has the name of one of our two columns
            columns[name if name not in columns else f'{name}#2'] = column[order]
        return rows, columns

    def table(self, topic):
        """Give the values of a topic by the name of their column, each as an array of numpy.

        `time` is when a value was measured and `received` when it arrived, both in seconds since
        the trial started. A number that is not there is NaN, and a text is empty.
        `pandas.DataFrame(trial.table(topic))` makes a table of it.
        """
        return self._read(topic)[1]

    def delay(self, topic):
        """Give how late a calculated topic is because of its filter [s]; None: nobody said it."""
        info = f'{topic}_info'
        if self.topics.get(info) != ESTIMATE:
            return None
        said = [message.delay for _, message in self.messages(info)]
        return said[-1] if said and said[-1] > 0.0 else None

    def events(self):
        """Give what happened in the trial: (seconds since its start, 'event' or 'mark', text)."""
        happened = [
            (datetime.fromisoformat(one['time']).timestamp() - self._start, 'event', one['text'])
            for one in self.about.get('events', [])
        ]
        for one in self.about.get('marks', []):
            happened.append((one['seconds'], 'mark', f'{one["number"]} {one["text"]}'.strip()))
        return sorted(happened)

    def write(self, into=None, topics='', said=lambda line: None):
        """Write a CSV file for each topic, and give their folder: `export` in the trial.

        `topics` is a regular expression for some of them only. `contents.csv` lists the files:
        how many rows and which rate each has, whether its time is the one of the measurement, how
        long after it the messages arrived, and how late the values are because of a filter.
        `events.csv` has the events and the marks. `said` gets a line for every file.
        """
        try:
            wanted = re.compile(topics)
        except re.error as problem:
            raise HorusError(f'{topics} is no regular expression: {problem}') from None
        folder = Path(into).expanduser() if into else self.folder / 'export'
        folder.mkdir(parents=True, exist_ok=True)
        contents = []
        for topic, kind in self.topics.items():
            if not wanted.search(topic):
                continue
            try:
                rows, columns = self._read(topic)
            except HorusError as problem:
                said(f'{topic} is left out: {problem}')
                continue
            if not rows.time:
                continue
            file = topic.strip('/').replace('/', '.') + '.csv'
            self._write(folder / file, columns, zip(*map(_texts, columns.values()), strict=True))
            time, count = columns['time'], len(rows.time)
            lasts = time[-1] - time[0]
            after = statistics.median(rows.after) if rows.after else None
            contents.append(
                (
                    *(file, topic, kind, count),
                    f'{(count - 1) / lasts:.1f}' if lasts > 0.0 else '',
                    'measured' if rows.after else 'received',
                    '' if after is None else f'{after:.4f}',
                    '' if (delay := self.delay(topic)) is None else f'{delay:.4f}',
                )
            )
            said(f'{file}: {count} rows')
        head = ('file', 'topic', 'type', 'rows', 'rate', 'time_is', 'received_after', 'delay')
        self._write(folder / 'contents.csv', head, contents)
        events = ((f'{time:.3f}', kind, text) for time, kind, text in self.events())
        self._write(folder / 'events.csv', ('time', 'kind', 'text'), events)
        return folder

    @staticmethod
    def _write(file, head, rows):
        """Write one CSV file."""
        with file.open('w', newline='') as out:
            writer = csv.writer(out)
            writer.writerow(head)
            writer.writerows(rows)


def _texts(column):
    """Write a column as text: a whole number with all its digits, any other with nine."""
    if column.dtype == object:
        return column
    return [f'{one:.0f}' if one.is_integer() else f'{one:.9g}' for one in column.tolist()]
