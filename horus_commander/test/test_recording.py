"""The tables of a trial, from a recording of the test with known values at known times."""

import csv
from datetime import datetime

from control_msgs.msg import DynamicJointState, InterfaceValue
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from human_msgs.msg import Emg, EmgArray, EstimateInfo, Muscle
import numpy as np
import pytest
from rclpy.serialization import serialize_message
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Header
import yaml

from horus_commander import HorusError, Recording
from horus_commander.recording import installed

START = 1_800_000_000.0  # of the trial [s]
KNEE, HIP = 'right_knee_sagittal', 'right_hip_sagittal'


def header(seconds):
    """Give the header of a message that was measured at this time [s]."""
    msg = Header()
    msg.stamp.sec, msg.stamp.nanosec = int(seconds), round(seconds % 1.0 * 1e9)
    return msg


def make(folder, topics, **about):
    """Write a trial. `topics` has the messages of each by its name: (seconds, message)."""
    trial = {
        'start': datetime.fromtimestamp(START).isoformat(),
        'recording': {'file': 'recording.mcap'},
        **about,
    }
    folder.mkdir()
    (folder / 'trial.yaml').write_text(yaml.safe_dump(trial))
    writer = SequentialWriter()
    writer.open(
        StorageOptions(uri=str(folder / 'bag'), storage_id='mcap'), ConverterOptions('cdr', 'cdr')
    )
    for i, (topic, messages) in enumerate(topics.items()):
        kind = type(messages[0][1])
        name = f'{kind.__module__.split(".")[0]}/msg/{kind.__name__}'
        writer.create_topic(TopicMetadata(i, topic, name, 'cdr', [], installed(name)[1]))
        for at, message in messages:
            writer.write(topic, serialize_message(message), round((START + at) * 1e9))
    writer.close()
    next((folder / 'bag').glob('*.mcap')).rename(folder / 'recording.mcap')
    return Recording(folder)


def same(column, values):
    """Whether a column has these values, NaN where there is none."""
    return np.allclose(column, values, equal_nan=True, atol=1e-6)


def test_a_joint_has_a_column_for_each_quantity(tmp_path):
    def state(at, *positions):
        return at + 0.002, JointState(
            header=header(START + at), name=[KNEE, HIP][: len(positions)], position=positions
        )

    # the second message came before the first one was sent on, and one has no hip
    trial = make(tmp_path / 'one', {'/joints': [state(1.1, 0.3), state(1.0, 0.1, 0.2)]})
    table = trial.table('/joints')
    assert list(table) == ['time', 'received', f'{KNEE}/position', f'{HIP}/position']
    assert same(table['time'], [1.0, 1.1])  # in the order in which it was measured
    assert same(table['received'], [1.002, 1.102])
    assert same(table[f'{KNEE}/position'], [0.1, 0.3])
    assert same(table[f'{HIP}/position'], [0.2, np.nan])


def test_a_joint_with_its_own_list_of_quantities(tmp_path):
    values = [InterfaceValue(interface_names=['position', 'effort'], values=[0.5, 2.0])]
    values += [InterfaceValue(interface_names=['position'], values=[0.7])]
    msg = DynamicJointState(joint_names=[KNEE, HIP], interface_values=values)
    table = make(tmp_path / 'one', {'/commands': [(0.5, msg)]}).table('/commands')
    assert same(table['time'], [0.5])  # it says no time: when it arrived
    got = {name: float(one[0]) for name, one in table.items() if name not in ('time', 'received')}
    assert got == {f'{KNEE}/position': 0.5, f'{KNEE}/effort': 2.0, f'{HIP}/position': 0.7}


def test_a_signal_has_a_row_for_each_sample_and_says_its_delay(tmp_path):
    def channel(side, first):
        return Emg(
            header=header(START + 2.0),
            muscle=Muscle(side=side, name='soleus'),
            sample_rate=1000.0,
            voltage=[first, first + 1.0, first + 2.0],
        )

    msg = EmgArray(channels=[channel(Muscle.SIDE_LEFT, 0.0), channel(Muscle.SIDE_RIGHT, 5.0)])
    topics = {'/emg': [(2.01, msg)], '/emg_info': [(0.0, EstimateInfo(delay=0.05))]}
    trial = make(tmp_path / 'one', topics)
    table = trial.table('/emg')
    assert same(table['time'], [2.0, 2.001, 2.002])
    data = {name: list(one) for name, one in table.items() if name.endswith('/voltage')}
    assert data == {
        'left_soleus/voltage': [0.0, 1.0, 2.0],
        'right_soleus/voltage': [5.0, 6.0, 7.0],
    }
    assert not [name for name in table if 'muscle' in name]  # it is in the name of the column
    assert trial.delay('/emg') == pytest.approx(0.05)
    assert trial.delay('/emg_info') is None


def test_the_time_of_a_simulation_becomes_the_one_of_the_trial(tmp_path):
    def clock(at, simulated):
        return at, Clock(clock=header(simulated).stamp)

    knee = [(3.02, JointState(header=header(10.5), name=[KNEE], position=[0.4]))]
    # it runs at half the speed: 10 s in the simulation were 2 s after the start of the trial
    trial = make(tmp_path / 'one', {'/clock': [clock(2.0, 10.0), clock(4.0, 11.0)], '/j': knee})
    assert same(trial.table('/j')['time'], [3.0])


def test_a_vector_and_a_list_without_names(tmp_path):
    msg = Imu(orientation_covariance=[float(i) for i in range(9)])
    msg.angular_velocity.z = 2.0
    table = make(tmp_path / 'one', {'/imu': [(1.0, msg)]}).table('/imu')
    assert (table['angular_velocity/z'][0], table['orientation_covariance/8'][0]) == (2.0, 8.0)


def test_texts_and_levels(tmp_path):
    level = DiagnosticStatus(name='/emg', level=DiagnosticStatus.WARN, message='weak')
    table = make(tmp_path / 'one', {'/d': [(1.0, DiagnosticArray(status=[level]))]}).table('/d')
    assert list(table) == ['time', 'received', '/emg/level', '/emg/message']
    assert (table['/emg/level'][0], table['/emg/message'][0]) == (1.0, 'weak')


def test_the_files(tmp_path):
    joints = [
        (at, JointState(header=header(START + at - 0.004), name=[KNEE], position=[at]))
        for at in (1.0, 1.1, 1.2)
    ]
    events = [{'time': datetime.fromtimestamp(START + 0.5).isoformat(), 'text': 'RUN: Walk'}]
    marks = [{'number': 1, 'seconds': 0.25, 'text': 'heel'}]
    trial = make(tmp_path / 'one', {'/a/joints': joints}, events=events, marks=marks)
    said = []
    folder = trial.write(said=said.append)
    assert (folder, said) == (tmp_path / 'one' / 'export', ['a.joints.csv: 3 rows'])

    def rows(name):
        with (folder / name).open() as file:
            return list(csv.DictReader(file))

    values = [float(one[f'{KNEE}/position']) for one in rows('a.joints.csv')]
    assert values == [1.0, 1.1, 1.2]
    (listed,) = rows('contents.csv')
    assert (listed['topic'], listed['rows'], listed['rate']) == ('/a/joints', '3', '10.0')
    assert (listed['time_is'], listed['received_after']) == ('measured', '0.0040')
    happened = [(one['time'], one['kind'], one['text']) for one in rows('events.csv')]
    assert happened == [('0.250', 'mark', '1 heel'), ('0.500', 'event', 'RUN: Walk')]
    assert sorted(file.name for file in trial.write(tmp_path / 'some', 'nothing').iterdir()) == [
        'contents.csv',
        'events.csv',
    ]


def test_a_large_whole_number_keeps_its_digits(tmp_path):
    clock = Clock()
    clock.clock.sec, clock.clock.nanosec = 1766777777, 123456789
    folder = make(tmp_path / 'one', {'/clock': [(1.0, clock)]}).write()
    with (folder / 'clock.csv').open() as file:
        (row,) = csv.DictReader(file)
    assert (row['clock/sec'], row['clock/nanosec']) == ('1766777777', '123456789')


def test_what_cannot_be_read_says_why(tmp_path):
    with pytest.raises(HorusError, match='is no trial'):
        Recording(tmp_path)
    trial = make(tmp_path / 'one', {'/j': [(1.0, JointState(name=[KNEE], position=[0.1]))]})
    with pytest.raises(HorusError, match='/k was not recorded'):
        trial.table('/k')
    # a message whose fields were other ones then would be read wrong: it is left out, and said
    trial._hashes['/j'] = 'RIHS01_00'
    with pytest.raises(HorusError, match='are other ones since this was recorded'):
        trial.table('/j')
    said = []
    trial.write(said=said.append)
    assert said[0].startswith('/j is left out')
    with pytest.raises(HorusError, match='no regular expression'):
        trial.write(topics='(')
