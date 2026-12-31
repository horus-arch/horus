"""The folders and the trial file, without ROS."""

import contextlib
from pathlib import Path
import resource
import struct
import sys

import yaml

sys.path.insert(0, str(Path(__file__).parent.parent))
from horus_session.data_storage import (  # noqa: E402
    FILE,
    INTERRUPTED,
    NO_SUBJECT,
    OPEN,
    RECORDING,
    SENT_ONCE,
    DataStorage,
    valid,
)
from horus_session.recorder import Recorder, has_messages, newest  # noqa: E402


def read(trial):
    return yaml.safe_load((trial.folder / FILE).read_text())


def mcap(file, *records):
    """Write a recording: its records by their kind, each with some bytes in it."""
    file.parent.mkdir(parents=True, exist_ok=True)
    parts = [struct.pack('<BQ', kind, 5) + b'12345' for kind in records]
    file.write_bytes(b'\x89MCAP0\r\n' + b''.join(parts))
    return file


@contextlib.contextmanager
def full_disk():
    """Refuse every write into a file, as a full disk does."""
    soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
    resource.setrlimit(resource.RLIMIT_FSIZE, (0, hard))
    try:
        yield
    finally:
        resource.setrlimit(resource.RLIMIT_FSIZE, (soft, hard))


def test_a_subject_is_a_folder_name():
    assert valid('S01') and valid('pilot_2-b')
    for name in ('', 'a b', '../x', 'a/b', '.hidden', 'ä', 'x' * 65):
        assert not valid(name), name
    assert not valid('none') and not valid('no_subject')  # they say that there is none


def test_subjects(tmp_path):
    store = DataStorage(tmp_path)
    assert not store.has('S01')
    assert store.create('S01')
    assert store.has('S01')
    assert not store.create('../S02')
    assert not (tmp_path / 'S02').exists()


def test_the_subjects_are_listed_by_name_without_the_trials_of_nobody(tmp_path):
    store = DataStorage(tmp_path)
    assert store.names() == []
    store.create('S02')
    store.create('S01')
    store.open_trial('', 'Walk', [], [], [])  # a trial without a subject makes a folder too
    (tmp_path / 'subjects' / 'notes.txt').write_text('not a subject')
    assert store.names() == ['S01', 'S02']


def test_a_trial_is_written_at_once_and_after_every_change(tmp_path):
    store = DataStorage(tmp_path)
    used = {'/human/emg': {'mvc': {'right_soleus': 'subjects/S01/a.yaml', 'left_soleus': None}}}
    trial = store.open_trial('S01', 'Walk', ['exo'], [], ['/rosout'], used)
    assert trial.folder == tmp_path / 'subjects' / 'S01' / 'trials' / trial.name
    data = read(trial)
    assert data['subject'] == 'S01' and data['protocol'] == 'Walk'
    assert data['calibrations'] == used
    assert data['devices'] == ['exo'] and data['outcome'] == OPEN and data['start']
    assert data['recording'] == {
        'file': RECORDING,
        'sent_once': SENT_ONCE,
        'topics': 'all',
        'not_recorded': ['/rosout'],
    }

    trial.event('RUN: the operator: start Walk')
    assert trial.mark()['number'] == 1
    assert trial.mark('stumbles')['number'] == 2
    trial.close('completed')
    assert trial.write_mark(1, 'the subject is tired')['text'] == 'the subject is tired'
    assert trial.write_mark(3, 'which one?') is None
    data = read(trial)
    assert [item['text'] for item in data['events']] == ['RUN: the operator: start Walk']
    assert [item['text'] for item in data['marks']] == ['the subject is tired', 'stumbles']
    assert 0.0 <= data['marks'][0]['seconds'] <= data['marks'][1]['seconds'] < 5.0
    assert data['outcome'] == 'completed' and data['stop'] >= data['start']
    assert not list(trial.folder.glob('*.new'))


def test_a_trial_keeps_the_measurements_that_the_subject_had(tmp_path):
    store = DataStorage(tmp_path)
    store.create('S01')
    file = tmp_path / 'subjects' / 'S01' / 'subject.yaml'
    file.write_text('anthropometrics: {height: 1.80}\n')
    trial = store.open_trial('S01', 'Home', [], [], [])
    store.keep_measurements('S01', trial.folder)
    file.write_text('anthropometrics: {height: 1.70}\n')  # corrected after the trial
    assert (trial.folder / 'subject.yaml').read_text() == 'anthropometrics: {height: 1.80}\n'
    other = store.open_trial('', 'Home', [], [], [])
    store.keep_measurements('', other.folder)  # no subject: nothing to keep
    assert not (other.folder / 'subject.yaml').exists()


def test_trials_do_not_share_a_folder(tmp_path):
    store = DataStorage(tmp_path)
    names = {store.open_trial('S01', 'Home', [], [], []).name for _ in range(3)}
    assert len(names) == 3
    assert store.open_trial('', 'Home', [], ['/a'], []).folder.parts[-3] == NO_SUBJECT


def test_what_a_dead_session_left_is_closed_and_keeps_its_recording(tmp_path):
    store = DataStorage(tmp_path)
    done = store.open_trial('S01', 'Home', [], [], [])
    done.close('completed')
    left = store.open_trial('S01', 'Walk', [], [], [])
    recording = tmp_path / 'bag_3.mcap'
    recording.write_text('data')

    assert DataStorage(tmp_path).close_leftovers(recording, left.folder) == ([left.folder], [])
    assert read(left)['outcome'] == INTERRUPTED and read(left)['stop']
    assert read(done)['outcome'] == 'completed'
    assert (left.folder / RECORDING).read_text() == 'data'
    assert not recording.exists()
    assert DataStorage(tmp_path).close_leftovers(None) == ([], [])


def test_the_recording_goes_to_the_trial_that_was_recorded_and_not_to_the_last_one(tmp_path):
    """Two presses of Ctrl-C close the trial, and leave its recording with the recorder."""
    store = DataStorage(tmp_path)
    recorded = store.open_trial('S01', 'Walk', [], [], [])
    recorded.close(INTERRUPTED)
    waited = store.open_trial('S01', 'Home', [], [], [])  # the recorder was not ready for it
    recording = tmp_path / 'bag_3.mcap'
    recording.write_text('data')
    assert DataStorage(tmp_path).close_leftovers(recording, recorded.folder) == (
        [waited.folder],
        [],
    )
    assert (recorded.folder / RECORDING).read_text() == 'data'
    assert 'was found' in read(recorded)['events'][-1]['text']
    assert not waited.recorded()
    assert read(waited)['events'][-1]['text'] == 'there is no recording'


def test_a_trial_keeps_one_recording(tmp_path):
    trial = DataStorage(tmp_path).open_trial('S01', 'Home', [], [], [])
    first, second = tmp_path / 'a.mcap', tmp_path / 'b.mcap'
    first.write_text('first')
    second.write_text('second')
    assert not trial.keep(None)
    assert not trial.keep(tmp_path / 'missing.mcap')
    assert trial.keep(first)
    assert trial.keep(second)  # it has one: the second file stays where it is
    assert (trial.folder / RECORDING).read_text() == 'first' and second.read_text() == 'second'
    trial.close('completed')

    left = DataStorage(tmp_path).open_trial('S01', 'Home', [], [], [])
    assert DataStorage(tmp_path).close_leftovers(None) == ([left.folder], [])
    assert read(left)['events'][-1]['text'] == 'there is no recording'


def test_a_broken_file_stops_nothing_and_its_trial_keeps_the_recording(tmp_path):
    store = DataStorage(tmp_path)
    folder = tmp_path / 'subjects' / 'S01' / 'trials'
    texts = {
        '2026-01-01_10-00-00': 'trial: [half',  # what a full disk or a power cut can leave
        '2026-01-01_11-00-00': '',
        '2026-01-01_12-00-00': '- a list\n',
        '2026-01-01_13-00-00': 'outcome: open\n',
    }
    for name, text in texts.items():
        (folder / name).mkdir(parents=True)
        (folder / name / FILE).write_text(text)
    left = store.open_trial('A00', 'Walk', [], [], [])
    recording = tmp_path / 'bag_3.mcap'
    recording.write_text('data')
    closed, problems = DataStorage(tmp_path).close_leftovers(recording, left.folder)
    assert closed == [left.folder] and (left.folder / RECORDING).read_text() == 'data'
    assert len(problems) == 4 and all('cannot be read' in problem for problem in problems)
    for name, text in texts.items():  # nobody touched them: they can be repaired
        assert (folder / name / FILE).read_text() == text
        assert not (folder / name / RECORDING).exists()

    # now the trial that was recorded has the broken file
    broken = folder / '2099-01-01_10-00-00'
    broken.mkdir()
    (broken / FILE).write_text('')
    recording.write_text('more')
    assert DataStorage(tmp_path).close_leftovers(recording, broken)[0] == []
    assert (broken / RECORDING).read_text() == 'more' and (broken / FILE).read_text() == ''


def test_a_full_disk_ends_nothing_and_the_trial_is_complete_when_there_is_room(tmp_path):
    store = DataStorage(tmp_path)
    trial = store.open_trial('S01', 'Walk', [], [], [])
    before = (trial.folder / FILE).read_text()
    recording = tmp_path / 'bag_3.mcap'
    recording.write_text('data')
    with full_disk():
        trial.event('RUN: the operator: start Walk')
        assert trial.unsaved
        assert (trial.folder / FILE).read_text() == before  # not half of it, and not nothing
        assert not list(trial.folder.glob('*.new'))
        trial.close('completed')
        assert trial.keep(recording)  # it is moved, which needs no space
        late = store.open_trial('S01', 'Home', [], [], [])  # one that starts all the same
        assert late.unsaved
        # a session that starts does not end, and says what it cannot do
        closed, problems = DataStorage(tmp_path).close_leftovers()
        assert closed == [trial.folder] and 'cannot be written' in problems[0]
    for one in (trial, late):
        one.save()
        assert not one.unsaved
    assert read(trial)['outcome'] == 'completed' and read(late)['protocol'] == 'Home'
    assert [event['text'] for event in read(trial)['events']] == ['RUN: the operator: start Walk']


def test_a_recording_that_exists_is_never_denied(tmp_path):
    """The disk was full at the end: the file of the trial is old, and its recording is there."""
    trial = DataStorage(tmp_path).open_trial('S01', 'Walk', [], [], [])
    (trial.folder / RECORDING).write_text('data')
    assert DataStorage(tmp_path).close_leftovers() == ([trial.folder], [])
    texts = [event['text'] for event in read(trial)['events']]
    assert texts == ['the session ended while this trial was recorded']


def test_a_trial_has_copies_of_the_calibrations_in_use(tmp_path):
    store = DataStorage(tmp_path)

    def result(node, calibration, unit, raw=False):
        file = (
            f'subjects/S01/calibrations/{node}/{calibration}/{unit}/2026-12-31_10-00-00-123.yaml'
        )
        (tmp_path / file).parent.mkdir(parents=True)
        (tmp_path / file).write_text(f'{node} {unit}')
        if raw:
            (tmp_path / file).with_suffix('.mcap').write_text(f'raw {unit}')
        return file

    used = {
        '/human/emg': {
            'mvc': {
                'right_soleus': result('human/emg', 'mvc', 'right_soleus', raw=True),
                'left_soleus': None,
                'right_vastus': 'not saved',
            }
        },
        '/devices/left/calibration': {
            'torque_zero': {'knee': result('devices/left/calibration', 'torque_zero', 'knee')}
        },
        '/devices/right/calibration': {'torque_zero': {'knee': None}},
    }
    trial = store.open_trial('S01', 'Walk', [], [], [], used)
    assert store.keep_calibrations(used, trial.folder) == []
    copies = trial.folder / 'calibrations'
    assert {str(file.relative_to(copies)): file.read_text() for file in copies.glob('*/*')} == {
        'mvc/right_soleus.yaml': 'human/emg right_soleus',
        'mvc/right_soleus.mcap': 'raw right_soleus',
        # the other device has a calibration of this name too
        'devices_left_calibration_torque_zero/knee.yaml': 'devices/left/calibration knee',
    }
    assert read(trial)['calibrations'] == used  # where the originals are

    used['/human/emg']['mvc']['left_soleus'] = 'subjects/S01/gone.yaml'
    (missing,) = store.keep_calibrations(used, trial.folder)
    assert 'gone.yaml' in missing
    assert not list(copies.glob('*/*.new'))


# -- The recordings that the recorder leaves ----------------------------------------------------

HEADER, METADATA, CHUNK, DATA_END = 0x01, 0x0C, 0x06, 0x0F


def test_the_newest_recording_is_one_with_messages(tmp_path):
    """The recorder opens its next file at once, and closes it empty when the session ends."""
    trial = mcap(tmp_path / 'bag_1.mcap', HEADER, METADATA, CHUNK, DATA_END)
    mcap(tmp_path / 'bag_2.mcap', HEADER, METADATA, DATA_END, CHUNK)  # only what follows the data
    (tmp_path / 'bag_3.mcap').write_text('')
    assert newest(tmp_path) == trial
    assert newest(tmp_path / 'nothing') is None
    whole = trial.read_bytes()
    trial.write_bytes(whole[: whole.index(b'\x06') + 12])  # the recorder was killed
    assert has_messages(trial)


def test_a_recording_that_no_trial_got_is_not_deleted(tmp_path):
    recorder = Recorder(tmp_path / '.recorder', [], [])
    assert recorder.clear() == []
    for number in (1, 2):
        mcap(recorder.bag / f'bag_{number}.mcap', HEADER, CHUNK)
    mcap(recorder.bag / 'bag_3.mcap', HEADER, METADATA)  # this one has no messages
    kept = recorder.clear()
    assert len(set(kept)) == 2 and all(has_messages(file) for file in kept)
    assert {file.parent for file in kept} == {tmp_path / 'unassigned'}
    assert not recorder.bag.exists()


def test_the_note_of_the_recorder_says_whose_recording_it_has(tmp_path):
    store = DataStorage(tmp_path)
    recorder = Recorder(store.staging, [], [])
    assert recorder.held() is None
    trial = store.open_trial('S01', 'Walk', [], [], [])
    recorder.hold(trial)
    assert Recorder(store.staging, [], []).held() == trial.folder  # as the next session
    recorder.hold()
    assert recorder.held() is None
    for wrong in ('', '..', 'subjects/S01/trials/gone'):
        recorder.note.write_text(wrong)
        assert recorder.held() is None


def test_a_trial_keeps_the_setup_that_it_ran_with(tmp_path):
    setup = tmp_path / 'horus_study_x' / 'study.yaml'
    (setup.parent / 'exo').mkdir(parents=True)
    setup.write_text('title: Study\n')
    (setup.parent / 'exo' / 'controllers.yaml').write_text('gain: 1.0\n')
    changed = {'/devices/exo/safety_controller': {'knee.max': 1.0}}
    store = DataStorage(tmp_path / 'data')
    trial = store.open_trial('', 'Walk', [], [], [], setup=str(setup), changed=changed)
    (setup.parent / 'exo' / 'controllers.yaml').write_text('gain: 2.0\n')  # after the trial
    assert (read(trial)['setup'], read(trial)['changed_settings']) == ('study', changed)
    assert (trial.folder / 'setup' / 'study.yaml').read_text() == 'title: Study\n'
    assert (trial.folder / 'setup' / 'exo' / 'controllers.yaml').read_text() == 'gain: 1.0\n'

    trial = store.open_trial('', 'Walk', [], [], [], setup=str(tmp_path / 'gone' / 'x.yaml'))
    assert 'settings of the setup are not kept' in read(trial)['events'][0]['text']
    assert read(store.open_trial('', 'Walk', [], [], []))['setup'] == ''  # a setup need not say it


def test_the_topics_of_a_recording(tmp_path):
    every = Recorder(tmp_path, [], ['/rosout', '/manager/(a|b)/'])
    assert every.records('/tf_static') and every.records('/manager/c')
    assert not every.records('/rosout') and not every.records('/x/manager/a/values')
    assert not every.records('/walk/_action/status')  # hidden, as for the recorder
    some = Recorder(tmp_path, ['/horus/'], ['/horus/session'])
    assert some.records('/horus/state') and not some.records('/tf_static')
    assert not some.records('/horus/session/state')


def test_the_selected_subject_is_remembered(tmp_path):
    store = DataStorage(tmp_path)
    assert store.selected() == ''
    store.create('S01')
    store.select('S01')
    assert DataStorage(tmp_path).selected() == 'S01'  # as a session that starts again
    store.select('')
    assert DataStorage(tmp_path).selected() == ''
    store.select('S02')  # a subject whose folder is gone is not selected again
    assert DataStorage(tmp_path).selected() == ''
    (tmp_path / '.subject').write_text('../x\n')
    assert DataStorage(tmp_path).selected() == ''
