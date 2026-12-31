# horus_session

Keeps what a session produces. The session node knows the subject, and records every trial: each protocol that
runs leaves a folder with a recording of every topic, the settings and calibrations that were in use, and a file that says
what happened.

It never commands anything. A trial starts only when the session is ready to record it, unless the supervisor is told
otherwise (`needs_recording`), and a recording that fails during a trial stops no device.

## Use

A setup starts it with the rest:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

Select a subject, run a protocol, and mark a moment of it from another terminal (see
[horus_commander](../horus_commander/README.md)):

```bash
horus subject S01 --create
```

```bash
horus run Walk
```

```bash
horus mark "the subject stumbles"
```

When the protocol has ended, `horus run` prints the folder of the trial. As tables, for a program that knows no ROS:

```bash
horus export ~/horus_data/subjects/S01/trials/<trial>
```

## How it works

### Folders

```
<data_root>/subjects/<subject>/trials/<trial>/trial.yaml       what happened
                                              recording.mcap   every topic, a rosbag
                                              once.mcap        what was published once, before the trial
                                              setup/           the setup that ran, with everything it used
                                              parameters.yaml  every setting of the nodes of HORUS, with the defaults
                                              calibrations/    the calibrations that were in use, with their raw data
                                              <device>.urdf    the robot description of each device
                                              human.urdf       the body of the subject, as it was shown
                                              subject.yaml     the body measurements, as they were
```

- The name of a trial is the time at which it started. One without a subject goes to `no_subject`. No subject can have that
  name, nor `none`, which means nobody when a setup is started.
- The files of the subject can be corrected later, so each trial has its own copies: a trial is complete without the rest of
  the data.
- `setup/` has the setup file with all its settings, the model and the controllers of each device, the behavior trees, and the
  version and the commit of each package. The settings are written as they are, so a password or a key does not belong in a
  setup: give the driver the name of a file that holds it.
- `parameters.yaml` is a parameter file of ROS. A setting in the setup that its node does not have, such as a typing error, is a
  warning.
- A recording that belongs to no trial is kept in `<data_root>/unassigned`. No recording is ever deleted.

### Trials

A trial starts when a protocol or a program starts (the supervisor enters `RUN`), and ends when the supervisor is back in
`STANDBY`. A protocol with `record: false` in the setup is none: it leaves no folder, and does not wait for the recorder.

| What happened | Outcome in `trial.yaml` |
|---|---|
| the protocol ran to its end | `completed` |
| the operator stopped it | `stopped` |
| the protocol failed, whether a recovery followed or not | `failed` |
| an emergency stop, by the button or by a fault | `emergency_stop` |
| the session ended, or the supervisor went silent for 10 s | `interrupted` |

- After an emergency stop the recording goes on, because what follows a stop matters. It ends with the reset, or
  after `record_after_stop`.
- The subject cannot change while a trial is recorded, or while a device may move. After a change the session waits, at most
  5 s, until the calibrations and the body are those of the new subject: "not the data of the subject yet".
- A subject who uses other insoles or other lengths than the setup was started with is refused: the drivers read them when
  they start, so the setup is started again for that subject (see [horus_launcher](../horus_launcher/README.md)).
- The selected subject is remembered: a session that starts again, after a crash or the next day, comes back with it.
- `trial.yaml` is written when the trial starts and after every change. A trial that a dead session left open is closed as
  `interrupted` by the next one, and gets what was recorded.

`trial.yaml` holds the subject, the protocol, the devices, the calibrations, the start and the stop, the outcome,
the events (every change of mode with its reason, and every fault and warning once), the marks of the operator, the
setup file, and the settings that were changed while the system ran.

### Marks

A mark is a moment of the trial that the operator wants to find again: a stumble, a pain, the start of a task. The moment
counts, so it is marked at once, and its text can come later, also after the trial, until the next one starts.

```yaml
marks:
- number: 1
  time: '2026-12-31T10:15:32.120+01:00'
  seconds: 12.413                      # since the trial started
  text: the subject stumbles
```

The marks are also in `~/state`, so the recording has each one at its moment. A text that is written after the trial is in
`trial.yaml` only.

### Calibrations

`calibrations` in `trial.yaml` says what every node that calibrates used when the trial started:

```yaml
calibrations:
  /human/emg:
    mvc:
      right_rectus_femoris: subjects/S01/calibrations/human/emg/mvc/right_rectus_femoris/2026-12-31_20-42-12-820.yaml
      right_biceps_femoris: null
```

| Value | Meaning |
|---|---|
| a file, relative to `data_root` | the result that was in use. The trial has a copy in `calibrations/` |
| `not saved` | it was calibrated without a subject, so there is no file |
| `null` | it was not calibrated |

A calibration that is made or loaded during the trial, such as by a step of the protocol, is an event with its file. A node
that said nothing for 3 s is left out.

### The recording

The recorder is a node of its own, `/session_recorder`, on the writer of rosbag2. It runs for the whole session and listens to
every topic from the start, but writes only during a trial. So a trial is recorded from its first moment, and nothing is
started while a device moves.

**It is compressed while it is written**, block by block, so nothing is left to do after a trial, and any tool that reads mcap
opens it.

**It loses nothing without saying so.** It keeps 10 s of each topic while the computer is busy, where rosbag2 alone keeps as
many messages as the sender, mostly 10. When something is missing all the same, the trial says which topic, when, and for how
long (`max_gap`). A pause of the whole computer of more than about 1 s can still lose messages, because the network buffer of
the system is full by then; an administrator can make it larger (`net.core.rmem_max`).

A message that is published once and kept for who comes later, such as `/tf_static`, was sent long before the trial. The
session collects these, and writes them into `once.mcap` with the time at which the trial started. Play both files to have them
all:

```bash
ros2 bag play -i once.mcap -i recording.mcap
```

What the recording of a trial lacks is `problem` in `~/state`, until the next trial starts: `horus run` prints it, and the page
shows it.

| `problem`, for example | What to do |
|---|---|
| `/sensors/imus/inertial: nothing for 0.31 s, 4.2 s after the start` | messages are missing there: look at the sensor, or at how busy the computer was |
| `no joint angle of the person: is the pose calibrated?` | the node for the joint angles ran and gave none during the trial |
| `once.mcap is not complete: /sensors/emg/emg_info had not arrived yet` | the trial started within a second after that node: repeat it when you need that topic |
| `the recorder stopped by itself: the rest of the trial is not recorded` | a new recorder starts when no device may move |
| `only 150 MB are free in …: its recording may be cut` | make space. Below 2 GB there is a warning, below 200 MB no trial starts |

Limits:

- A topic that is published once only, and that appears during a protocol, is not in `once.mcap` of that trial.
- When several nodes publish such a topic, such as `/tf_static`, the last 50 messages are kept. The frames of the device and
  of the body can be made from their files in the trial.
- The messages are stamped with the clock of the computer when they arrive. In a setup with a `simulation`, such as
  `demo_sim`, the stamps inside the messages are in simulated time.
- A session that starts while a protocol runs does not record that protocol.

## Interface

| Topic or service | Type | Meaning |
|---|---|---|
| `~/state` | `horus_msgs/SessionState` | out, at every change and once per second: the subject, the trial and its folder, its marks, how the last one ended and what it lacks, whether the recorder is ready, and the drivers of the setup with their buttons |
| `~/select_subject` | `horus_msgs/SelectSubject` | select the subject, and make it if asked |
| `~/list_subjects` | `horus_msgs/ListSubjects` | the names of the subjects that exist, and the one that is selected |
| `~/mark` | `horus_msgs/MarkTrial` | mark this moment of the trial that is recorded, or write the text of a mark |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, 2 Hz: ready, recording, or what is wrong with the recorder, the disk or the settings |
| `/horus/supervisor/state` | `horus_msgs/SupervisorState` | in: the mode, which starts and ends the trials |
| `/devices/<device>/robot_description`, `/human/robot_description` | `std_msgs/String` | in: saved into each trial |
| `/horus/calibrations` | `horus_msgs/CalibrationState` | in: the calibration files that each node uses |
| `/human/joint_states` | `sensor_msgs/JointState` | in: whether a trial has any joint angle of the person |
| `/parameter_events` | `rcl_interfaces/ParameterEvent` | in: a setting that is changed while the system runs |
| every topic that is published once | | in: kept for `once.mcap` |
| the parameter services of the nodes below `/horus`, `/human` and `/devices` | | called while nothing moves, for `parameters.yaml` |

The recorder has the services `/session_recorder/start` and `/session_recorder/stop` (`std_srvs/Trigger`), and says on
`/session_recorder/closed` which file it closed. Only the session uses them.

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `data_root` | `~/horus_data` | folder of the subjects |
| `topics` | all | the only topics that are recorded, as regular expressions; a topic name is one too |
| `not_recorded` | `/rosout`, `/parameter_events`, the statistics of the controller manager | regular expressions of topics that are always left out, also of those in `topics` |
| `record_after_stop` | 10.0 | a trial with an emergency stop that is not reset ends after this time [s] |
| `max_gap` | 0.05 | the trial says when a sensor, or the joints of a device, sent nothing for longer than this and than 10 times their period [s] |
| `setup`, `devices` | | the setup file that runs, and the names of its devices. The launcher fills both |

They are set in the setup, under `settings` and `/horus/session`. A list cannot be empty in a parameter file: to have all
topics, leave the line out.

## Test

- **Without ROS:** `test_data_storage` (the names of subjects, the files of a trial, a dead session, a full disk, the copies),
  `test_trial_recording` (which recording belongs to which trial, with a recorder that is late, slow or gone),
  `test_node_settings` (how the nodes are asked), `test_drivers` (the buttons), and `test_topic_monitor` (how a gap is found).
- **With the real recorder** and nodes that only talk: `test_session`, and `test_recorder_node` (messages that waited while the
  recorder found their topic are written at once, not one by one).
- **The whole system,** in [horus_system_tests](../horus_system_tests/README.md): `test_session` (a complete
  trial, every outcome, marks, triggers, a recorder and a session that end during a trial) and `test_session_settings`
  (a protocol that is not recorded, and only the listed topics).
