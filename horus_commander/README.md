# horus_commander

HORUS from Python and from the console. The class `Horus` does everything that an operator or a study does: run a
protocol, or move the devices with a program of its own, select the subject, calibrate, stop. The tool `horus` does the
same from a terminal, one command each. The class `Recording` reads what a trial recorded. None of them needs the web page.

## Use

Start a setup, here the demo without the page:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo web:=false
```

From another terminal:

```bash
horus status
```

```bash
horus run Walk
```

The same from Python:

```python
from horus_commander import Horus

with Horus() as horus:
    horus.select('S01', create=True)
    horus.run('Walk')
```

A study of your own, without a protocol file ([examples/two_speeds.py](examples/two_speeds.py)):

```bash
ros2 run horus_commander two_speeds.py
```

```python
with Horus() as horus, horus.program('exo', name='two_speeds') as exo:
    exo.run('home')
    for speed in (0.5, 1.0):
        horus.mark(f'walks at {speed} of its speed')
        exo.run('walk', duration=6.0, speed=speed)
    exo.run('home')
```

What the trial recorded, as tables, with HORUS or without it:

```bash
horus export ~/horus_data/subjects/S01/trials/<trial>
```

```python
from horus_commander import Recording

trial = Recording('~/horus_data/subjects/S01/trials/<trial>')
knee = trial.table('/devices/exo/joint_states')
knee['time'], knee['right_knee_sagittal/position']
```

## How it works

- **The rules are the same for everybody.** The class uses the topics, services and actions that the page uses. The
  supervisor decides, the safety controllers limit and stop, and the session records a program as a trial, under its
  name.
- **A program moves only the devices that it names**, one or several at the same time.
- **You are the operator.** From the first `start`, `run`, `program` or `ready` on, the object sends a heartbeat. When
  your program dies while the devices move, that is an emergency stop. Its end, Ctrl-C and an error in it stop the
  devices in order; the error is written into the trial. A program that may hang says `within`: when it uses the object for so
  long not at all, HORUS stops it too.
- **A walk ends with its step.** After its `duration`, or with `finish()`, it completes the stride that runs, so it can take a
  little longer. `stop()` and `cancel()` end it at once, where it is.
- **A mark is a moment of the trial.** While `horus run` or `horus move` runs in a terminal, Enter marks the moment, with
  what you typed before it. `horus mark` from another terminal does the same, but the command first has to find HORUS, so
  it marks a moment that comes about a second later. In a program `mark` is there at once.
- **What HORUS refuses is a `HorusError`** with the reason as its text, such as `arm is switched off`.
- **The emergency stop of the class waits until HORUS says that it stopped.** It does not replace a physical one.
- A terminal needs no settings: the tool and the class choose the middleware of HORUS themselves, unless
  `RMW_IMPLEMENTATION` is set. They look for HORUS in this computer, and with `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`,
  which ROS sets in every terminal, also in the network.

### The tables of a trial

`horus export` writes a CSV file for each topic, into the folder `export` of the trial. The class `Recording` gives the same
tables as arrays of NumPy, by column name.

| File | Content |
|---|---|
| `<topic>.csv` | one row for each message, and one column for each value, by name, such as `right_knee_sagittal/position` |
| `contents.csv` | for each file: its topic and type, how many rows, how many per second, whether its time is the measurement (`measured`) or the arrival (`received`), how much later the messages arrived [s], and how late the values are because of a filter [s] |
| `events.csv` | the events and the marks of the trial |

- **All times are on one clock:** seconds since the trial started, as the times of the marks. In a simulation too.
- What is always empty has no column.
- A topic whose message has other fields now than when it was recorded is left out, with the reason. Export it with the version of
  HORUS that recorded it; `setup/used/versions.yaml` in the trial names it.

## Interface

| Command | What it does |
|---|---|
| `horus status [--watch]` | the mode, what runs, and what is wrong |
| `horus protocols`, `horus run <protocol>` | list the protocols; run one to its end |
| `horus move <device> <behavior> [--duration s] [--speed share] [--input name=value]` | run one behavior |
| `horus finish [device]` | let the walk that runs end its step. The protocol goes on |
| `horus stop`, `horus estop`, `horus reset` | stop; emergency stop; release it |
| `horus subject [name] [--create] [--measure height=1.75]` | list the subjects, or select one, and write what was measured |
| `horus subject [name] [--limits] [--limit right_knee_sagittal=0:95]` | how far the joints of the subject go [degrees]; write it for one |
| `horus mark ["text"] [--number n]` | mark this moment of the trial; with `--number`, write the text of that mark |
| `horus calibrate [node calibration] [--unit u] [--values v ...] [--duration s]` | list the calibrations, or run one |
| `horus calibrate <node> <calibration> --unit u [--saved\|--load number]` | list the saved results of a unit, the newest first; use one of them again |
| `horus device <name> [on\|off]` | how a device is; connect it, or close its link |
| `horus actuators <device> on\|off` | its actuators only |
| `horus setup [name\|stop] [--subject S01] [--create]` | list the setups, start one for a subject, stop it; it needs the launcher of `horus_bringup`. Without `--subject` it is the subject that was selected last, `none` is nobody |
| `horus sensor [name button] [--yes]` | list the sensors with their buttons, or press one. A button that asks first needs a yes, or `--yes` |
| `horus node [name start\|stop]` | list the nodes of the setup, start or stop one |
| `horus export <trial> [--into folder] [--topics regex]` | write what a trial recorded as tables |
| `horus new <urdf>` | make the package of a new device, or change it (see `horus_setup_assistant`); HORUS does not run for it |
| `horus attend` | only be the operator, for whoever uses the topics and services of ROS directly |

A command ends with 0, or with 1 and the reason. Ctrl-C ends what it started, and `run` still says where the recording is.

| Horus | |
|---|---|
| `run(protocol)`; `start(protocol)`, `wait()`, `stop()` | run a protocol to its end; or in steps. `wait` gives an `Outcome`: whether it succeeded, the reason, the folder of its trial, and what the recording lacks (`problem`) |
| `program(device, ..., name='', within=None)` | with `with`: move devices yourself. Gives a `Device` for each |
| `finish()`, `emergency_stop()`, `reset()` | let what moves end in its own way; stop everything; release it |
| `ready()`, `attend()` | be the operator, and wait until a protocol can start; only be the operator |
| `mode`, `state`, `problems`, `protocols` | what the supervisor says |
| `read(topic, max_age=None)` | the newest message of any topic. An older one than `max_age` is an error, so that a loop does not go on with data that stopped |
| `select(subject, create=False)`, `subject`, `subjects(setup='')`, `measure(height=1.75)`, `trial` | the session |
| `limits`, `limit(joint, least=None, most=None)` | how far the joints of the subject go [rad]; write it for one |
| `mark(text='', number=0)`, `marks` | mark this moment of the trial, or write the text of a mark; the marks of the trial |
| `calibrate(node, calibration, unit='', values=(), duration=0)`, `calibrations()` | |
| `saved_calibrations(node, calibration, unit)`, `load_calibration(node, calibration, unit, file)` | the saved results of a unit for the selected subject, the newest first, each with `file`, `time`, `result` and `used`; use one of them again |
| `sensors()`, `press(sensor, button)` | the drivers of the setup with their buttons, by node; press one, and get what the driver says. It never asks first |
| `setups()`, `start_setup(name, subject=None, create=False)`, `stop_setup()`, `nodes()`, `start_node(name)`, `stop_node(name)` | |
| `device(name)`, `node` | one device; the ROS node, for subscriptions of your own |

| Device | |
|---|---|
| `run(behavior, duration=None, speed=0, inputs=None)` | run a behavior to its end, or for a time |
| `start(behavior, speed=0, inputs=None)` | start it and go on; gives a `Goal` with `running`, `progress`, `wait()`, `finish()`, `cancel()` |
| `set({input: value}, duration=0)`, `inputs` | set what the behavior that runs takes, while it runs |
| `finish()` | let the behavior that runs end in its own way |
| `positions`, `state` | where its joints are, and what it does (`ready`, `moving: walk`, `failed: ...`) |
| `on()`, `off()`, `actuators_on()`, `actuators_off()` | connect it, or close its link; its actuators only |

| Recording | |
|---|---|
| `Recording(folder)`, `topics` | a trial, and the topics that it has with their types |
| `table(topic)` | its values by column name, and `time` |
| `messages(topic)` | the messages themselves |
| `events()`, `delay(topic)`, `write(into=None, topics='')` | the events and marks; how late a calculated topic is [s]; all tables as files |

## Extend

A loop on data of the person reads it with a `max_age`, and sets an input of the behavior that runs. Python and the
network make such a loop slow, some tens of times per second: a law that must be faster is a generator
(`horus_generator_core`) or a controller.

## Test

In this package, without HORUS: `test_reason` and `test_outcome` (why something ended, and which trial it left),
`test_switch` (a device that could not be switched), `test_work` (how long it waits for a driver that works),
`test_marks` (what is typed while something runs) and `test_recording` (the tables). On the demo with two devices, in
[horus_system_tests](../horus_system_tests/README.md): `test_commander` (the class), `test_console` (the tool, and
programs that end by themselves or die), `test_actuators` and `test_protocols`.
