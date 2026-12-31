# horus_supervisor

Decides who may move the devices. The supervisor has one operating mode for the whole system, runs the protocol that
the operator chose, and stops everything when something that matters breaks.

It never commands a joint, and a device does not need it to stop: when the supervisor goes silent, the safety controller
of each device stops it.

## Use

A setup starts it with everything that it needs:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

Be the operator, from another terminal (see [horus_commander](../horus_commander/README.md)):

```bash
horus run Walk
```

The emergency stop, the reset, and the state:

```bash
horus estop
```

```bash
horus reset
```

```bash
horus status
```

The same with the topics and services of ROS alone. First a heartbeat that is left running, then a start:

```bash
ros2 topic pub -r 4 /horus/supervisor/heartbeat std_msgs/msg/String "{data: me}"
```

```bash
ros2 service call /horus/supervisor/command horus_msgs/srv/SupervisorCommand "{command: 0, protocol: Walk, requester: me}"
```

```bash
ros2 topic pub --times 3 /horus/supervisor/estop horus_msgs/msg/EmergencyStop "{source: me, pressed: true}"
```

## How it works

### Modes

| Mode | Who may move the devices |
|---|---|
| `INIT` | nobody: it still waits for something |
| `STANDBY` | nobody: ready, and the place for setup |
| `RUN` | the protocol, or a program |
| `RECOVERY` | the recovery of the protocol, after it failed |
| `EMERGENCY_STOP` | nobody, until the operator resets |

| From | What happens | To |
|---|---|---|
| `INIT` | everything is there | `STANDBY` |
| `STANDBY` | start | `RUN` |
| `RUN`, `RECOVERY` | stop, or the tree is done | `STANDBY` |
| `RUN` | the protocol fails, and has a recovery | `RECOVERY` |
| `RUN` | the protocol fails, and has none | `STANDBY`: the devices stay where they are |
| `RECOVERY` | the recovery fails | `EMERGENCY_STOP` |
| `RUN`, `RECOVERY` | the operator is lost | `EMERGENCY_STOP` |
| any | emergency stop, or a fault | `EMERGENCY_STOP` |
| `EMERGENCY_STOP` | reset, when nothing is missing but the operator, and there is no fault or the device that failed could be started again | `INIT` |

Anything else is refused, with the reason. A protocol is never continued: after a stop it starts again from its beginning.

A failure is not a fault. When a step fails, its protocol fails, and a `recovery` may follow. When a device or a source that
the session needs breaks, it is always an emergency stop.

### What a protocol can have

```yaml
protocols:
  start:
    - Walk: {recovery: Recovery, needs: [/human/emg/mvc]}
    - Home: {record: false}
```

- **`recovery`** is a tree that runs by itself after the protocol failed, such as one that goes home. A recovery that names
  only one device moves nothing else.
- **`needs`** are calibrations, each as `<node>/<calibration>`. The protocol starts only when every unit of each has a result
  for the subject.
- **`record: false`** leaves no trial. The protocol then starts also when the recorder is not ready.

### When a start is refused

The answer has the reason, and nothing has started then: no trial and no movement.

| Reason, for example | Counts for |
|---|---|
| `not possible in INIT` | everything |
| `exo: the actuators are off`, or the device is switched off | a protocol that moves the device, or whose recovery does, and a program that names it |
| `not calibrated: /human/emg mvc right_soleus` | a protocol with `needs`. Also a node that is silent for 3 s, or that has no unit yet because its sensor sends nothing |
| `exo: its safety controller has not taken the limits of the subject: …`, or the calibration node of the device is silent or has another subject | a protocol that moves the device, and a program that names it |
| `the recorder is not ready`, `the session is silent` | everything that is recorded, unless `needs_recording` is false |
| `exo has no behavior 'wlak'` | a protocol with a wrong name, in its steps or in those of its recovery |

A protocol that cannot start is in the warnings of the state before anybody asks for it. A limit that was never measured for
the subject is a warning too: the full range of the device counts then. **A recovery is never refused:** it must always be able
to bring a device back.

A file that cannot be read, a step of an unknown kind, or two trees with the same name keep the supervisor in `INIT`.

### A program

A program, such as a Python script, can move devices without a protocol file (`COMMAND_PROGRAM`). It is `RUN` like any
other: the program names the devices, only those may move, it is always recorded, and everybody can stop it. It asks the
generator servers for behaviors itself, and says when it is done (`COMMAND_DONE`). It must send a heartbeat under its name, so
a program that dies is an emergency stop. A setup can forbid programs with `programs: false`.

### More than one device

There is one mode for all devices: one person wears them, and a stop is for all of them. The state says in `may_move` which
devices the mode is for: those that the steps of the tree name in `device`, or that the program named. A device that is not in
the list does not move, and its safety controller refuses every command. With one device a step needs no `device`.

### What is a fault

Every device and sensor says on `/diagnostics` how it is, at least once per second.

| Source | An error, or silence |
|---|---|
| the safety controller and the generator server of each device, and the names in `critical` | a fault: `EMERGENCY_STOP`, and no reset until it is gone |
| any other | a warning in the state: the run continues |

In `RUN` and `RECOVERY` an error stops the devices when it arrives, also one that is gone a moment later. Silence, and an error
while nothing moves, are looked for every 50 ms.

**A node that the operator stops is no fault while nothing moves.** A critical one is then in `waiting`, with the reason
`/sensors/emg is stopped: start it`, and nothing starts. The same counts for the other critical sources that are not of a
device, because they may live on its data, such as `/human/emg`. In `RUN` and `RECOVERY` it is a fault at once.

**When a device fails,** its generator server says why, and that is the reason of the stop, for example
`exo: the hardware 'exo' is inactive`. When several fail together, the reason names all of them. A reset starts the device
again, and is answered when it works, or with the reason why it does not. The crash of a driver is a fault too:
`exo: its program (ros2_control_node) ended: start the setup again`, and a reset cannot help there.

### Switching a device and its actuators

| Command | What it does |
|---|---|
| `COMMAND_ACTUATORS_ON`, `COMMAND_ACTUATORS_OFF` | the actuators only. The device stays connected, measures, and can be calibrated |
| `COMMAND_SWITCH_ON`, `COMMAND_SWITCH_OFF` | the whole device: its link is opened or closed, for example to take it off the person |

- Neither works while a protocol runs. In an emergency stop the actuators can go off, and nothing goes on before the
  reset.
- A device whose actuators are off is in `actuators_off`, and one that is off in `switched_off`. Neither is a fault:
  nothing waits for it, and the other devices go on.
- **A reset gives no power.** Actuators that were off, that went off after a stop (`off_after_stop` of the generator server), or
  whose generator server started again, stay off until somebody switches them on.
- What does not come on within `recovery_timeout` is switched off again, and the reason says why.

### The operator

An operator, at the console, in a program or on the page, sends a heartbeat with a name. Without one the supervisor waits
in `INIT`. Who starts a protocol says the same name (`requester`): from then on only that heartbeat counts, and when it is
lost while the devices may move, it is an emergency stop. So a page that somebody forgot elsewhere does not keep a protocol
alive. An operator must have been there for 1 s before a start: what was sent over a link that stood still arrives all at
once when it comes back. With `heartbeat_timeout: 0` no operator is needed, which is meant for a robot without a person in it.

### The emergency stop

An emergency stop says whether it is pressed, again and again, so a lost message does not matter. A reset is refused while
one is pressed, or until one that said so has been silent for 1 s. A real button is named in `buttons`: then nothing
starts before it has spoken, and its silence is a fault.

A supervisor that starts again does not release a stop: the safety controllers see by `started` in its state that it is
another one, stay stopped, and the operator resets.

### Calibrations that a protocol runs

A step `Calibrate` (see [horus_bt](../horus_bt/README.md)) runs a calibration of a node. While it runs, the state lists it in
`calibrating`, and that node allows it although a protocol runs. Every other calibration stays refused.

## Interface

| Topic or service | Type | Meaning |
|---|---|---|
| `~/state` | `horus_msgs/SupervisorState` | out, 20 Hz and at every change: the mode, which devices may move, why, and what is wrong |
| `~/command` | `horus_msgs/SupervisorCommand` | service: start, stop, reset; a program begins and is done; switch a device or its actuators |
| `~/estop` | `horus_msgs/EmergencyStop` | in: every emergency stop says whether it is pressed. The safety controllers read it too |
| `~/heartbeat` | `std_msgs/String` | in: an operator is there, with its name |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | in: how the devices and the sensors are |
| `/horus/session/state` | `horus_msgs/SessionState` | in: the subject, and whether a trial can be recorded |
| `/horus/calibrations` | `horus_msgs/CalibrationState` | in: which units have a result, and whether the limits of the subject are applied |
| `/horus/lifecycle_manager/stopped` | `horus_msgs/StoppedNodes` | in: the nodes that the operator stopped |
| `/devices/<device>/generator_server/state` | `horus_msgs/DeviceState` | in: what each device does, why it failed, and the behaviors that it has |
| `/devices/<device>/generator_server/switch_device` | `horus_msgs/SwitchDevice` | called in a reset, and when the operator switches a device or its actuators |

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `devices` | [] | names, e.g. `exo` for `/devices/exo`. Without one nothing can move, and a protocol only records |
| `critical` | [] | names of more sources that the session needs. An empty name, `['']`, is none |
| `source_timeout` | 2.0 | a source is silent after this time [s] |
| `buttons` | [] | the emergency stops that must be there, by their `source` |
| `heartbeat_timeout` | 2.0 | the operator is lost after this time [s], 0: not needed |
| `recovery_timeout` | 5.0 | in a reset and when a device is switched, its generator server must answer within this time [s] |
| `position_timeout` | 0.05 | for `AtPose`: a joint whose position is not a number counts as where it was for this time [s] |
| `joint_states_timeout` | 0.5 | for `AtPose`: positions that came longer ago count as none [s] |
| `trigger_timeout` | 4.0 | for `SendTrigger`: longest wait for a driver to say that it gave the pulse [s] |
| `tree_files` | | XML files with the trees |
| `leaf_plugins` | [] | libraries with more steps |
| `triggers` | [] | who gets the trigger of the step `SendTrigger`: full names of services, each a `std_srvs/Trigger` |
| `protocols` | | trees that the operator can start |
| `<protocol>.needs` | [] | calibrations that it needs, each as `<node>/<calibration>` |
| `<protocol>.recovery` | "" | tree that runs by itself after it failed; empty: the devices stay where they are, in `STANDBY` |
| `<protocol>.record` | true | the session records it as a trial |
| `programs` | true | a program may move devices without a protocol |
| `needs_recording` | true | a trial starts only when the session is ready to record it. A recorder that fails during a trial stops nothing |

## Extend

A new protocol is a tree in an XML file: see [horus_bt](../horus_bt/README.md). The modes are fixed.

## Test

Without a robot: `test_mode_machine` (every event in every mode), `test_source_monitor` and `test_calibration_monitor` (every
kind of problem), `test_start` (what refuses a start), `test_protocols` (wrong names, and what follows a protocol that fails),
`test_devices`, `test_device_switch`, `test_switch_device` and `test_actuators` (switching, failures and the reset), and
`test_supervisor_end` (the node ends, also when its trees are wrong). The whole system, with everything that can break, is
tested in [horus_system_tests](../horus_system_tests/README.md).
