# horus_control

The real-time part of HORUS: four controllers for ros2_control.

| Controller | What it does |
|---|---|
| `SafetyController` | the last step before the hardware, and the only one that commands the device: it limits and it stops |
| `GravityCompensation` | carries the weight of the device, through the safety controller |
| `FaultBroadcaster` | says which fault a device has |
| `InertialSensorBroadcaster` | gives the inertial sensors that a device straps on the person as data of the person |

It is not a certified safety function. A device still needs a firmware that makes it safe when the computer
fails, and a physical emergency stop.

## Use

The safety controller is one block in the settings of the controllers of a device:

```yaml
/**/safety_controller:
  ros__parameters:
    type: horus_control/SafetyController
    commands: [right_knee_sagittal/position]
    right_knee_sagittal/position: {on_stop: keep}
```

To try it alone, without the rest of HORUS, use four terminals. First, the simulated exoskeleton with gravity:

```bash
ros2 launch horus_sim exo.launch.py hw:=mujoco controller:=safety_controller controller_config:=$(ros2 pkg prefix --share horus_sim)/config/safety_controller.yaml
```

Second, the supervisor, which lets the device `exo` move (mode 2 is `RUN`):

```bash
ros2 topic pub -r 10 /horus/supervisor/state horus_msgs/msg/SupervisorState "{mode: 2, may_move: [exo]}"
```

Third, a behavior, which bends the right knee:

```bash
ros2 topic pub -r 50 /devices/exo/safety_controller/reference control_msgs/msg/DynamicJointState "{joint_names: [right_knee_sagittal], interface_values: [{interface_names: [position], values: [1.0]}]}"
```

Fourth, what the safety controller says:

```bash
ros2 topic echo /devices/exo/safety_controller/state
```

Close the behavior with Ctrl+C. It went silent without an end, so the device stops, and starting it again does not
move the device. To reset, close the supervisor too, and do what the supervisor does when the operator resets: mode 5
(`EMERGENCY_STOP`), then mode 1 (`STANDBY`).

```bash
ros2 topic pub --times 3 /horus/supervisor/state horus_msgs/msg/SupervisorState "{mode: 5}"
```

```bash
ros2 topic pub --times 3 /horus/supervisor/state horus_msgs/msg/SupervisorState "{mode: 1}"
```

## How it works

### States

```mermaid
stateDiagram-v2
  [*] --> idle
  idle --> pass: a behavior starts, and the supervisor allows it
  pass --> idle: it ends, or may not move any more
  pass --> stop: something is wrong
  idle --> stop: emergency stop
  stop --> idle: the operator resets
```

| State | When | What each command does |
|---|---|---|
| idle | no behavior runs, or the supervisor does not let this device move | its `on_idle` |
| pass | a behavior runs, and the supervisor lets this device move | follows the reference, inside its range. One that nobody gives: its `on_idle` |
| stop | something went wrong, or the emergency stop was pressed | its `on_stop`, until the operator resets |

### Commands

The settings list what the controller commands, each as `<name>/<interface>`, and give each one line. It treats all of them
in the same way, a joint or not, and a joint may have several, such as a position, two gains and a torque:

```yaml
commands: [right_elbow_sagittal/position, right_biceps_brachii/pulse_width, right_biceps_brachii/current]
right_elbow_sagittal/position: {on_stop: keep}                             # a joint
right_biceps_brachii/pulse_width: {min: 0.0, max: 0.0003, on_stop: 0.0}    # a stimulation channel [s]
right_biceps_brachii/current: {min: 0.0, max: 0.06, on_stop: 0.0}          # and its current [A]
```

`on_idle` says what a command does while nothing is wrong and no behavior gives it. `on_stop` says what it does after a
stop. `on_stop` has no default; `on_idle` is the same when it is not given. Each is one of two things:

| Value | What the command does |
|---|---|
| `keep` | it keeps its value. A position: the joint keeps its pose |
| a number of its range, without quotes | it gets that number at once. A position goes there as fast as its joint may |

What this means for a joint is a choice of who sets it. The controller refuses nothing because of its kind, and has no
spring and no brake of its own: with `right_knee_sagittal/effort: {on_stop: 0.0}` **a raised leg falls**. A device that must
stay stiff or brake after a stop does it with its own gains, as commands with a number here, or in its driver. The log warns
of two lines that move a joint without a behavior: a position with a number, and a velocity or a torque with `keep`.

`rate` is the fastest change of a command per second while a behavior gives it, so that a torque rises with a ramp. The
numbers of `on_idle` and `on_stop` come at once.

The range of a command:

| Command | Its range |
|---|---|
| a joint in `position`, `velocity` or `effort` | the limits of the joint in the URDF. `min` and `max` can only make it smaller |
| any other | `min` and `max`, which it must have, in the unit of the command |

The controller does not start, and says why in its log, when a command has no `on_stop`, no range, `min` above `max`, a
value that is neither `keep` nor a number of its range, or a setting with another name. `position`, `velocity` and `effort`
always mean a joint with limits in the URDF, and a joint in position needs a velocity limit above zero: with zero it would
jump to its target.

When the controller starts, a position is where the joint is. Any other command has its `on_idle` number, or for `keep` the
value of its range closest to zero.

### What stops the device

| Cause | Reaction |
|---|---|
| the emergency stop topic, or the supervisor in `EMERGENCY_STOP` | stop, in the next control cycle |
| a running behavior is silent for `reference_timeout` | stop: "the reference was lost" |
| the supervisor is silent for `supervisor_timeout` while the device moves | stop: "the supervisor was lost" |
| a joint leaves its range by more than `range_tolerance` while the device moves | stop: "<joint> left its range" |
| a joint moves faster than its velocity limit and `speed_tolerance` while the device moves | stop: "<joint> moved too fast" |
| the measured torque of a joint is above its effort limit and `effort_tolerance` for `effort_timeout` while the device moves | stop: "<joint> has too much torque" |
| the position of a joint is not a number for `position_timeout` while the device moves | stop: "the position of <joint> is not known any more" |
| a controller above gives no command for `reference_timeout`, or is switched off, while the device moves | stop: "the controller above gives no command for <joint> any more" |
| a behavior ends: a reference without joints | idle, no reset needed |
| the mode changes to one without motion, or to one in which this device is not listed | idle, no reset needed |
| the hardware fails | ros2_control switches this controller off. What the joints do then is decided by the driver, see [CONTRACT.md](../CONTRACT.md) |

- The supervisor says in its state which devices may move (`may_move`). The controller finds its device there by the last
  part of its namespace: `exo` for `/devices/exo/safety_controller`.
- **A behavior that lost its permission cannot continue.** It has to end, and a new one to start. This holds after a stop,
  after a change of mode, and when the controller is activated again.
- **The operator resets a stop.** The supervisor enters `EMERGENCY_STOP` and then leaves it. Until it has entered it, the
  controller reports an error, and a warning from then on, so its own error does not block the reset. A supervisor that
  starts again does not release a stop.
- **While it is switched off** a position keeps the pose, and any other command has its `on_stop` number. A velocity or a
  torque with `keep` becomes zero there, because nobody watches the joint any more. It reports "the control loop is not
  running", which is a fault for the supervisor.

### The limits, and who watches them

The limits of a joint come from the URDF. A joint in position gets a target that is too far as a movement at its velocity
limit, and a velocity and a torque are cut.

The controller also watches where the joints are, in every cycle while the device moves, because a joint can go elsewhere
than it was told: a behavior commands torques, a person pushes, an actuator fails. It reads the position and the torque
of every joint that it commands, when the description gives them.

- **The range.** A joint that is already out of its range when a movement begins may come back, and not go farther out. So a
  recovery can still bring it back. A joint in position comes back at `return_speed`; a joint in torque does what the behavior
  says.
- **The speed** is the mean over 0.05 s, so the noise of a sensor does not stop the device.
- **The torque** is the value of the driver, before any calibration. When the torque sensor has a large offset, correct it in
  the driver, or make `effort_tolerance` larger. A joint whose torque is not measured is not watched for it: a warning in the
  log names it when the controller is configured.
- **The subject** makes the range smaller, never larger. The calibration of the device writes `subject_min` and `subject_max`,
  also for a joint in torque: the device stops when it leaves that range.

While the device is idle or stopped nothing of this counts: a person may move any joint.

`enforce_command_limits` of ros2_control must stay off. It switches the controller off when a joint is 0.01 rad beyond its
limit, and the device loses its torque.

### A controller above

Another controller can compute the command, such as a stock `pid_controller` that turns a position into a torque. It claims
`safety_controller/<name>/<interface>` in place of the interface of the hardware, and the same rules hold. The behavior must
still send its reference: when the controller above takes the values itself (`output` of
[horus_generator_server](../horus_generator_server/README.md)), the safety controller hears the names of the
joints without values, and so knows that the behavior lives.

- A behavior names the controllers that it needs (`controllers`), and they are active only while it runs. One that no behavior
  names must not be active: no movement starts then.
- Each controller above needs `fallback_controllers: [safety_controller]` beside its `type`. When it fails, ros2_control
  switches the whole chain off and starts what this names, so the safety controller is there again, stopped. Without the line
  nobody commands the device.

[torque_control.yaml](../horus_sim/config/torque_control.yaml) has a chain of three.

### The gravity compensation

It commands, in every cycle, the torque that holds each of its joints against gravity, and adds one that a behavior gives:

    torque = gain * weight(positions) + extra

The weight comes from the `<inertial>` of each link of the description. For a device on a person these are the masses of the
device and of the limb together. It writes into `safety_controller/<joint>/effort`, so the safety controller still limits the
torque. The extra torque arrives on `~/reference`, or in `gravity_compensation/<joint>/effort` from a controller above. A
message counts for `reference_timeout`, so who gives it sends it all the time.

The root link of the description stands still, and `gravity` is fixed in its frame. This is right for a device that hangs in a
frame, and not yet for a pelvis that tilts with the person.

### The two broadcasters

**Fault.** A driver that knows which fault its device has gives the number as a state interface, such as `device/fault`, 0 for
none. The broadcaster publishes it on `/diagnostics`, under its own name and that of the interface: `no fault`, `fault 3`, or a
warning when it is not a number. The stop itself comes from the hardware, so to the supervisor this is a warning, and it never
blocks a reset.

**Inertial sensor.** A sensor that the device straps on the person measures the person. The broadcaster publishes it as
`human_msgs/InertialSensorArray`, as the driver of a suit does, and the inertial node (`/human/imus`) lists the topic in its
`sources`. The driver gives each sensor the state interfaces of the stock IMU broadcaster. The name of the sensor is also its
frame, and its place on the body is a line of the body model
([horus_human_description](../horus_human_description/README.md)). A sensor that is fixed on the device itself
is not data of the person: use the stock `imu_sensor_broadcaster` for it.

## Interface

The safety controller:

| Topic | Type | Direction |
|---|---|---|
| `~/reference` | `control_msgs/DynamicJointState` | in: values by name and interface. Commands that are left out do their `on_idle`, also those of a name without values. Without names: the behavior ended |
| `/horus/supervisor/state` | `horus_msgs/SupervisorState` | in: the mode, and the devices that may move in it |
| `/horus/supervisor/estop` | `horus_msgs/EmergencyStop` | in: one that is pressed stops the device |
| `~/state` | `horus_msgs/SafetyState` | out, 20 Hz while the control loop runs: whether it is idle, follows the reference or stopped, and why |
| `~/commands` | `control_msgs/DynamicJointState` | out, 100 Hz while it is active: what it wrote to the device, one entry for each command |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, 20 Hz from the first control cycle on: the same as `~/state`, or an error when the control loop stopped running |

A reference with a command that the settings do not have, or with a value that is not finite, is ignored as a whole, with a
warning.

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `commands` | | what the controller commands, each as `<name>/<interface>` |
| `<command>.on_stop` | | `keep` or a number: what it does after a stop. Every command needs it |
| `<command>.on_idle` | as `on_stop` | the same, while nothing is wrong and no behavior gives the command |
| `<command>.rate` | none; a position: the velocity limit of the joint | its fastest change, in its unit per second. A position can only get slower |
| `<command>.min`, `<command>.max` | the limits of the joint | the range of the command, in its unit, written as a number with a point (`0.0`). A command that is not a joint needs both |
| `reference_timeout` | 0.1 | longest silence of a running behavior [s] |
| `supervisor_timeout` | 0.5 | longest silence of the supervisor while moving [s] |
| `position_timeout` | 0.05 | how long the position of a joint may be not a number while the device moves [s]: a driver may miss single cycles |
| `keep_tolerance` | 0.05 | when the device becomes idle, begins to move or stops, a position goes on from its last command, or from where the joint is when that is farther away than this [rad] |
| `range_tolerance` | 0.05 | how far a joint may go out of its range while the device moves [rad] |
| `return_speed` | 0.1 | how fast a joint in position that is outside its range comes back into it, as a share of its velocity limit |
| `speed_tolerance` | 0.5 | how much faster than its velocity limit a joint may move, as a share of it |
| `effort_tolerance` | 0.1 | how much the measured torque may be above the effort limit, as a share of it |
| `effort_timeout` | 0.05 | for how long it must be above that before the device stops [s] |

These are written by others while the controller runs, never by the settings:

| Parameter | Meaning |
|---|---|
| `<command>.subject_max`, `.subject_min` | the most and the least that the subject takes, written by the calibration of the device ([horus_device_calibration](../horus_device_calibration/README.md)). Not a number: none. Refused outside the range of the device, and when they exclude a number of `on_stop` or `on_idle` |
| `<joint>/position.subject_max`, `.subject_min` | the same for a joint that is commanded in velocity or torque |
| `<command>.range`, `watched` | read only, filled by the controller: the least and the most of each command, and the joints that are watched and not commanded in position |

The controller runs in every cycle of the control loop: its settings must not give it an `update_rate` or `is_async: true`, or
it does not load. The controllers above it may have a rate of their own.

The fault broadcaster publishes on `/diagnostics`, one status for each interface:

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `interfaces` | | the state interfaces with a fault number, each as `<name>/<interface>` |
| `publish_rate` | 2.0 | how often it publishes [Hz] |

The inertial sensor broadcaster publishes `~/inertial` (`human_msgs/InertialSensorArray`) in every cycle of its own
`update_rate`:

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `sensors` | | the inertial sensors, by their names in the description of the device |
| `<sensor>.segment` | | the body segment that it is strapped on, such as `right_lower_leg` |

The gravity compensation takes the extra torque on `~/reference` (`control_msgs/MultiDOFCommand`), by joint name in
`dof_names`, in `values` [Nm]:

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `joints` | | the joints whose torque it commands, by name |
| `gravity` | `[0.0, 0.0, -9.81]` | gravity in the frame of the root link of the description [m/s²] |
| `gain` | 1.0 | the share of the weight that it carries, from 0 to 1 |
| `reference_timeout` | 0.1 | an extra torque from its topic counts for this long [s] |

## Test

- **Without a robot:** `test_device_command` (ranges, rates, every setting that is refused), `test_safety_state` and
  `test_joint_monitor` (every cause of a stop), `test_loop` (the values at the start, after a stop and while a
  controller above is switched, and that the control loop takes no memory), `test_reference_interfaces`,
  `test_subject_limit`, `test_state_interfaces`, `test_rate`, `test_fault_status`, `test_broadcasters` (a value that the
  device does not give), `test_gravity_model` and `test_extra_torque`.
- **On the simulated exoskeleton:** `test_safety_controller_loopback` and `test_safety_controller_mujoco` play the
  supervisor and the behavior and cut them one by one, and make a controller above fail; in MuJoCo only the cases that
  gravity can change. `test_torque_mujoco` has the ankles in torque, `test_gravity_mujoco` a leg that carries its own weight.
  `test_channel_zero` has a stimulation channel, and `test_channel_keep` does its stops again with the other setting.
