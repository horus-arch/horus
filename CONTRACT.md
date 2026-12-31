# The HORUS contract

What a device must do to work with HORUS, and what HORUS does with it.

What is marked *(planned)* is not built yet.

## 1. How HORUS drives a device

![The nodes and interfaces of one device](doc/device_interfaces.svg)

A device is driven through ros2_control and nothing else. One controller commands it, the **safety
controller** of `horus_control`. Everything that wants to move the device sends its reference to that
controller, which is in one of three states:

| State | When | What each command does |
|---|---|---|
| **pass** | a behavior runs, and the supervisor lets this device move | follows the reference, kept inside its range |
| **idle** | nothing runs, a behavior ended, or the supervisor does not let this device move | what its `on_idle` says |
| **stop** | the emergency stop; or, while the device moves: a joint that leaves its range, goes too fast, has too much torque or whose position is unknown, or a behavior, a controller above or the supervisor that goes silent | what its `on_stop` says, until the operator resets |

The supervisor lets a device move in the modes `RUN` and `RECOVERY`, when it lists the device: those that the
steps of the tree name. So in a setup with several devices, one that a protocol does not name stays idle, and refuses
every command. Moving a device by hand is a protocol too, whose behavior takes values while it runs
(`horus_generators/Manual`).

Idle ends when the next behavior starts, a stop only when the operator resets.

The safety controller treats every command of the device in the same way, a joint or not, and a joint may have several, such as
a position and two gains. What each one does in idle and in stop are two settings, `on_idle` and `on_stop`. `on_stop` has no
default, and `on_idle` is the same when it is not given:

| Value | What the command does | For example |
|---|---|---|
| `keep` | it keeps its value. A position: the pose that the joint has | a joint in position keeps its pose |
| a number | it gets that number at once. A position goes there as fast as its joint may | a torque of 0: the joint is free, **and a raised leg falls**. A stimulation of 0: it ends |

HORUS has no spring and no brake of its own, and refuses no value because of the kind of command: who sets it knows the device. A
device that must brake or stay stiff after a stop does it with its own gains, as commands with a number here, or in its driver.

### Who decides what the joints do

| What happened | Who acts | What the joints do |
|---|---|---|
| HORUS stops: emergency stop, silence, a change of mode | the safety controller | the setting above |
| The device or its link fails | the driver and the firmware | what the device is made to do: lock, release or brake |
| The computer fails | the firmware | the same |

When the device itself fails, HORUS cannot choose between lock, release and brake: ros2_control switches the controllers of HORUS
off, so the device is alone at that moment.

## 2. The driver

The driver is a ros2_control hardware interface. It has **no topics, no services and no actions**: it
gives interfaces, and controllers turn them into topics. A vendor may add services of its own; HORUS never
calls them.

`horus_sim/src/loopback_system.cpp` is a driver that follows this contract.

### 2.1 Required

| The driver must | Why |
|---|---|
| Name the joints `<side>_<joint>_<plane>`, with flexion, abduction and internal rotation positive on both sides, and zero when standing | behaviors and the human model fit every device |
| Give the `position` state of every joint | a joint that is commanded in position needs it: the safety controller does not start without it. A position that is not a number for `position_timeout` (0.05 s) while the device moves is a stop. The behaviors and the page read where every joint is |
| Give "not a number" for a value that it could not read in a cycle, never the old one | HORUS cannot see that a value is frozen, and would go on with it |
| Take at least one of `position`, `velocity`, `effort` as the command of every joint | the safety controller passes them on |
| Choose the mode of a joint by the interfaces that are claimed, say in `prepare_command_mode_switch` which sets of them it takes together (such as `position`, `stiffness` and `damping`), and drive no joint that is not claimed, also after its controller was switched off | the ros2_control convention; nothing moves before a controller is active, and no torque stays behind when it is switched off |
| Give a joint no power while a command that was claimed for it is not a number | a command of ros2_control is `NaN` until its controller writes it for the first time |
| Never wait in `read()` and `write()`: a thread of the driver talks to the device, and these two take the last state and leave the next command | the whole control loop waits with them, also for the other joints |
| Do nothing when `prepare_command_mode_switch` and `perform_command_mode_switch` name the same interface to stop and to start | when a behavior needs other controllers than the one before, ros2_control switches the safety controller off and on in one cycle. A driver that turns an actuator off and on then drops the leg for a moment |
| Put the position, velocity and effort limits of every joint in the URDF | the safety controller applies them, and does not start without them |
| Follow the lifecycle of 2.2 | nothing moves at start-up, and a fault can be cleared; HORUS counts a device as working when all its hardware is `active` and the joint state broadcaster publishes `joint_states`, with joints or without (a stimulator alone has none: its `joint_states` are empty) |
| Report a failure as in 2.3 | HORUS stops, and can bring the device back |
| Give raw values, and apply no calibration of a subject | a calibration is found and applied outside the driver (2.6), so the raw value is always there to record |
| Become safe by itself when commands stop arriving | the computer can fail |

### 2.2 Lifecycle

| Step of ros2_control | The driver |
|---|---|
| `on_configure` | opens the link and reads the joints. The actuators stay off, and `read()` goes on giving every value: HORUS calls this state "the actuators are off", and calibrates in it |
| `on_activate` | enables the actuators and **clears the fault** of the device |
| `on_deactivate` | stops the actuators in the way of the device, and keeps the link |
| `on_error` | stops the actuators and closes the link |
| `on_cleanup` | closes the link |

HORUS starts a device with its actuators off (`on_configure` only), unless its setup says `power_at_start: true`. When
this first `on_configure` fails, for example because the cable is not in, the program of the driver ends, and the setup
has to be started again. Later ones can be tried again with a reset.

`on_error` must be written. Its default does nothing, and ros2_control configures the driver again after
it without calling `on_cleanup`.

After an `ERROR` the driver is not told that its interfaces were released: ros2_control refuses that mode
switch, because the interfaces are gone already. A driver that remembers which interface of a joint is
claimed must forget it in `on_error` and in `on_configure`, or the joint has two modes when it is
activated again.

There is no interface to clear a fault. When a device fails, the controller that could write such an
interface is switched off, so the way back is the lifecycle: the driver is activated again.

### 2.3 Failures

| The device | The driver returns | ros2_control | HORUS |
|---|---|---|---|
| reports a fault, and its link still works | `DEACTIVATE` from `write()` | calls `on_deactivate`, sets the driver inactive and switches off the controllers that command it. Broadcasters stay on, so the joint positions keep arriving | `EMERGENCY_STOP`. Reason: `the hardware '<name>' is inactive` |
| lost its link, or is in an unknown state | `ERROR` from `read()` or `write()` | calls `on_error`, sets the driver unconfigured and switches off all its controllers. The joint positions stop | `EMERGENCY_STOP`. Reason: `the hardware '<name>' is unconfigured` |

`DEACTIVATE` from `read()` counts as `ERROR`.

Hardware that is switched off by a request to the controller manager, and not by a failure, is treated in
the same way. ros2_control leaves the controllers running then, with no device behind them.

The way back is the reset of the operator. The generator server of the device activates the driver again, then the
controllers that the device needs, and the supervisor goes to `INIT`, which ends by itself when nothing is missing. A driver whose device still has its fault refuses to be activated:
`on_activate`, or `on_configure` after a lost link, returns `FAILURE`. The reset is then refused with
`the hardware '<name>' cannot be activated`, and can be tried again.

When the program of the driver itself ends, no reset can help: the reason is
`its program (ros2_control_node) ended: start the setup again`.

### 2.4 Optional

Each line adds one thing. A device without it still works.

| Interface | What it adds | Who reads or writes it |
|---|---|---|
| `velocity` state of a joint | it is recorded and shown, and a generator can use it | `joint_state_broadcaster` |
| `effort` state of a joint, the measured torque | more of it than the effort limit for 0.05 s stops the device. The value counts as the driver gives it, before any calibration: with a large offset the device stops too early or too late, so raise `effort_tolerance` of the safety controller then | the safety controller, and `joint_state_broadcaster` |
| any value of a sensor, as a `<sensor>` with a state interface: a force, a torque, tied to a joint or not | it is published by name with every other value, it is recorded, and it can be calibrated with settings only (2.6) | `joint_state_broadcaster`, on `dynamic_joint_states` |
| an inertial sensor fixed on the device, as a `<sensor>` with the state interfaces of the stock IMU broadcaster (`orientation.x` ... `linear_acceleration.z`), and a link of the URDF where it sits | `sensor_msgs/Imu` in the frame of that link, recorded | `imu_sensor_broadcaster` |
| an inertial sensor that the device straps on the person, with the same state interfaces and no link: its place is a line of the body model (section 3) | it is data of the person: calibrated with the other sensors on the body by `/human/imus`, which lists its topic in `sources` | `horus_control/InertialSensorBroadcaster`, as `human_msgs/InertialSensorArray` |
| a force and torque sensor as one wrench, a battery *(planned)* | a standard topic for each | the broadcaster of ros2_controllers for that sensor |
| any other number: temperature, current *(planned)* | it is recorded | `state_interfaces_broadcaster` |
| `device/fault` state, 0 when there is none | the operator reads which fault the device has | `horus_control/FaultBroadcaster`, on `/diagnostics` |
| any other command: a gain of a joint (`stiffness`, `damping`), or a command that is no joint, as a `<gpio>` (a stimulation channel) | it passes through the safety controller like a joint, with a range (`min`, `max`) and its `on_idle` and `on_stop` from the settings of that controller | the safety controller |
| a command with a state that says busy or done: `device/calibrate` *(planned)* | an action of the device, started from a protocol | a controller of HORUS that passes it only in a mode that allows it |

### 2.5 Settings of the controller manager

| Setting | Value | Why |
|---|---|---|
| namespace | `/devices/<device>` | several devices run side by side. `<device>` is the name by which the supervisor lists the device, and by which a step of a protocol names it |
| `enforce_command_limits` | `false` | with it, a joint 0.01 rad beyond its limit switches the controller off, and the device goes limp. The safety controller applies the limits |
| `defaults.deactivate_controllers_on_hardware_self_deactivate` | `true`, the default | without it the controllers keep running over a driver that stopped |
| `defaults.allow_controller_activation_with_inactive_hardware` | `false`, the default | no controller commands a driver that is not active |
| `fallback_controllers: [safety_controller]`, at every controller above the safety controller | needed when there is one | when that controller fails, ros2_control switches the whole chain off, and starts the safety controller again, which stops the device |

### 2.6 What the device measures

The driver gives every value as the device measures it. What is fixed for the device, such as the zero of an
encoder, a gear ratio or the sign of a joint, belongs to the driver or its description. What is found for a
subject or for a session is a **calibration**, and the driver knows nothing about it:

| Part | Where it runs | What it does |
|---|---|---|
| the calibration node of `horus_device_calibration`, one per device | outside the control loop | finds the result with a plugin, saves it for the subject, and says which one is in use, and whether the safety controller has the limits of the subject. It handles any value by its name, `<name>/<interface>`, as the settings list them: a joint and a sensor that is tied to no joint alike. The same base as for the sensors on the person |
| the stock controller `chained_filter_controller`, with a filter such as `Offset` | inside the control loop | only applies a result: it reads the raw value and gives the corrected one to the controllers that ask for it |

A result is applied in one place. Without the controller, the node corrects the value and publishes it: enough
when no controller uses the value. With the controller, the node writes the numbers of the result into the
settings of the controller, and publishes no value itself. Nothing is calibrated while a protocol runs, on any
device or sensor, except a calibration that the protocol runs itself as a step (`Calibrate` of `horus_bt`); in
standby it is allowed. A protocol can name the calibrations that it needs, and then starts only when they have a
result (`horus_supervisor`).

Not everything that is called a calibration is one of HORUS. There are four kinds, and each has its place:

| Kind | Example | Who does it, and where | A protocol |
|---|---|---|---|
| fixed for the device | the zero of an encoder, a gear ratio, the sign of a joint, the gains of an actuator | whoever builds the device, in the driver or its description, with the tool of the vendor | no: not HORUS |
| measured at rest | the zero of a torque sensor or of a load cell | the operator, with one button in standby: the node collects for a few seconds. A protocol brings the device to rest first | no |
| set by hand | the levels of a stimulation, the range of a joint of this person | the operator finds the value with a protocol that takes values by hand, stops it, and types the value, which the node saves | only to find it |
| needs the device to move by itself | friction, the weight of a limb | a protocol that moves the device and then asks the node to collect | yes. *(planned, when one is needed)* |

The driver has no service to calibrate: it gives raw values. A procedure that only the device can do is a
command of the device (2.4).
A device that gives a new value, as a `<sensor>` of its description, needs no code in HORUS: its name in the
settings of the node. For that, the setup of the device runs a `joint_state_broadcaster` without a list of
joints or interfaces: it then publishes every value by name on `dynamic_joint_states`, which the node reads.
The demo uses the first way: nothing in its control loop reads these values.

### 2.7 The settings of the driver

They are its own business, as those of a sensor (section 3): a port, gains, limits of the board. HORUS neither reads nor sets one.
ros2_control gives each hardware a ROS node with the name of its `<ros2_control>` block, so the settings are parameters of that
node, in a file of their own that the setup lists with those of the controllers.

```yaml
devices:
  my_exo:
    package: my_exo
    controllers: [config/controllers.yaml, config/safety_controller.yaml, config/driver.yaml]
```

```yaml
/**/my_exo:    # config/driver.yaml: the name of the <ros2_control> block
  ros__parameters:
    port: /dev/ttyACM0
```

## 3. A sensor

A sensor that is not part of a device is a node, not a ros2_control interface. The simulated sensors of
`horus_sim` are examples.

**Only the messages are a must.** Everything else that a driver can do is optional, and adds something:

| The driver has | What it adds |
|---|---|
| the right messages: types, units, names, place on the body, time (3.1) | **required.** The data is recorded, shown and calibrated for the person |
| a lifecycle (3.2) | recommended. HORUS starts, stops and restarts it alone, and says when it cannot connect; the reason is in the driver's own output |
| a report on `/diagnostics`, at a fixed rate while it sends, with the measured data rate | recommended. A lost sensor is seen, with the reason in its own words |
| services of the type `std_srvs/Trigger` (3.3) | buttons for the operator, such as a calibration of its own |

### 3.1 The messages

| The driver must | Why |
|---|---|
| Publish the message that the nodes of HORUS read (below), or any other of `human_msgs` or `sensor_msgs`, in SI units, raw. When the unit of a value is not known: 0 to 1 of the range of the sensor, with `signal.calibrated` false in its `*Info`. Never the numbers of the electronics | usable outside HORUS, and a sensor with more bits gives the same scale |
| Put all the sensors that are measured together in one message, each by name; a fast signal as a list of samples | the set arrives complete, and many sensors are not many topics |
| Say in the message where a sensor is on the body (segment, muscle, foot), from the settings of the driver | the recording explains itself |
| Give an orientation as a quaternion | angles have many orders, and break at some poses |
| Name the sensor's own frame in its header, give the vectors in its axes, and the orientation of that frame in a fixed frame whose z points up, as `sensor_msgs/Imu` | how the sensor is strapped is a fixed transform to that frame, written once for the setup |
| Make the publisher of the data when it connects, and drop it when it disconnects (`configure` and `cleanup`) | a new publisher is a new start of the sensors: HORUS then no longer uses a heading from before |
| Publish no transforms | where a sensor sits on the body is written in the model of the body (`sensors` of `horus_human_description`), and on a device in its URDF: one place for each |
| Stamp the message, and each sensor in it, with the time of the measurement on the clock of ROS, or state that it is the time of reception | data of several sensors can be compared: a joint angle needs two segments that were measured at most 0.1 s apart. A stamp that stays the same means that the sensor did not measure again |
| Publish its `*Info` once when it starts to send, when the message has one. Empty fields are allowed | the recording says which sensor it was, and where the cells of an insole are |
| Give the finished result when the sensor can: an insole gives `FootContact` (force, center of pressure, heel, midfoot and forefoot). A value that it does not give is `NaN` | HORUS uses it as it is, with no node and no calibration in between. A field that was forgotten is 0, and a foot of 0 N never touches the ground |
| Give joint angles, when it measures them, as `sensor_msgs/JointState` on `~/joint_states`: only the joints that are measured, named `<side>_<joint>_<plane>` as in 2.1, in rad, zero when the person stands, with flexion, abduction and internal rotation positive on both sides, and toes up positive at the ankle and at the toes. Names and signs of the trunk: `horus_human_description` | the setup maps the topic to `/human/joint_states` in place of the estimator (`remap`, see `horus_bringup`) |

What HORUS does with a message of a sensor, besides recording it:

| Message | Read by |
|---|---|
| `human_msgs/EmgArray` | `/human/emg`: calibrated, then the activation of each muscle |
| `human_msgs/InertialSensorArray` | `/human/imus`: calibrated, then the segments and the joint angles |
| `sensor_msgs/JointState` with the angles of the person | everybody who reads `/human/joint_states` |
| `human_msgs/FootContact` | no node: it is finished. The page shows it, and a node of your own can read it |
| any other | no node: a node of your own about the person can read it (`human`, see `horus_bringup`) |

A driver that sends another message, such as `sensor_msgs/Imu`, needs a small node that converts it.

### 3.2 The lifecycle

| Step of the lifecycle | The driver |
|---|---|
| configure | connects to the sensor, in less than `transition_timeout` of the lifecycle manager (60 s). It fails when the sensor is not there, stays unconfigured, and can be tried again |
| activate | starts to send data |
| deactivate | stops sending, and stays connected |
| cleanup | disconnects |
| an error, such as a pulled cable while it sends | says it on `/diagnostics`, and calls its own `deactivate()`, which returns `ERROR`. Then `on_error` disconnects and returns `SUCCESS`: the driver is `unconfigured`, and can be configured again |

A driver with a lifecycle needs an `on_error` of its own: the default of ROS 2 also says `unconfigured`, but closes nothing, so the
driver could go on sending. When the disconnecting itself fails, it returns `FAILURE`, and the driver is `finalized`.

The first four steps are all that HORUS asks for. The lifecycle manager brings the drivers of a setup up in the order of a
list. A driver that fails does not stop the others, and it can be started again alone (see
`horus_lifecycle_manager`).

**A driver without a lifecycle** has `lifecycle: false` in the setup. HORUS starts its program with the setup, starts it
again when it dies, and does nothing else with it: nobody can stop or restart it alone, and when it cannot connect only
its own output says why.

### 3.3 Its own services

A driver may have services, such as `~/calibrate` for the offset of its gyroscopes. The setup makes a button of one
(`buttons`, see `horus_bringup`), for the page, for Python and for the console. The driver knows nothing of it.

| A service for a button | Why |
|---|---|
| is a `std_srvs/Trigger`. A value that it needs, such as how long it measures, is a setting of the driver | the operator only says "now" |
| answers when it is done, and the driver goes on sending meanwhile | HORUS waits for the answer as long as the driver lives, the page at most 10 minutes |
| says in `message` what it measured, or what went wrong and what to do | the operator reads it as it is |
| refuses by itself what is not possible now, such as pairing while it is connected | HORUS knows only that a protocol runs, and then calls none |

A driver whose device has a sync output can give the trigger of a protocol (`triggers`, see `horus_bringup`):

| A driver with a sync output | Why |
|---|---|
| has a service that gives one pulse, a `std_srvs/Trigger`, by habit `~/send_trigger` | the driver makes the pulse, because only its device has the connector: HORUS says "now" |
| answers when the pulse is out, or says in `message` why it is not, within 3 s | the protocol waits for it. HORUS waits 4 s, and then goes on with a warning |
| publishes when the pulse was on `~/trigger`, as `sensor_msgs/TimeReference`: `header.stamp` on the clock of ROS, `source` for what it was | this time is in the recording, and is the one to line up with. A topic with this name is not expected to come all the time |

**The settings of a driver are its own business:** their names, how many there are, its own calibration, its keys. HORUS starts
the program with the settings file that the setup names (`config`), reads its messages, and neither reads nor sets a
parameter of it. The file has the settings under `/**`, so that they fit the name that the node gets in a setup.

What HORUS does when a sensor is lost:

| What happens | What HORUS does |
|---|---|
| the data stops | the node that reads the sensor reports the error "no data" after 1 s, also for one sensor of several, and sends nothing old on |
| the data of a sensor stops that no node of HORUS reads, such as an insole | only its driver can say so, on `/diagnostics`. When it does not, nobody sees it |
| the data comes back | that node goes on, with the calibration from before |
| the driver of inertial sensors starts again | their pose no longer counts and is taken again, unless the setup says that they keep one heading (`common_heading`, see `horus_human`) |
| the driver has an error and goes to `unconfigured` by itself | the lifecycle manager says so, brings it up once, and when that fails waits for the operator to start it |
| the operator stops the driver | nothing starts while it is `critical`, and nothing stops; while a device moves it is an emergency stop |
| the program of a driver or of a node dies | its launch file starts it again, and the lifecycle manager brings it up. A driver without a lifecycle starts to send by itself |
| the program of a node with calibrations dies | when it is back it loads the calibrations of the selected subject from their files. A calibration that was made without a subject has no file, and is lost |

Whether the loss of a sensor stops the device is decided in the setup, not in the driver: the name of the driver
is in `critical` of the supervisor, or it is not. A driver that does not report on `/diagnostics` cannot be there: the
supervisor would wait for it for ever. Name the node that reads it, such as `/human/emg`.

## 4. What a new device needs

`horus new my_exo.urdf` asks for all of this but the driver, and writes the files (see `horus_setup_assistant`).

1. A URDF with the joints, their limits and the `<ros2_control>` block.
2. A driver that follows section 2, or the mock of ros2_control while there is none.
3. A settings file that lists the commands, and what each does in idle and in stop, as
   `horus_sim/config/safety_controller.yaml`.
4. A settings file with its behaviors, as `horus_sim/config/behaviors.yaml`.
5. A setup: one file that names the device, the sensors and the protocols (see `horus_bringup`). With the usual file
   names the part of the device is one line, `my_exo: {package: my_exo}`.

It is not a certified safety function. A device still needs a firmware that makes it safe, and a physical
emergency stop.
