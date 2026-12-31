# horus_bringup

Starts HORUS. A setup is one file: which devices, which sensors, which protocols, and with which settings.
`setup.launch.py` starts everything that the file says; `horus.launch.py` starts only the page of the operator and the
launcher, with which a setup is chosen later. The package has the demos, which need no hardware; the setups of a real device
are in a package of its own.

## Use

Start the demo, a simulated exoskeleton with sensors on the person who wears it:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

Run a protocol from another terminal: home, walk for 10 s, home. Ctrl+C stops it. It is recorded as a trial in
`~/horus_data`:

```bash
horus run Walk
```

The same can be done from Python (see [horus_commander](../horus_commander/README.md)), or on the page,
`http://localhost:8080`, which the setup starts too.

The device on a simulated person, whom it moves through its straps. The inertial sensors need the pose first:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo_sim
```

```bash
horus calibrate /human/imus pose
```

Only the sensors, to record a person without a device. `Record` goes on until Ctrl+C:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo_sensors
```

```bash
horus run Record
```

A setup of another package is started by its name too, and any file by its path.

For a subject, whose insoles or lengths the drivers then start with (see `horus_launcher`):

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo subject:=S01
```

Or start HORUS without a setup, and choose one on the page (`http://localhost:8080`, screen `Setup`) or from the console
(see `horus_commander`). With `web:=false` no page is started:

```bash
ros2 launch horus_bringup horus.launch.py
```

```bash
horus setup demo --subject S01 --create
```

```bash
horus setup stop
```

## How it works

### The demos

They need no hardware (see [horus_sim](../horus_sim/README.md)):

| Setup | What it is |
|---|---|
| [demo](setups/demo.yaml) | the simulated exoskeleton without physics, with everything that HORUS has. The complete one, with a comment at every part |
| [demo_sim](setups/demo_sim.yaml) | the same with physics (MuJoCo), on a simulated person whose legs are bodies of their own |
| [demo_sensors](setups/demo_sensors.yaml) | the sensors of the demo on a person who stands still, and no device |

Their protocols are in [trees/demo.xml](trees/demo.xml), with comments:

| Protocol | What it does |
|---|---|
| `Home` | goes to the pose `home` |
| `Walk` | home, a check that it is there, a walk of 10 s, home. When it fails, `Recovery` runs by itself |
| `ZeroAndWalk` | zeroes the load cell at the cuff of the right shank as a step, and then walks |
| `KneeRange` | collects how far the knees of the subject go, while the operator moves them by hand, until `Done` |
| `Manual` | moves every joint by hand, on the screen `Run` or with `set_inputs`, until it is stopped |

#### The simulated person

In `demo` the person wears simulated sensors: EMG, inertial sensors and insoles (see
[horus_sim](../horus_sim/README.md)). The device also has an inertial sensor on the chest of the person, and
HORUS uses it with the others.

In `demo_sim` the inertial sensors and a load cell in a strap are part of the simulation, so the data of the person come
from what the device does to the legs. `/human/joint_states` are the angles of the person and
`/devices/exo/joint_states` those of the device: in `Walk` the knees differ by up to about 0.04 rad, and the strap of
the shank pulls and pushes with up to about 40 N. The load cell also shows a fast ripple, with peaks of 100 N, that no
person makes: filter the force before you use it. See [horus_sim](../horus_sim/README.md) for what this person is not.

### The file of a setup

A device whose files have the usual names needs little:

```yaml
title: My exoskeleton
description: The exoskeleton of our lab, with EMG.

devices:
  my_exo: {package: my_exo}

sensors:
  emg: {package: my_emg_driver, executable: driver, config: config/emg.yaml}

human: [model, emg]

protocols:
  files: [trees/study.xml]
  start:
    - Home
    - Walk: {recovery: Home}    # the tree that runs by itself when this one fails

settings:
  /human/emg:
    source: /sensors/emg/emg
    calibrations: [mvc]
    mvc: {type: horus_human/EmgMvc, duration: 3.0}
```

[demo.yaml](setups/demo.yaml) is a complete one, with a comment at every part.

The file is read and checked before anything starts. A wrong name is refused with the reason, such as
`devices.exo: unknown 'behaviours', did you mean 'behaviors'?`, and so is a file or a package that is not there.

### Only sensors, without a device

A setup without `devices` records a person with the sensors that they wear. Nothing can move, and everything else is as with a
device: the subject, the calibrations, one folder for each trial, and the emergency stop. The protocol `Record` of
`horus_bt` records until the operator stops it:

```yaml
title: Sensors only

sensors:
  emg: {package: my_emg_driver, executable: driver, config: config/emg.yaml}

human: [model, emg]

protocols:
  files: [$(find-pkg-share horus_bt)/trees/record.xml]
  start: [Record]

settings:
  /human/emg: {source: /sensors/emg/emg}
  /horus/supervisor: {critical: [/sensors/emg]}    # no recording without it
```

[demo_sensors.yaml](setups/demo_sensors.yaml) is one that runs on any computer. A protocol with a
step that needs a device cannot start, and says so.

### Which settings are where

| Settings of | Are in | Why |
|---|---|---|
| a sensor: its address, size, rate, own calibration, key | the settings file of its driver, which `config` names | the driver works without HORUS too, and has the names that it likes |
| a controller or a behavior of a device | the settings files of the device (`controllers`, `behaviors`) | they belong to the device |
| a node of HORUS: which topic it reads, which calibrations it has | `settings` of the setup | they say how the parts are put together |

**HORUS reads only the messages of a driver.** It gives it a name, `/sensors/<name>`, and its file, and nothing else. So the
settings of a driver need no names that HORUS knows, and `settings` refuses a driver. Another size or another address in
another setup is another file:

```yaml
sensors:
  insoles:
    package: my_insole_driver
    executable: insoles
    config: ~/insoles_large.yaml    # or a path in the package of the driver, such as config/insoles.yaml
```

The settings in such a file stand under `/**`, which fits any node, or under the full name of the node, such as
`/sensors/insoles`. ROS passes over any other name and says nothing, so a file in which nothing is for the driver is
refused.

### A driver that is no lifecycle node

A driver of somebody else may start to send by itself. It needs the right messages, and nothing else (see section 3 of
`CONTRACT.md`):

```yaml
sensors:
  emg:
    package: some_emg_driver
    executable: emg_node
    lifecycle: false
    remap: {emg_data: /sensors/emg/emg}    # only when its topic is not under its own name, ~/<topic>
```

HORUS starts its program with the setup, and again when it dies. It cannot stop or restart it alone, and does not know
whether it works, unless the driver reports on `/diagnostics`.

### Buttons for the services of a driver

A driver may have services of its own, such as one that measures the offset of its gyroscopes. `buttons` puts them on the
page, in the console (`horus sensor`) and in Python (`Horus.press`):

```yaml
sensors:
  imus:
    package: my_imu_driver
    executable: imus
    buttons:
      Calibrate gyroscopes:
        service: ~/calibrate
        hint: Every sensor still for 3 s.
      Reset heading: {service: ~/reset_heading, hint: The pose has to be taken again., confirm: true}
      Pair: ~/pair    # the short form: only the service
```

| Key | Meaning |
|---|---|
| the name | what the operator reads: any text, it means nothing to HORUS |
| `service` | a `std_srvs/Trigger` of the driver: `~/<name>`, or its full name. In a program with several `nodes` it is the full name |
| `hint` | what to do for it, shown next to the button. Empty when it is not given |
| `confirm` | `true`: the operator is asked first. `false` when it is not given |

They are in the order of the file. The page reads them from HORUS while it runs, so another button needs a new start of the
setup and nothing else. While a protocol runs none can be pressed.

### A trigger for systems that record by themselves

What HORUS records has one clock, and needs no trigger. A camera or a force plate with a recording of its own does: a
pulse that is in both recordings lines them up. **When** it is sent is a step of the protocol, `<SendTrigger/>` (see
`horus_bt`), so a protocol without that step sends none. **Who** gets it is in the setup: the services of the drivers
whose device has a sync output.

```yaml
settings:
  /horus/supervisor:
    triggers: [/sensors/imus/send_trigger, /sensors/sync_pin/send_trigger]
```

What such a driver needs is in section 3.3 of `CONTRACT.md`.

### A sensor with a finished result

A sensor may measure what a node of HORUS would calculate, such as a suit that gives the joint angles. Then `remap` puts its
topic where everybody looks for it, and the nodes that are not needed are left out:

```yaml
sensors:
  suit:
    package: my_suit_driver
    executable: suit
    config: config/suit.yaml
    remap: {~/joint_states: /human/joint_states}

human: [model, body_pose]    # no imus, no joint_angles: nothing to calibrate and nothing to calculate
```

`~/joint_states` is the topic in the driver, `/sensors/suit/joint_states` without the `remap`. Both a sensor and
`joint_angles` on `/human/joint_states` is refused. When such a sensor sends nothing any more, only its driver says so, on
`/diagnostics`; name it in `critical` of the supervisor when that must stop the devices. The test setup
[suit.yaml](../horus_system_tests/setups/suit.yaml) works like this.

### A node of your own about the person

A node that makes something new of the data, such as the phase of the gait, goes into the list `human` with its package
and its executable. It is `/human/gait`, comes up in its place of the list, and gets its parameters from `settings`, as the
nodes of HORUS do:

```yaml
human:
  - model
  - imus
  - joint_angles
  - gait: {package: my_gait, executable: gait_node, remap: {angles: /human/joint_states}}    # `remap` only when needed

settings:
  /human/gait: {window: 0.5}
```

With the name of a node of HORUS, such as `emg`, it takes the place of that one; only `model` cannot be replaced. It must
be a lifecycle node, as the drivers are: the lifecycle manager brings it up. What it publishes is recorded, and a tree or a
behavior can read it.

### A setup that differs a little

`base` names another setup. The new file then has only what differs: names are merged, a list and a value replace the
ones of the base, and `null` takes a name of the base away, such as `sensors: {emg: null}`. This is a whole setup, the demo with gravity in MuJoCo:

```yaml
base: demo
devices:
  exo:
    arguments: {hw: mujoco}
    simulation: mujoco_ros2_control
    start: [joint_state_broadcaster, safety_controller]
```

### What is started

| Node | For |
|---|---|
| the driver and its controllers, `robot_state_publisher`, the generator server and the calibration node | each device, under `/devices/<name>` |
| the driver | each sensor, under `/sensors` |
| the nodes that `human` names | the person, under `/human` |
| supervisor, session, lifecycle manager | the setup, under `/horus` |
| the bridge and the server of the page | the operator, unless `web:=false` |

The lifecycle manager brings the nodes up in this order: the sensors, the nodes about the person, the calibration of each
device, and last the generator servers. A node that fails does not stop the others. When the program of a node of HORUS or of a
sensor ends, it is started again. The driver of a device is not: the supervisor stops every device and says why, the rest goes
on so that the trial is closed, and the setup has to be started again to use the device.

Only one HORUS runs on a computer: a second one is refused, with `a HORUS runs already: stop it first`.

## Interface

| Part of the file | Meaning |
|---|---|
| `title`, `description` | what the operator reads |
| `base` | another setup that this one changes: its name, when it is next to this file or in an installed package, or the path of its file |
| `devices` | by name: `my_exo` is `/devices/my_exo`. A setup needs a device or a sensor |
| `sensors` | the drivers of what the person wears, by name: `emg` is `/sensors/emg`. Without `devices` they are only recorded |
| `human` | the nodes about the person, in the order in which they are brought up: `model` (the body, scaled to the subject), `emg`, `imus`, `joint_angles`, `body_pose`, or a node of your own with its `package`, its `executable` and, when needed, `remap` |
| `protocols` | needed. `files`: the trees, relative to the package of the setup. `start`: the protocols that the operator can start, each with `recovery`, `needs` and `record` if it has them (see `horus_supervisor`) |
| `settings` | parameters of the nodes of HORUS, by their full name; `/**` is for all of them. Only what differs from the default. A driver has its own file (`config`) |
| `launch`, `arguments` | instead of all of this: a launch file of your own (see `horus_launcher`) |

| Part of a device | Default | Meaning |
|---|---|---|
| `package` | needed | the paths below are relative to its share folder |
| `description` | `urdf/<name>.urdf.xacro` | the URDF, with its `ros2_control` part |
| `arguments` | none | of the description |
| `controllers` | `[config/controllers.yaml]` | settings of the controller manager and of the controllers |
| `start` | `[joint_state_broadcaster, safety_controller]` | the controllers that are started, in this order. The safety controller must be one |
| `load` | none | controllers that are only loaded: a behavior switches them on |
| `behaviors` | `[config/behaviors.yaml]` | settings of the generator server |
| `power_at_start` | `false` | the actuators are on when the setup has started. Else the operator switches them on |
| `off_after_stop` | `never` | the actuators go off this long after a stop [s] |
| `calibration` | none | the calibrations of what the device measures, by name (see `horus_device_calibration`) |
| `simulation` | none | a package with its own `ros2_control_node`, which also gives the time |

| Part of a sensor | Default | Meaning |
|---|---|---|
| `package`, `executable` | needed | its driver |
| `nodes` | the name of the sensor | the names of the nodes, for a program that has several |
| `config` | none: the defaults of the program | the settings file of the driver, relative to the share folder of its package |
| `remap` | none | topics that get another name: the one in the driver, such as `~/joint_states`, and the full new one |
| `lifecycle` | `true` | `false`: the driver is no lifecycle node, and HORUS only starts its program |
| `buttons` | none | the services of the driver that the operator can call (above) |

An absolute path works everywhere, and so does `$(find-pkg-share <package>)/...`.

| Argument | Default | Meaning |
|---|---|---|
| `setup`, of `setup.launch.py` | needed | the name of a setup of an installed package, or the path of a file |
| `subject`, of `setup.launch.py` | the one selected last | for whom it is started: a name, or `none` |
| `setups`, of `horus.launch.py` | `['']` | more folders with setup files, next to those of the packages |
| `discovery_range` | `LOCALHOST` | `LOCALHOST`: the messages stay inside this computer; `SUBNET`: other computers of the network see them too |
| `web` | `true` | start the page of the operator |

The arguments `web_address`, `web_port` and `bridge_port` of `horus_web` also work with both.

## Extend

To try a protocol, a sensor or a setting, write a setup of your own, with only what differs. A file is started by its
path, and needs no package:

```yaml
# /home/me/study.yaml
base: demo
protocols:
  files:
    - $(find-pkg-share horus_bringup)/trees/demo.xml    # for Home
    - study.xml                                         # next to this file
  start:
    - Home: {record: false}    # it leaves no trial
    - Study: {recovery: Home}
```

```bash
ros2 launch horus_bringup setup.launch.py setup:=/home/me/study.yaml
```

MuJoCo without its window, and the person drawn inside the exoskeleton, are arguments of the description:
`devices: {exo: {arguments: {headless: true, person: true}}}`.

The package of a new device, with its setup, is made from its URDF by `horus new` (see `horus_setup_assistant`).

The setups of a device are a package of their own, shaped as this one: a folder `setups` with a file for each
one, a folder `trees` with the protocols, and one line in `CMakeLists.txt` that tells the launcher about them (see
`horus_launcher`).

## Test

The tests of [horus_system_tests](../horus_system_tests/README.md) start every demo with `setup.launch.py`. What a file
can say is tested in `horus_launcher`, which reads it.
