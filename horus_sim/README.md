# horus_sim

A lower-limb exoskeleton, an arm, and the sensors on the person who wears them, all without hardware. With them HORUS runs on
any computer: for development, for tests, and to try a protocol before it goes to a real device.

| What | Is |
|---|---|
| `exo` | the exoskeleton: hip, knee and ankle of both legs |
| `arm` | an elbow orthosis with one joint and a stimulation channel, to run a setup with two devices |
| `emg`, `imus`, `insoles`, `suit` | the sensors on the person. Each signal is exactly known, so that what HORUS makes of it can be checked with a number |

The exoskeleton runs in two ways:

| `hw` | What it does | Use it for |
|---|---|---|
| `loopback` (default) | each joint goes exactly where it is told; no gravity, a torque moves nothing. It can fail on command | logic, fast tests, and what happens when a device fails |
| `mujoco` | physics: gravity, masses and actuators with limited torque | to see what a command or a stop really does |

## Use

### The devices

```bash
ros2 launch horus_sim exo.launch.py rviz:=true
ros2 launch horus_sim exo.launch.py hw:=mujoco
```

Lift the right leg, from another terminal:

```bash
ros2 topic pub --times 3 /devices/exo/position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.8, 1.0, 0.1, 0.0, 0.2, 0.0]}"
```

In MuJoCo, change from position to torque. Nothing holds the leg any more and it falls:

```bash
ros2 control switch_controllers -c /devices/exo/controller_manager --deactivate position_controller --activate effort_controller
```

The arm, under `/devices/arm`. Bend its elbow, from another terminal:

```bash
ros2 launch horus_sim arm.launch.py
```

```bash
ros2 topic pub --times 3 /devices/arm/position_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}"
```

Arguments of `exo.launch.py`. Of these, `arm.launch.py` has `controller` and `controller_config`, the second
with the default `config/arm_controllers.yaml`, and one more: `elbow` (default `true`); with `elbow:=false` the
arm has no joint, only its stimulation channel, as a device such as a stimulator alone:

| Argument | Default | |
|---|---|---|
| `hw` | `loopback` | `loopback` or `mujoco` |
| `rviz` | `false` | open RViz |
| `headless` | `false` | MuJoCo without its window |
| `person` | `false` | draw the person inside the exoskeleton, in RViz. In the demos of `horus_bringup`, the body of the subject stands next to it, drawn with the same meshes by `config/person_look.yaml` |
| `controller` | `position_controller` | the controller that moves the robot |
| `controller_config` | `config/controllers.yaml` | the file with its parameters |
| `faults` | `false` | with `hw:=loopback`: start the controller that makes the exoskeleton fail |

### The sensors

EMG, inertial sensors and insoles in one program:

```bash
ros2 run horus_sim person --ros-args -r __ns:=/sensors
```

They are lifecycle nodes, so they send nothing yet. From another terminal, connect one and let it send:

```bash
ros2 lifecycle set /sensors/emg configure
```

```bash
ros2 lifecycle set /sensors/emg activate
```

In a setup the lifecycle manager does this for every node (see `horus_lifecycle_manager`).

Look at the data, let the simulated person contract fully, and lift the left foot:

```bash
ros2 topic echo --once /sensors/emg/emg
```

```bash
ros2 param set /sensors/emg contraction 1.0
```

```bash
ros2 param set /sensors/insoles left_load 0.0
```

Measure the offset of the gyroscopes, as the driver of real ones does. Start the inertial sensors first. The service answers
after 3 s, and they send on meanwhile:

```bash
ros2 lifecycle set /sensors/imus configure && ros2 lifecycle set /sensors/imus activate
```

```bash
ros2 service call /sensors/imus/calibrate std_srvs/srv/Trigger
```

Each sensor is also a program of its own: `emg`, `imus`, `insoles` and `suit`.

## How it works

### The exoskeleton

Each leg has three joints. The names are the same on both sides, with `right_` or `left_` first.

| Joint | Range [rad] | Velocity [rad/s] | Torque [Nm] | Positive |
|---|---|---|---|---|
| `<side>_hip_sagittal` | -0.35 to 1.75 | 3 | 100 | thigh forward |
| `<side>_knee_sagittal` | 0 to 1.75 | 4 | 100 | knee bent |
| `<side>_ankle_sagittal` | -0.5 to 0.35 | 3 | 60 | toes up |

- Every joint takes `position` or `effort`, and reports `position`, `velocity` and `effort`. The controller
  that is active decides which of the two is used.
- These limits are only applied by the safety controller (`horus_control`). The two controllers of this package
  send every command as it is, so a target can go beyond the range.
- With `loopback`, the reported `velocity` is always 0, and the reported `effort` is the commanded torque plus a
  fixed offset of each joint (`torque_bias` in the description, -1.1 to 1.5 Nm): the raw value of a torque sensor
  that was not zeroed, so that there is something to calibrate.
- With `loopback`, the device also has sensors that are tied to no joint. Each reads always the same, as if
  nothing moved and nothing pushed:
  - `right_thigh_interaction`, `torque` [Nm]: the torque between the thigh of the person and the device. It reads
    its offset, 0.7 Nm.
  - `right_shank_load_cell`, `force.z` [N]: a load cell between the cuff of the shank and the person, along its
    axis. It reads its offset, -4.2 N.
  - `pelvis_imu`: an inertial sensor fixed in the pelvis of the device, at its link `exo_pelvis_imu`. The stock
    `imu_broadcaster` publishes it as `sensor_msgs/Imu`.
  - `chest_imu`: an inertial sensor on a strap on the chest of the person, flat on the sternum. Its data is the
    person's: the inertial sensor broadcaster of `horus_control` publishes it as `human_msgs`, started by the
    demos of `horus_bringup`, and its place is a line of the body model there (`/human/model` in `setups/demo.yaml`).

  An inertial sensor gives the state interfaces of the stock IMU broadcaster: a fixed orientation, the `rpy` of its
  `<sensor>` turned about the vertical by its `heading`, as a sensor without magnetometer does; no turn; and
  gravity, 9.81 m/s² upwards, in its own axes.
- With `mujoco`, the pelvis hangs in the air and the bodies do not touch each other. The masses are an
  estimate for the leg of a person of about 70 kg with the exoskeleton. The description has the same ones, for a
  controller that carries the weight (`horus_control/GravityCompensation`): a change goes in every file. A position is
  followed by a simple control loop (`mujoco/gains.yaml`), so a raised leg stays up to 0.03 rad below its target.

The 3D models of the person were made from a free download of Xsens, and belong to Xsens: see
[meshes/README.md](meshes/README.md).

### A person in the simulation

With `hw:=mujoco` the person is a part of the device by default: device and leg are one body. With the argument
`scene:=person` of the description, which the setup `demo_sim` of `horus_bringup` gives, the legs of the person are
bodies of their own (`mujoco/person.xml`). The device moves them only through its straps, at the thigh, the shank and the
foot, which give way: about 3 mm at the shank for 25 N.

- The device then has a load cell at the cuff of the right shank, `right_shank_load_cell`, `force.z` [N], positive when
  the device pushes the shank forward, and seven inertial sensors on the pelvis and the legs of the person. The inertial
  sensor broadcaster publishes them as `human_msgs`, with `config/person_broadcaster.yaml`.
- The weights and inertias of both scenes are the same on every joint, so the description fits both.
- The person is relaxed: no muscles and no reflexes, only a little damping in the joints. The pelvis is held as in a
  harness, and nothing touches the floor, so there is no EMG and no foot contact. It shows what the device does to a
  leg, not how a person walks.
- All sensors have the same heading, that of the simulated world, and no noise. Real sensors differ in
  both.

### The arm

One joint, with the same driver as the exoskeleton with `hw:=loopback`: it goes exactly where it is told, and its
torque sensor reads 0.9 Nm too much. It has no physics and cannot be told to fail.

It also has commands that are not a joint: a stimulation channel on the muscle that bends the elbow, with the
width of its pulses, `right_biceps_brachii/pulse_width` [s], and their current, `right_biceps_brachii/current` [A].
The driver does nothing with them, and reports the values that it was given on `dynamic_joint_states`.

| Joint | Range [rad] | Velocity [rad/s] | Torque [Nm] | Positive |
|---|---|---|---|---|
| `right_elbow_sagittal` | 0 to 2.3 | 3 | 40 | elbow bent |

### Failures

With `hw:=loopback` the driver is `horus_sim/LoopbackSystem`: the mock of ros2_control, with the two failures of a real
device. It is also an example of a driver that follows [CONTRACT.md](../CONTRACT.md).

| Value written to `device/inject_fault` | The driver | ros2_control |
|---|---|---|
| 1: the device reports a fault | returns `DEACTIVATE` from `write()` | stops the driver and the controllers that command it. The joint positions keep arriving |
| 2: the link is lost | returns `ERROR` from `read()` | stops the driver and all its controllers. The joint positions stop |
| 11, 12: the same, and the fault stays | as above | the first try to activate the driver again fails |

Activating the driver again clears the fault. The joints stay where they were. The state `device/fault` says
which fault the device has: the value that made it fail, 0 after it was activated again. After a lost link nobody reads
it, as with a real device. The fault broadcaster of `horus_control` publishes it on `/diagnostics`, with
`config/horus_broadcasters.yaml`; the demos of `horus_bringup` start it.

### The sensors on the person

Each one behaves as the driver of a sensor must (see [CONTRACT.md](../CONTRACT.md)), so it is also an example of one.

| Sensor | What it gives | What can be set while it runs |
|---|---|---|
| `emg` | every muscle gives a sine, with the amplitude `amplitude` times `contraction`. It is not a real EMG | `contraction` |
| `imus` | one sensor on the pelvis and on each part of the legs. Each segment moves as the exoskeleton does, from its joint angles; without a robot the person stands still. Every sensor sits at the usual place of its segment, as the lines `imus_...` of [demo.yaml](../horus_bringup/setups/demo.yaml) say, with its strap slipped a little, and gives its orientation with a heading of its own | nothing: it follows the robot |
| `insoles` | two insoles with four cells: heel, midfoot, forefoot and big toe. The load of a foot is on the heel and the forefoot. Each insole says itself which part of the foot touches the ground, the force and the center of pressure | `left_load`, `right_load`, `forward` |
| `suit` | the joint angles of the person, for the joints that the robot has: the person moves as the robot. It is an example of a sensor with a finished result, which HORUS does not calibrate | nothing: it follows the robot |

| Step of the lifecycle | What a sensor does |
|---|---|
| configure | it connects. With `present` false the sensor is not there: the step fails, and can be tried again |
| activate | it says once what it is (`*_info`), and starts to send |
| deactivate | it stops sending, and stays connected |
| cleanup | it disconnects |
| error | when `present` becomes false while it sends, it says so on `/diagnostics` and disconnects, and is `unconfigured` |

**A service of a driver.** `imus` measures the offset that its gyroscopes have, and takes it off from then on. It refuses
while it sends nothing, and when a sensor moved, and then says which one and how fast. It is an example of a button of a
sensor (see `horus_bringup`). It also has a trigger, as a driver whose device has a sync output: there is no real pulse,
only its time on `~/trigger`.

While it sends, a sensor reports once per second on `/diagnostics`, with the number of messages per second that it
sent.

The data is sent as a driver sends it: the EMG as a few samples in each message, the inertial sensors as all
sensors of one moment in one message, and the cells of each insole on their own topic with their description next to
them. The time in a message is the time of this computer, also when the robot runs in a simulation.

The person is not simulated: the segments move exactly as the robot, in the sagittal plane only.

### Settings for HORUS

What HORUS needs to know about the devices and the sensors is kept here too, as a real device keeps it in its own
repository. The demos of `horus_bringup` and the tests use these files.

| File | For |
|---|---|
| `config/safety_controller.yaml` | the safety controller of the exoskeleton: what it commands, and what each command does at a stop (see `horus_control`) |
| `config/behaviors.yaml` | the behaviors of the exoskeleton: `home`, `sit`, `walk` and `manual` (every joint by hand; see `horus_generator_server`) |
| `config/torque_control.yaml` | the same device with every joint in torque: its safety controller, the gravity compensation and a stock PID above it. For `hw:=mujoco`: without physics a torque moves nothing |
| `config/torque_behaviors.yaml` | what that adds to the behaviors: the controllers that they go through, and `assist`, which only helps to walk |
| `config/horus_broadcasters.yaml` | the fault broadcaster and the inertial sensor broadcaster of the exoskeleton (see `horus_control`) |
| `config/person_broadcaster.yaml` | the inertial sensor broadcaster for the sensors on the simulated person |
| `config/arm_safety_controller.yaml`, `config/arm_behaviors.yaml` | the same for the arm, whose behaviors are `home`, `flex`, `curl` and `manual` (the elbow and the stimulation by hand) |
| `config/sensors.yaml`, `config/suit.yaml` | the settings of the sensors, which a setup names (`config` of a sensor) |
| `config/person_look.yaml` | the meshes with which `horus_human_description` draws the subject |

## Interface

### The devices

| Topic | Type | Direction |
|---|---|---|
| `/devices/exo/position_controller/commands` | `std_msgs/Float64MultiArray` | in: one angle per joint [rad] |
| `/devices/exo/effort_controller/commands` | `std_msgs/Float64MultiArray` | in: one torque per joint [Nm], when active |
| `/devices/exo/fault_injector/commands` | `std_msgs/Float64MultiArray` | in, with `faults:=true`: one value, the failure to simulate |
| `/devices/exo/joint_states` | `sensor_msgs/JointState` | out |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, in the demos of `horus_bringup` with `hw:=loopback`: `/devices/exo/fault_broadcaster/device/fault`, which fault the device has |
| `/devices/exo/imu_broadcaster/imu` | `sensor_msgs/Imu` | out, with `hw:=loopback`: the inertial sensor of the pelvis |
| `/devices/exo/inertial_sensor_broadcaster/inertial` | `human_msgs/InertialSensorArray` | out, in the demos of `horus_bringup` with `hw:=loopback`: the inertial sensor on the chest of the person; with `scene:=person`: those on the pelvis and the legs |
| `/devices/exo/robot_description` | `std_msgs/String` | out |

The order of the values is the one of `config/controllers.yaml`: hip, knee and ankle of the right leg, then of
the left one.

The arm has the same topics under `/devices/arm`, without the effort controller, the fault injector and
the three broadcasters of sensors.

### The sensors

The names are given for the namespace `/sensors`.

| Topic | Type | Meaning |
|---|---|---|
| `/sensors/emg/emg` | `human_msgs/EmgArray` | out: the samples of every muscle [V] |
| `/sensors/emg/emg_info` | `human_msgs/EmgInfo` | out, once and kept: what the sensor is |
| `/sensors/imus/inertial` | `human_msgs/InertialSensorArray` | out: all the sensors at one moment, each with its segment and its own frame, `imus_<segment>` |
| `/sensors/imus/trigger` | `sensor_msgs/TimeReference` | out, for each trigger: when it was |
| `/sensors/insoles/foot_contact` | `human_msgs/FootContact` | out, one message per foot: the contact of its parts, the force and the center of pressure |
| `/sensors/insoles/left`, `right` | `human_msgs/TactileMap` | out: the force on each cell [N] |
| `/sensors/insoles/left_info`, `right_info` | `human_msgs/TactileMapInfo` | out, once and kept: where the cells are, and which foot it is |
| `/sensors/suit/joint_states` | `sensor_msgs/JointState` | out: the joint angles of the person [rad]. The test setup `suit` maps it to `/human/joint_states` |
| `<joint_states>` | `sensor_msgs/JointState` | in, for `imus` and `suit`: the joints of the robot |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, 1 Hz while it sends: the measured rate of each sensor |

| Service | Type | Meaning |
|---|---|---|
| `/sensors/imus/calibrate` | `std_srvs/Trigger` | measure the offset of every gyroscope, with all sensors still |
| `/sensors/imus/send_trigger` | `std_srvs/Trigger` | give one trigger. It refuses while the sensors send nothing |

| Parameter | Of | Default | Meaning |
|---|---|---|---|
| `muscles` | `emg` | `right_rectus_femoris`, `right_biceps_femoris` | names of the channels. `right_` or `left_` at the start gives the side |
| `contraction` | `emg` | 0.2 | how strongly the person contracts, 0 to 1 |
| `amplitude` | `emg` | 0.001 | of the sine at full contraction [V] |
| `frequency` | `emg` | 80.0 | of the sine [Hz] |
| `sample_rate` | `emg` | 1000.0 | of the samples [Hz] |
| `rate` | `emg` | 50.0 | messages per second |
| `segments` | `imus` | pelvis and the three parts of each leg | the segment of each sensor. An empty name is a sensor that is not on the body |
| `slipped` | `imus` | 0.1 | how far the strap of every sensor slipped to the side [rad]; the calibration sees it from gravity |
| `heading` | `imus` | 0.5 | the frame of the orientation of each sensor is turned about the vertical by this times its number [rad] |
| `gyro_offset` | `imus` | 0.02 | what every gyroscope reads too much about each of its axes [rad/s], until it is measured |
| `calibration_duration` | `imus` | 3.0 | how long `calibrate` measures [s] |
| `joint_states` | `imus`, `suit` | `/devices/exo/joint_states` | topic with the joints of the robot |
| `rate` | `imus`, `insoles`, `suit` | 100.0 | messages per second |
| `left_load`, `right_load` | `insoles` | 350.0 | load of each foot [N] |
| `forward` | `insoles` | 0.5 | part of the load that is on the forefoot, 0 to 1. The rest is on the heel |
| `contact_force` | `insoles` | 20.0 | a foot touches the ground from this force on [N] |
| `region_force` | `insoles` | 5.0 | the heel, the midfoot or the forefoot touches the ground from this force on [N] |
| `connect_time` | `emg` | 0.0 | how long it takes to connect [s]. To try what a sensor that connects slowly does |
| `present` | all | true | false: the sensor is not there. It cannot be configured, and an active one loses its sensor. To try both |

## Test

`colcon test --packages-select horus_sim` checks that:

- with `loopback`, every joint reaches its own target, and so does the elbow of the arm;
- with `mujoco`, the leg holds a position against gravity and falls with zero torque.
