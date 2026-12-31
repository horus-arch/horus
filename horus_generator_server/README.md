# horus_generator_server

Runs the behaviors of a device. A **behavior** is a name with settings, such as `home` or `walk`, and a **generator** is
the calculation behind it. The server runs one at a time, and sends its values by name and at a fixed rate to the safety
controller. It is also the only one that switches its device: the link, the actuators, and the controllers above the
safety controller.

## Use

A setup starts it with the behaviors of the device. To try it alone, without the rest of HORUS, use four terminals. First, the
simulated exoskeleton with gravity:

```bash
ros2 launch horus_sim exo.launch.py hw:=mujoco controller:=safety_controller controller_config:=$(ros2 pkg prefix --share horus_sim)/config/safety_controller.yaml
```

Second, the server with the behaviors `home`, `sit` and `walk`:

```bash
ros2 run horus_generator_server generator_server --ros-args -r __ns:=/devices/exo -p use_sim_time:=true --params-file $(ros2 pkg prefix --share horus_sim)/config/behaviors.yaml
```

Third, the supervisor, which allows motion (mode 2 is `RUN`):

```bash
ros2 topic pub -r 10 /horus/supervisor/state horus_msgs/msg/SupervisorState "{mode: 2, may_move: [exo]}"
```

Fourth, start the server and walk. Ctrl+C cancels the walk, and the device stays where it is:

```bash
ros2 lifecycle set /devices/exo/generator_server configure && ros2 lifecycle set /devices/exo/generator_server activate
```

```bash
ros2 action send_goal /devices/exo/generator_server/execute_behavior horus_msgs/action/ExecuteBehavior "{behavior: walk}"
```

Then go home, which ends by itself:

```bash
ros2 action send_goal /devices/exo/generator_server/execute_behavior horus_msgs/action/ExecuteBehavior "{behavior: home}"
```

## How it works

### A movement

- **One at a time.** A new one replaces the one that runs, and goes on from its last command. A command that the new one does
  not name gets its `on_idle`, so a stimulation ends when another behavior starts.
- **It starts with values.** A goal has a speed, as a share of the behavior's own, and values for its inputs, such as an
  assistance level: one `walk` serves every speed of a study. A speed above `max_speed_scale` is refused.
- **It takes values while it runs.** `speed_scale` changes the speed of every movement: 0.5 is half as fast, and 0 waits. The
  inputs of the behavior are on `generator_server/inputs`, and `generator_server/set_inputs` sets them: all of them, or none,
  with the reason. An input that is a command of the safety controller has its name, so its range is in the parameters of the
  safety controller, and a client needs to know nothing of the generator.
- **It sees the device.** In every step a generator gets where the joints are, their velocities and torques, and every other
  value that the device reports. When `joint_states` stop for `joint_states_timeout`, the movement fails: a torque may depend on them.

### How it ends

| What happens | What follows |
|---|---|
| its time is over, or `generator_server/finish` asked for it | it succeeds. A walk that is asked to finish completes its cycle first |
| it is cancelled, or another one replaces it | it ends at once, and the device is idle or does the new one |
| the supervisor does not let the device move any more | it ends at once |
| the generator says that it cannot go on, such as `Waypoints` with an `arrive_tolerance` | it fails, with the reason |
| the safety controller does not follow for `device_timeout` | it fails, with what the safety controller says |
| the server dies | the safety controller hears no end, and stops the device |

The server does not check whether a joint follows its command: a joint that is soft on purpose does not. A behavior that must
arrive says so in its own settings.

A goal that cannot start changes nothing, and what runs goes on. Wrong settings are found at `configure`, before anything moves.

### Controllers above the safety controller

A behavior can need controllers of its own, such as a stock `pid_controller` that turns its positions into torques. They are
loaded inactive, and the server makes exactly those of the behavior that runs active.

- `<behavior>.controllers` names them. `<behavior>.output` is the one of them that takes the values of the behavior, on
  `<output>/reference`. Without an `output` all values go to the safety controller.
- `controllers` and `output` without the name of a behavior are for the whole device: every behavior that names none uses
  them, and so does a trajectory of another program. So the same behaviors run on a device in position and on one in torque.
  A behavior that gives torques itself says `output: safety_controller`.
- The values go out in the order of the controller, read from the controller manager. Its first quantity goes in `values`, a
  second one, such as a velocity, in `values_dot`. When the behavior does not give one of them, a position keeps the last one
  of the movement before, and any other value is missing: the behavior fails with its name.
- **After a movement they keep the pose.** The server goes on sending the last positions until the device may not move any
  more. Then it switches them off, and every command does its `on_idle`.
- **A switch ends the movement before it.** ros2_control restarts the safety controller when a controller above it is
  switched. So the device is idle for a moment between two movements with different controllers, and not between two with
  the same.
- **Nobody else writes into the safety controller.** While a controller is active that no behavior names, no movement starts,
  and one that runs ends with the name of that controller.

### The device and its actuators

The server says on `generator_server/state` what the device does, and why:

| State | Meaning |
|---|---|
| starting | it is being switched on or off, a controller of `start_controllers` is not loaded, or something has not spoken yet |
| actuators off | it is connected and measures, and can be calibrated, but nothing moves it |
| ready | its actuators are on, and no behavior runs |
| moving | a behavior runs |
| stopped | its safety controller stopped it |
| failed | its hardware failed, its program ended, or it went silent |
| off | the link is closed |

`generator_server/switch_device` switches it. The supervisor asks for that when the operator does:

| Command | What it does |
|---|---|
| `ON`, `OFF` | opens and closes the link. After `ON` the actuators are off, unless `power_at_start` is true |
| `ACTUATORS_ON`, `ACTUATORS_OFF` | the actuators only. The link stays, and what the device measures goes on |
| `RECOVER` | after a failure: starts what is not active, which clears the fault of the driver. A device whose actuators were off gets no power by it |
| `GIVE_UP` | nobody waits any more: what was being switched on is undone |

- To start, the hardware is activated first, and then the controllers of `start_controllers`, in their order. In this order no
  controller sends the pose of before to actuators that go on.
- The emergency stop ends a start. A start that does not work, or that is ended, leaves the actuators off.
- With `off_after_stop` the server switches the actuators off by itself when the safety controller has stopped the
  device for that time. A joint that needs power to carry a weight falls then.
- The server switches nothing when it starts itself. Hardware that is inactive means actuators off, and unconfigured
  means off.
- When the program of the driver ends, the reason is "its program (ros2_control_node) ended: start the setup again".
- A device can have no joints, such as a stimulator: its `joint_states` are then empty, and it is ready all the same.

### Trajectories of other programs

A trajectory, from MoveIt or a script, comes by the standard action `FollowJointTrajectory` and follows the same rules. Its
tolerances and its start time are ignored: it starts at once, from where the joints are. It moves the device only while a
protocol or a program lets the device move, and it replaces the behavior that runs.

## Interface

Names are relative to the namespace of the device, e.g. `/devices/exo`.

| Action | Type | Meaning |
|---|---|---|
| `generator_server/execute_behavior` | `horus_msgs/ExecuteBehavior` | run a behavior |
| `generator_server/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | run a trajectory |

| Service | Type | Meaning |
|---|---|---|
| `generator_server/finish` | `std_srvs/Trigger` | let the behavior that runs end well: at once, or at the end of its cycle. Refused when none runs |
| `generator_server/set_inputs` | `horus_msgs/SetInputs` | set inputs of the behavior that runs |
| `generator_server/switch_device` | `horus_msgs/SwitchDevice` | switch the device or its actuators. The answer comes when it is done. For the supervisor: an operator or a program asks the supervisor |

| Topic | Type | Direction |
|---|---|---|
| `generator_server/state` | `horus_msgs/DeviceState` | out, 10 Hz: what the device does, why, and the names of its behaviors |
| `generator_server/inputs` | `horus_msgs/BehaviorInputs` | out, latched: the inputs of the behavior that runs, and their targets |
| `safety_controller/reference` | `control_msgs/DynamicJointState` | out: the values of the behavior |
| `<output>/reference` | `control_msgs/MultiDOFCommand` | out: the values that a controller above takes, in its order |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, 10 Hz once the device has spoken: the same as the state, an error when it failed |
| `joint_states`, `dynamic_joint_states` | `sensor_msgs/JointState`, `control_msgs/DynamicJointState` | in: where the joints are, and every other value of the device |
| `safety_controller/state` | `horus_msgs/SafetyState` | in: whether what is sent reaches the device |
| `/horus/supervisor/state` | `horus_msgs/SupervisorState` | in: whether the device may move |
| `/horus/supervisor/estop` | `horus_msgs/EmergencyStop` | in: ends a start of the device; the safety controller stops it |
| `controller_manager/activity` | `controller_manager_msgs/ControllerManagerActivity` | in, latched: the states of the hardware and of the controllers |

It calls `list_controllers`, `switch_controller`, `list_hardware_components` and `set_hardware_component_state` of the
controller manager.

| Parameter | Default | Meaning |
|---|---|---|
| `behaviors` | | names of the behaviors |
| `<behavior>.generator` | | its generator, e.g. `horus_generators/Waypoints` |
| `<behavior>.*` | | the settings of that generator |
| `controllers` | [] | the controllers above the safety controller that bring the joints to a position, for every behavior that names none, and for trajectories |
| `output` | "" | the one of them that takes the positions |
| `<behavior>.controllers`, `<behavior>.output` | [], "" | its own, in place of those |
| `rate` | 100.0 | commands per second [Hz] |
| `speed_scale` | 1.0 | speed of every movement, from 0 to `max_speed_scale`. It can change while it runs |
| `max_speed_scale` | 2.0 | the highest speed that a goal or `speed_scale` may ask |
| `start_controllers` | [safety_controller] | the controllers that are active when the actuators are on and no behavior runs, in the order in which they start. The launcher fills it from `start` in the setup |
| `power_at_start` | false | whether the actuators go on when the device is switched on |
| `off_after_stop` | -1.0 | the actuators go off this long after a stop [s]. Negative: never |
| `position_timeout` | 0.05 | a joint whose position is not a number counts as where it was for this time [s] |
| `joint_states_timeout` | 0.2 | a movement ends when the device sends no `joint_states` for this time [s] |
| `device_timeout` | 0.5 | the device failed when its `joint_states` or its safety controller are silent for this time, and a movement ends when the safety controller does not let it through for so long [s] |
| `controller_timeout` | 3.0 | longest time for the controllers of the device to be switched [s] |

## Extend

A new behavior needs only settings. A new kind of movement needs a generator: see
[horus_generator_core](../horus_generator_core/README.md).

## Test

- **On the simulated exoskeleton,** without and with gravity: `test_generator_server` (home ends, a walk repeats without
  jumps and completes its stride when it is asked to finish, one behavior replaces another, a trajectory, the speed, a position that is
  missing for a moment, and the server dies; with gravity only the cases that it can change),
  `test_inputs` (the arm by hand), `test_controllers` (a controller above, and a cascade with the stock PID), `test_unnamed`
  (a controller that no behavior names) and `test_actuators` (the actuators on and off, a failure, a long stop, a
  restart of the server, and the end of the controller manager).
- **Without a robot:** `test_device_hardware` (the order in which a device starts and stops, with a controller manager that the
  test plays), `test_switching_rules` (the rules of the actuators), `test_command_output`, `test_controller_chain` and
  `test_settings`.
