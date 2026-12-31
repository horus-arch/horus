# horus_system_tests

The tests of the whole system: a setup runs as a user starts it, and the test is its operator. They run on the simulated
devices of [horus_sim](../horus_sim/README.md), and on any computer. The tests of one node are in the package of that
node.

## Use

The tests have setups of their own, next to the demos of [horus_bringup](../horus_bringup/README.md). The page does not list
them, but each one starts by the path of its file. This one has two devices, the exoskeleton and the arm:

```bash
ros2 launch horus_bringup setup.launch.py setup:=$(ros2 pkg prefix --share horus_system_tests)/setups/two_devices.yaml
```

`Curl` moves only the arm, and needs the stimulation values of the subject. Without them it is refused, with what is missing.
They are found by hand with the protocol `ManualArm`, and typed:

```bash
horus calibrate /devices/arm/calibration pulse_width --unit right_biceps_brachii --values 0.0001 0.0002
```

```bash
horus calibrate /devices/arm/calibration current --unit right_biceps_brachii --values 0.01 0.03
```

```bash
horus run Curl
```

A device that fails on command:

```bash
ros2 launch horus_bringup setup.launch.py setup:=$(ros2 pkg prefix --share horus_system_tests)/setups/faults.yaml
```

Make it report a fault (1), or lose its link (2). HORUS goes to `EMERGENCY_STOP`, and the reason names the hardware. A
reset starts the device again:

```bash
ros2 topic pub --once /devices/exo/fault_injector/commands std_msgs/msg/Float64MultiArray "{data: [1.0]}"
```

```bash
horus status
```

```bash
horus reset
```

## How it works

| Setup | What it is |
|---|---|
| [actuators_off](setups/actuators_off.yaml) | the demo, whose actuators are off at the start, and go off after a stop |
| [faults](setups/faults.yaml) | the demo, with a controller that makes the hardware fail |
| [mujoco](setups/mujoco.yaml) | the demo with gravity |
| [suit](setups/suit.yaml) | the demo, with a suit on the person that gives the joint angles itself |
| [torque](setups/torque.yaml) | the demo with gravity, and every joint in torque |
| [two_devices](setups/two_devices.yaml) | the exoskeleton, and the arm next to it |

### In torque

In `torque` three controllers are one above the other: a stock PID brings each joint to the position of the behavior,
the gravity compensation of `horus_control` adds the torque that carries the leg, and the safety controller limits the
sum. The behaviors are the ones of the other setups; `Assist` only helps to walk, less each time.
**Without a protocol and after a stop the torque is zero, and the legs fall.** A device that must not do this keeps its
joints in position, or has a mechanical brake.

### Two devices

There is one mode for both devices, and a stop is for both. Every step of a protocol names its device, and only the
named ones may move while it runs:

| Protocol of `two_devices` | May move |
|---|---|
| `Home`, `WalkAndCurl` | both, at the same time |
| `Walk`, `Manual` | the exoskeleton |
| `Curl`, `ManualArm` | the arm, with its stimulation channel |
| `LegsRecovery`, `ArmRecovery`, after `Walk` or `Curl` failed | the device of that protocol |
| `Recovery`, after `WalkAndCurl` failed | both |

## Extend

A test starts a setup with `describe()` of [test/system.py](test/system.py), which has the operator too: it asks for
protocols, waits for a mode, and stops everything at the end. A new file is added to one of the lists in
`CMakeLists.txt`.

## Test

The test is always the operator, and most tests also break something. In every one the devices must stop, and move again only
after a reset.

| Test | What it checks |
|---|---|
| `test_system_demo`, `_mujoco`, `_in_torque` | a protocol, a stop, the emergency stop, a recovery; a sensor, the robot, the supervisor and the generator server that die. All on the demo; in MuJoCo and in torque only those in which the weight of a leg matters |
| `test_torque_in_torque` | what is different in torque, and that `Assist` runs to its end |
| `test_faults` | the hardware fails, loses its link, or is switched off by somebody else |
| `test_actuators` | the actuators off at the start, on, off after a stop, and a reset that gives no power |
| `test_two_devices`, `test_no_joints` | only the named device moves; a device with only a stimulation channel |
| `test_sensors_only` | `demo_sensors`: a trial with only the sensors, an emergency stop and a reset without a device |
| `test_calibration` | calibrations in standby and as a step of a protocol, limits of the subject, and that a trial names every file |
| `test_session`, `test_session_settings` | what a trial leaves on disk |
| `test_commander`, `test_console` | Python and the console, also when a program dies |
| `test_page` | the code of the page, through the bridge. Skipped when the page was not built |
| `test_setups` | the launcher: start, stop, another subject |
| `test_suit`, `test_person` | a sensor with finished joint angles; the simulated person |
| `test_new_device_in_position`, `_in_torque` | a device that `horus new` made |
| `test_protocols_of_demo`, `_of_demo_sim` | every protocol of the demos runs to its end |

They take many minutes together. One alone:

```bash
colcon test --packages-select horus_system_tests --ctest-args -R test_faults
```
