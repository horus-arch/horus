# horus_device_calibration

The calibrations of what a device measures. The driver of a device gives raw values, as the hardware reads them.
What must be found for a subject or for a session, such as the zero of a torque sensor or how far a knee bends, is found and
applied here, outside the driver, in the same way as for the sensors on the person.

One node does this for **any value of a device, by its name**. A new sensor of a device needs no code and no new
node: a line in the description of the device, and its name in the settings of this node.

The package has that node, the calibrations `Zero` and `Range`, and the filter `Offset`, which applies a result inside
the control loop.

## Use

Start the demo. Its device has an offset without load, in the torque sensor of each joint and in a sensor that is tied to no
joint, `right_thigh_interaction`:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

Every value of the device is on one topic, by name:

```bash
ros2 topic echo --once /devices/exo/dynamic_joint_states
```

Zero the torque of every joint, then the thigh sensor, and read the corrected values:

```bash
horus calibrate /devices/exo/calibration torque_zero
```

```bash
horus calibrate /devices/exo/calibration interaction_zero
```

```bash
ros2 topic echo --once /devices/exo/calibration/values
```

On the page, the device is one more card of the screen `Calibration`.

## How it works

**Every value of a device has a name of the same form,** `<name>/<interface>`, because the driver gives it through
ros2_control: the torque of a joint is `right_knee_sagittal/effort`, and the torque of a sensor on the thigh is
`right_thigh_interaction/torque`. The node reads all of them on `dynamic_joint_states`, so it does not know what a joint or
a load cell is.

**A calibration handles one interface,** of the names that it lists, or of every name that has that interface. Each name is a
**unit**, with its own result and files (see [horus_calibration_core](../horus_calibration_core/README.md)):

```yaml
/devices/exo/calibration:
  ros__parameters:
    calibrations: [torque_zero, interaction_zero]
    torque_zero:
      type: horus_device_calibration/Zero    # the plugin that calculates it
      interface: effort                      # of every joint
    interaction_zero:
      type: horus_device_calibration/Zero
      interface: torque
      names: [right_thigh_interaction]       # only this sensor
```

`Zero` needs a value at rest: bring the device to rest first, for example with the protocol `Home`. It gives no result when the
value changed by more than `tolerance`.

### Limits of the subject

A result can be a **limit**: `limit_max` names the number that is the most that the subject takes, and `limit_min` the least. The
node writes them to the safety controller, which keeps that command within them in every behavior. Such a calibration lists its
`names`, and corrects nothing.

```yaml
    knee_range:
      type: horus_device_calibration/Range   # the lowest and the highest value while it collects
      interface: position
      names: [right_knee_sagittal, left_knee_sagittal]
      until_done: true                       # until the operator presses Done
      limit_min: lowest
      limit_max: highest
    current:
      type: horus_calibration_core/Typed     # what the operator types
      interface: current                     # of the stimulation channel
      names: [right_biceps_brachii]
      fields: [threshold, maximum]
      limit_max: maximum
```

- **How far a joint goes** is collected while it moves. A joint moves only in a protocol, so a protocol runs the calibration as a
  step, next to a behavior that moves the joint. The demo has `KneeRange`. The limit counts at once, for the rest of that
  protocol too.
- **A typed value** is found by hand with a protocol, such as one of `horus_generators/Manual`, and typed after it. To find a
  higher one, type a higher one first: the limit counts by hand too.
- A joint outside a new range is brought into it, at its rate limit, the next time that the device may move. A behavior whose
  pose is outside stays at the limit, so move the joint through every pose that the protocols use.

With a body model (`body`), the node also has how far each joint of a person goes: typed for the subject, or else the normal
range of a healthy adult (see [horus_human_description](../horus_human_description/README.md)). For each side of a
joint:

| Measured here | Typed for the subject | What counts |
|---|---|---|
| yes | no | the measured one |
| yes | yes | the narrower one |
| no | yes | the typed one |
| no | no | the normal one, and `/diagnostics` names the joint |

One of the body that is beyond the range of the device limits nothing. The normal ranges count flexion as positive, and zero
when standing, as every joint of HORUS does. **A device with another sign or zero would hardly move,** so its description must
follow that rule.

**Until the safety controller holds the limits of the subject, the supervisor starts nothing that moves the device.** The node
reads them back twice per second, and writes again what is missing, for example after the controller started again.

### Where a correction is applied

In **one** place, chosen with the parameter `controller`:

| `controller` | Who corrects | Use it when |
|---|---|---|
| empty | the node: it publishes the corrected values on `~/values`, and only those that have a result | the values are shown, recorded or used by an estimator. The demo does this |
| the name of a filter controller | that controller: the node writes the numbers of each result into its settings, and publishes no values | a controller uses the value in the control loop, and asks for `<controller>/<name>/<interface>` |

The filter controller is the stock `chained_filter_controller`, with the filter `Offset` first in the chain of each value.
`test/calibration_filter.yaml` is a complete example. Start it before every controller that asks for a corrected value.

- Until the controller holds a result, that unit counts as not calibrated, and the reason is on `/diagnostics`: it is not there,
  does not answer, does not filter the value, or does not take it. So a protocol that `needs` it does not start.
- A number in the controller that belongs to no result in use goes back to zero. Another subject starts from the raw values.
- While a protocol runs, the controller gets only what a step of that protocol calibrated.

Two calibrations can handle the same value. They are applied in the order of the settings, and the value is given only when each
has a result. A value that is not a number is left out.

## Interface

The calibration node, in the namespace of its device. Its action, its services and its report are those of every node with
calibrations (`horus_calibration_core`).

| Topic or service | Type | Meaning |
|---|---|---|
| `dynamic_joint_states` | `control_msgs/DynamicJointState` | in: every value that the device measures, by name |
| `~/values` | `control_msgs/DynamicJointState` | out, without `controller`: the corrected values, by the same names |
| `<body>` | `horus_msgs/BodyState` | in: how far the joints of the subject go |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, twice per second: how many values are calibrated, or what is missing |
| parameters of `<controller>` and of `safety_controller` | services of `rcl_interfaces` | called: where the numbers of a result and the limits go, and are read back |

| Parameter | Default | Meaning |
|---|---|---|
| `source` | `dynamic_joint_states` | topic with the values of the device |
| `source_timeout` | 1.0 | the device is silent after this time without data [s] |
| `controller` | "" | name of the controller that corrects the values in the control loop. Empty: the node corrects them |
| `controller_timeout` | 2.0 | longest wait for that controller, or the safety controller, to answer a request [s] |
| `body` | "" | topic of the body of the subject. The launcher sets it when the setup has a body model |
| `<name>.interface` | | the interface that the calibration `<name>` handles, e.g. `effort`. Every calibration needs it |
| `<name>.names` | [] | the names whose interface it handles. Empty: every name that has it |
| `<name>.limit_max`, `<name>.limit_min` | "" | the number of a result that is the most, or the least, that the subject takes |
| `<name>.tolerance` | 0.5 | of `Zero`: most that the value may change while it is collected, in its own unit |
| `<name>.smallest` | 0.05 | of `Range`: the least that the value must move, in its own unit. A smaller range would hold the joint still |
| `calibrations`, `<name>.type`, `.duration`, `.until_done`, `.hint`, `data_root` | | see `horus_calibration_core` |

The result of `Zero` is `offset`, the mean, which is subtracted. The result of `Range` is `lowest` and `highest`. The filter
`horus_device_calibration/Offset` has the parameter `offset`, which can be set while the controller runs.

## Extend

| To add | What it takes |
|---|---|
| a sensor of a device, tied to a joint or not | its `<sensor>` in the description of the device, and its name under a calibration in the settings. No code |
| the same calculation on another interface | a calibration in the settings, with that `interface`. No code |
| another calculation, such as a gain | one plugin of `horus_calibration_core`, named in the settings |
| that calculation inside the control loop | a filter that has a parameter for each number of its result, as `Offset` has `offset` |
| a value that does not come through ros2_control | a node of its own, as each kind of sensor on the person has one. The last case |

## Test

- **The calculations:** `test_zero`, `test_range`, and `test_joined_limits` (the table above).
- **The node,** with a device that the test plays: `test_calibration_node` (what is calibrated, saved and loaded, the raw data,
  and what a protocol forbids), `test_typed_values`, and `test_errors` (a step of the lifecycle that breaks off in the middle
  leaves nothing open).
- **With real controllers on the simulated exoskeleton:** `test_calibration_controller` (a result in the control loop),
  `test_subject_limit` and `test_body_limits` (the limits in the safety controller, also when they are lost or refused), and
  `test_controller_settings` (a controller that does not answer).
- `test_calibration` of `horus_system_tests` collects the range of the knees in a protocol.

Not tested: a controller that uses a corrected value for a command, and what a joint does when its offset changes while it is
commanded in torque.
