# horus_generators

The generators that come with HORUS. With different settings each of them makes many behaviors, without code.

| Generator | What it does | Behaviors |
|---|---|---|
| `horus_generators/Waypoints` | goes smoothly from where the joints are through one or more points, and ends | home, sit, stand |
| `horus_generators/Pattern` | repeats a cycle, without end or for a number of cycles | walk |
| `horus_generators/Guide` | pulls the joints softly along a cycle, with a torque | assisted walk |
| `horus_generators/Manual` | takes the values that the operator sets while it runs, until it is ended | manual |

## Use

A behavior is a name with settings, in the `behaviors.yaml` of the device:

```yaml
/**/generator_server:
  ros__parameters:
    behaviors: [home, walk, assist, manual]

    home:                                        # one point, after 3 s
      generator: horus_generators/Waypoints
      times: [3.0]
      arrive_tolerance: 0.1
      commands: [right_knee_sagittal/position, left_knee_sagittal/position]
      right_knee_sagittal/position: {points: [0.1]}
      left_knee_sagittal/position: {points: [0.1]}

    walk:                                        # both knees follow one curve, half a cycle apart
      generator: horus_generators/Pattern
      period: 3.0
      curves: [knee]
      knee: {values: [0.09, 0.26, 0.26, 0.14, 0.09, 0.21, 0.61, 1.05, 0.87, 0.35]}
      commands: [right_knee_sagittal/position, left_knee_sagittal/position]
      right_knee_sagittal/position: {curve: knee, phase: 0.0}
      left_knee_sagittal/position: {curve: knee, phase: 0.5}

    assist:                                      # the same cycle, as a soft pull towards it
      generator: horus_generators/Guide
      level: 0.6
      curves: [knee]
      knee: {values: [0.09, 0.26, 0.26, 0.14, 0.09, 0.21, 0.61, 1.05, 0.87, 0.35]}
      joints: [right_knee_sagittal]
      right_knee_sagittal: {curve: knee, stiffness: 20.0, damping: 1.0}

    manual:
      generator: horus_generators/Manual
      commands: [right_elbow_sagittal/position, right_biceps_brachii/current]
      right_biceps_brachii/current: {rate: 0.06}   # [A/s]
```

## How it works

A generator gives any command that the safety controller has, by its name there: a position, a torque, a stimulation, or the
gain of a device. A gain that stays the same during a behavior is a `value`:

```yaml
      commands: [right_knee_sagittal/position, right_knee_sagittal/stiffness]
      right_knee_sagittal/position: {curve: knee}
      right_knee_sagittal/stiffness: {value: 40.0}
```

**Waypoints** has a time for each point and, for each command, one value per time. What it does not name rests. With
`arrive_tolerance` it ends only when every joint is that near to its last point, and fails when one is not:
"<joint> did not arrive: it is at 0.300 rad and should be at 0.100 rad".

**Pattern** has one or more curves over a cycle, as values at equal distances. Each command follows a curve with its own phase:
0.5 is the other leg. At the start the positions join the cycle little by little during `start_duration`, from where the
joints are; any other command follows its curve from the first moment. The input `cycles` says after how many it ends, 0 is
without an end. When it is asked to finish, it completes the cycle that runs.

Both pass through their points smoothly and do not go beyond them. Only a joint that already moves when the behavior starts
goes a little farther, while it stops.

**Guide** gives torques: `level * (stiffness * (cycle - position) - damping * velocity)`. Its cycle has the settings of a
Pattern. The person can deviate from it, and is pulled back softly. `level`, 0 to 1, and `cycles` are inputs: a protocol gives
them with the behavior, and the operator can change them while it runs. It needs joints that the safety controller commands in
`effort`, or a controller that takes a torque, and it needs joint velocities. It is a closed loop at the rate of the server, so
keep the pull soft: a stiff one belongs into a controller.

**Manual** has its commands as inputs. A position starts where the joint is and goes to each new value smoothly, no faster than
`speed`. Any other command, such as a stimulation, is sent only once it is set, starts from zero, and changes no faster than its
`rate`. A value outside the range of the safety controller is just not reached.

## Interface

All parameters are read at the start, below the name of the behavior. A setting with a wrong value is refused with the reason.

Waypoints:

| Parameter | Default | Meaning |
|---|---|---|
| `commands` | | what it commands, each as `<name>/<interface>` |
| `times` | | when to be at each point, from the start [s] |
| `<command>.points` | | one value per time, in the unit of the command |
| `<command>.value` | | in place of points: one value for all of them, such as a gain |
| `arrive_tolerance` | 0.0 | how far a joint may be from its last point at the end [rad]. 0: it is not checked |
| `arrive_timeout` | 1.0 | how long it waits for the joints after the last point [s] |

Pattern:

| Parameter | Default | Meaning |
|---|---|---|
| `commands` | | what it commands, each as `<name>/<interface>` |
| `period` | 2.0 | duration of one cycle [s] |
| `start_duration` | 2.0 | time in which the positions join the cycle [s] |
| `curves` | | names of the curves |
| `<curve>.values` | | values over the cycle, without repeating the first one at the end |
| `<command>.curve` | | the curve that the command follows |
| `<command>.phase` | 0.0 | part of the cycle by which it is ahead, 0 to 1 |
| `<command>.scale` | 1.0 | multiplies the curve |
| `<command>.value` | | in place of a curve: one value, such as a gain |

Guide has `period`, `start_duration` and `curves` as Pattern, and:

| Parameter | Default | Meaning |
|---|---|---|
| `joints` | | the joints that it guides |
| `level` | 1.0 | how much of the torque it gives when it starts, 0 to 1 |
| `<joint>.curve`, `.phase`, `.scale` | | as in Pattern |
| `<joint>.stiffness` | | torque for each radian between the joint and its cycle [Nm/rad] |
| `<joint>.damping` | 0.0 | torque against the movement of the joint [Nm s/rad] |

Manual:

| Parameter | Default | Meaning |
|---|---|---|
| `commands` | | what the operator sets, each as `<name>/<interface>` |
| `speed` | 0.5 | largest speed of a position [rad/s] |
| `<command>.rate` | | largest speed of the command [its unit/s]. A command that is no position needs it; for a position it replaces `speed` |

| Input | Of | Meaning |
|---|---|---|
| `cycles` | Pattern, Guide | after how many cycles it ends, counted from the start; 0: without an end |
| `level` | Guide | how much of the torque it gives, 0 to 1 |
| the commands | Manual | the value to go to |

## Test

`test_generators`: each one starts without a jump, goes where its settings say, and refuses wrong settings with the reason.
`test_cycle`: the cycles are counted, and the one that runs is completed.
