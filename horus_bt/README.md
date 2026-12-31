# horus_bt

Runs the protocols of HORUS. A protocol is a behavior tree: a list of steps in an XML file, that can be changed without
code. This package has the steps that move a device, and the class that runs a tree for the supervisor. It uses
[BehaviorTree.CPP](https://www.behaviortree.dev), so its sequences, retries and conditions can all be used.

## Use

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="Walk">
    <Sequence>
      <ExecuteBehavior behavior="home"/>
      <ExecuteBehavior behavior="walk" duration="10"/>
      <ExecuteBehavior behavior="home"/>
    </Sequence>
  </BehaviorTree>
</root>
```

Give the file to the supervisor in `tree_files`, and the name of the tree in `protocols`.

## How it works

- One tree runs at a time, on a thread of its own. A halt does not wait for the next tick, and cancels the behavior that
  runs.
- Every protocol is built once at the start, so a wrong file, an unknown step or an unknown device is found before
  anything moves. Two trees with the same name are refused, with both files.
- The devices of a tree are those that its steps name in `device`. The supervisor lets only these move while the
  tree runs, so a device that the tree does not name refuses every command. A step that takes `device` from the
  blackboard (`device="{which}"`) can mean any device, so all of them count.
- When the mode changes to one without motion, the supervisor cancels every movement of every device, whoever
  asked for it: a behavior, a trajectory of another program, and a value that the operator sets by hand. From `RUN`
  to `RECOVERY` only the tree of the protocol stops: a movement that another program asked for is not cancelled.
- When a step fails, the operator sees which one and why, for example
  `home: right_knee_sagittal did not arrive: it is at 0.300 rad and should be at 0.100 rad`.

## Interface

| Step | Setting | Meaning |
|---|---|---|
| `ExecuteBehavior` | `behavior` | name of a behavior of the generator server |
| | `duration` | after this time [s] the step asks the behavior to finish, and waits for its end: a walk completes its stride. Without it the step waits until the behavior ends by itself |
| | `speed` | how fast, as a share of the speed of the behavior: 0.5 is half |
| | `inputs` | what it starts with, `<input>=<value>` separated by spaces, for example an assistance level |
| | `device` | name of the device. Not needed when there is only one; with more, every step needs it |
| `Calibrate` | `node` | fully qualified name of a node with calibrations, such as `/human/emg` |
| | `calibration` | name of the calibration, from the settings of that node |
| | `unit` | one unit, such as a muscle. Without it, all units |
| `AtPose` | `pose` | `<joint>=<position>` for each joint, by name, separated by spaces [rad] or [m] |
| | `tolerance` | most that each joint may be away [rad] or [m]; 0.05 when it is not given |
| | `device` | name of the device. Not needed when there is only one |
| `SendTrigger` | | none: the setup says who gets the trigger (`triggers` of the supervisor) |

`AtPose` checks that the joints are at a pose, for example before a walk: SUCCESS when every joint is within the tolerance,
else FAILURE with the joint and where it is, such as `AtPose: left_knee_sagittal is at 0.300, not at 0.100 within 0.050`. It
moves nothing, so it does not count as a step that moves its device, and it does not wait: to wait for a pose, put it in
`RetryUntilSuccessful`, which asks again at every tick. It reads `/devices/<device>/joint_states`, from when its tree is
loaded; positions older than `joint_states_timeout` of the supervisor count as none.

`Calibrate` runs a calibration of a node as a step, for example the MVC of every muscle before a trial. The step
ends when the calibration has a result, and fails when it has none. While it runs, the supervisor lists it in
`calibrating`, and the node allows it although a protocol runs; every other calibration stays refused. A calibration
that collects until the operator says that it is done ends with the button `Done` of the page, or with
`ros2 service call <node>/finish std_srvs/srv/Trigger`. A halt of the tree cancels it, without a result.

`SendTrigger` sends a trigger to other systems that record by themselves, so that their recordings can be lined up
with the trial. Only a protocol with this step sends one:

```xml
<Sequence>
  <ExecuteBehavior behavior="home"/>
  <SendTrigger/>
  <ExecuteBehavior behavior="walk" duration="10"/>
  <SendTrigger/>
</Sequence>
```

It waits until the trial is recorded, calls every service in `triggers` at the same moment, and ends when each has answered,
so the next step starts after the pulse. It never fails: a receiver that is not there, that says why it gave no pulse, or that
does not answer within `trigger_timeout` of the supervisor is a warning of the supervisor, which the trial keeps. The same
when nothing is recorded for 2 s, and when nobody is in `triggers`. A stop of the protocol skips the triggers that did not
come yet.

The tree `Record` of [trees/record.xml](trees/record.xml) moves nothing and goes on until the operator stops it, to record only
the sensors of a person. A setup names it as `$(find-pkg-share horus_bt)/trees/record.xml` (see `horus_bringup`).

## Extend

To add steps, write leaves of BehaviorTree.CPP in a library of your own, and name the library in `leaf_plugins` of the
supervisor. The leaves of this package are loaded in the same way and are an example: each is one file in
[plugins](plugins), and [register_leaves.cpp](plugins/register_leaves.cpp) names them.

1. Get the ROS node and the devices with `horus_bt::context(config)`. Do not store the node in the leaf.
2. Do not wait in a leaf: return `RUNNING`, and look again at the next tick, every 20 ms.
3. Check the settings in the constructor, so that a wrong one is found at the start.
4. A leaf that moves a device has a setting `device`, as `ExecuteBehavior` has. That is how the supervisor knows
   which devices a tree moves. A device that no step names does not move. A condition (`BT::ConditionNode`) moves
   nothing: its `device` does not count, as for `AtPose`.
5. Before returning `FAILURE`, write the reason in `context->problem`. What went wrong without that the protocol must
   end goes to `context->warn()`: the operator sees it, and the trial keeps it.
6. Register them with `BT_REGISTER_NODES`, and compile the library with the definition `BT_PLUGIN_EXPORT`.

## Test

`test_tree_runner` plays a generator server, a node with calibrations, the joints and the receivers of a trigger. A protocol
runs its steps, and a failure says why. After its duration a walk completes its stride, one that cannot be asked is cancelled,
and a halt cancels at once. Wrong trees are found before they run. `Calibrate`, `AtPose` and `SendTrigger` do what is said above,
also when they are halted. The protocols of the demos are tested in
[horus_system_tests](../horus_system_tests/README.md).
