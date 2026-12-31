# horus_lifecycle_manager

Brings the lifecycle nodes of a setup up in an order that you choose, and down in the reverse order. A sensor
driver, the node that makes data about the person of it, an estimator and the generator server of a device are
lifecycle nodes: each connects when it is configured and works only while it is active. Without this package each
of them would have to start by itself, at the same moment as all the others.

## Use

The simulated sensors, and a manager that brings them up:

```bash
ros2 run horus_sim person --ros-args -r __ns:=/sensors
```

```bash
ros2 run horus_lifecycle_manager lifecycle_manager --ros-args -r __ns:=/horus -p node_names:="[/sensors/emg, /sensors/imus, /sensors/insoles]"
```

Stop one sensor, and start it again. The other two are not touched:

```bash
ros2 service call /horus/lifecycle_manager/manage_nodes horus_msgs/srv/ManageLifecycleNodes "{command: 1, node: /sensors/emg}"
```

```bash
ros2 service call /horus/lifecycle_manager/manage_nodes horus_msgs/srv/ManageLifecycleNodes "{command: 0, node: /sensors/emg}"
```

How the nodes are:

```bash
ros2 topic echo --once /diagnostics
```

## How it works

It has one list: every node is configured in the order of the list, then every node is activated in that order, and
everything is brought down in the reverse order. A setup has sensors, and a sensor may not be there. So there are two rules:

**A node that fails does not stop the others.** The rest is brought up. The manager reports which node failed and
at which step, and the answer to the request names it too. The reason is in the output of the node itself.

**A start brings up only what is not active.** After a failure, connect the sensor and ask for a start again: the
nodes that work are not touched. A request can also name one node, to stop, reset or start that one alone.

| Request | For each node, or for the one that is named |
|---|---|
| `STARTUP` (0), `RESUME` (2) | configure it if it is unconfigured, then activate it if it is inactive. In the order of the list |
| `PAUSE` (1) | deactivate it: it stops working and stays connected. In the reverse order |
| `RESET` (3) | deactivate it and clean it up: it disconnects. In the reverse order |
| `SHUTDOWN` (4) | reset it and shut it down: it cannot be started again. In the reverse order |

**A node that dies.** The manager asks every node for its state once per second. A node that does not answer is
reported within 2 s. When its launch file starts it again, the manager brings it up, and the others are not touched.
The same happens for a node that appears late at the start: the nodes of one command have `service_timeout` together
to appear, also while the nodes before them configure, and one that comes after that is brought up when it
appears. A node that could not be configured is not tried again by itself: that would fail again, so the operator
decides when.

**A node that has an error while it runs**, such as a driver whose cable was pulled, closes its device and goes to
`unconfigured` by itself (`on_error` of ROS 2). The manager reports `it stopped without a request`, brings it up once, and when
that fails leaves it to the operator: connect the sensor and start it again.

**A sensor that connects slowly.** A step may take `transition_timeout`, 60 s, and the nodes after it wait: such a sensor
is better last in the setup. The driver should have a limit of its own, below that one, because only the driver can say what is
missing. For a sensor that needs longer, set it in the setup:

```yaml
settings:
  /horus/lifecycle_manager: {transition_timeout: 120.0}
```

A node that ends its step after the limit stays `inactive`, and a new start brings it up. When the program of a node ends
during its step, the others do not wait any longer.

**What it does not decide.** Whether the devices may move is decided by the supervisor alone. A node that failed
is a warning there, and the system goes on. To make the system wait for a node, and stop when it is lost, add the
name of that node to `critical` of the supervisor.

**What is stopped on purpose is no fault.** The manager says on `~/stopped` which nodes a request stopped, before it stops
them. The supervisor then waits for such a node in place of an emergency stop, as long as no device may move.

**When the launch is interrupted**, every program gets the signal at the same moment. The reverse order holds for
a request, not for that.

The supervisor, the session and the controllers of a device are not lifecycle nodes and are not in the list: the
controller manager of ros2_control starts the controllers.

## Interface

| Topic or service | Type | Meaning |
|---|---|---|
| `~/manage_nodes` | `horus_msgs/ManageLifecycleNodes` | bring all the nodes, or one of them, up or down. It answers when it is done |
| `~/stopped` | `horus_msgs/StoppedNodes` | out, before a request changes a node and once per second, and kept: the nodes that a request stopped |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, 1 Hz: whether the nodes are as asked, and the state of each node as a value |
| `<node>/change_state`, `<node>/get_state` | services of every lifecycle node | called to do a step and to ask for the state |

| Report | Meaning |
|---|---|
| OK, `10 of 10 nodes are active` | everything is up |
| WARN, `it works on the nodes: ...` | a request is being done |
| WARN, `... as the operator asked` | some nodes are not active because a request stopped them, or nothing was started yet |
| ERROR, `<node>: it cannot be configured`, `it cannot be configured within 60 s (transition_timeout)`, `it does not answer`, `it is inactive`, `it stopped without a request` | a node is not active although it was asked for |

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `node_names` | | full names of the nodes, e.g. `/human/emg`, in the order in which they are brought up |
| `autostart` | true | bring them up when the manager starts. False: wait for a request |
| `service_timeout` | 5.0 | longest wait for a node to answer [s]. It is also the time that the nodes of one command have, together, to appear |
| `transition_timeout` | 60.0 | longest time that a node may take for one step, such as connecting to its sensor [s] |
| `attempt_respawn_reconnection` | true | bring a node up again when it died and was started again, or appears late |

## Test

`test_lifecycle_manager` runs the manager with three simulated sensors, one of which is not there at the start. The
other two must come up, and the report must name the missing one. When it is there, a new start must bring up that
one only. A reset and a start must go through the nodes in the reverse and in the given order, with every node
configured before the first one is activated. One node must be paused and resumed alone, and is said to be stopped on
purpose for as long as it is; one that died is not. A node that is killed and
started again must be reported as missing and then be brought up, without a step of the others. Three nodes that
are never there must cost one `service_timeout` together, not one each. A sensor that connects more slowly than
`transition_timeout` must be reported with that limit, and be brought up by the next start. One whose program dies while it
connects must hold nobody up.
