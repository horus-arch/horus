# horus_common

Shared **build configuration** for the HORUS packages, plus the executor of every node.

- `horus_package()`: one CMake macro, so every package configures the build identically.
- `horus_register_node()`: a CMake macro that makes the program of a node, with the executor of HORUS.
- `horus_common/executor.hpp`: `horus_common::Executor`, the executor every HORUS component uses.
- `horus_common/shutdown.hpp`: `horus_common::awaitShutdown()`, called first in the destructor of what owns
  action servers or clients. The reason is [below](#why-horus-has-an-executor-of-its-own).
- Per-joint parameters and interface names are not a helper here: controllers declare them with
  `generate_parameter_library` (`__map_joints`), as ros2_controllers does.

## Use

### `horus_package()`

Exported via `CONFIG_EXTRAS` (`cmake/horus_package.cmake`). Call it right after `project()`:

```cmake
find_package(horus_common REQUIRED)
horus_package()
```

It sets:

| Setting | Value |
|---|---|
| C++ standard | 17 |
| Warnings | `-Wall -Wextra -Wpedantic -Wshadow -Wnull-dereference` |
| Build type when none is given | `Release` |
| `CMAKE_EXPORT_COMPILE_COMMANDS` | `ON` (for clangd and clang-tidy) |
| `HORUS_RMW` | `rmw_cyclonedds_cpp`: every test of the package runs with this middleware |
| `HORUS_DISCOVERY_RANGE` | `LOCALHOST`: in every test the messages stay inside the computer |

At every build it also installs the version and the commit that the package is built from, with `-dirty` when files were
changed after that commit. A setup writes them into each trial:

```bash
cat $(ros2 pkg prefix horus_control)/share/ament_index/resource_index/horus_version/horus_control
```

### The middleware

HORUS runs on **Cyclone DDS**, and keeps its messages **inside the computer**. Both come from tests on the simulated
exoskeleton, with a limit of 0.1 s for the reference of a moving device:

| | Fast DDS, the default of ROS 2 Jazzy | Cyclone DDS, through the network card | Cyclone DDS, inside the computer |
|---|---|---|---|
| a program joins while the device walks, 90 times | the device stopped 4 times, and 17 times inside the computer | 0 stops | 0 stops |
| four complete systems at the same time | passed | 2 of 4 tests failed: reference lost | passed |

- `horus_package()` makes every test of a package run like this.
- `horus_bringup` sets it for everything that it starts. Its argument `discovery_range` opens it to the network.
- A terminal that talks to HORUS needs the same two settings: see the README of the repository.

### The executor

Every HORUS node runs on rclcpp's **`EventsCBGExecutor`** (in rclcpp since Jazzy 28.1): event
driven, parallel per callback group, with a lower CPU load than the SingleThreaded and
MultiThreaded executors. A node gets it when it is registered:

```cmake
horus_register_node(my_component PLUGIN "my_pkg::MyNode" EXECUTABLE my_node)
```

Each node is a program of its own. Why HORUS does not load several into one process is
[below](#one-process-for-each-node).

Code that needs an executor of its own (a private callback-group executor spun by hand, as the
behavior-tree leaves and the lifecycle manager do, or a test) uses the class in
`horus_common/executor.hpp`, never one of rclcpp:

```cpp
#include "horus_common/executor.hpp"

horus_common::Executor exec_;  /**< spins only this component's callback group */
```

Python nodes use rclpy's executor: rclpy has no callback-group events executor.

### Why HORUS has an executor of its own

**The problem.** With rclcpp's `EventsCBGExecutor`, a node that has an **action** server or client can hang at Ctrl-C.
It does not end, and its launch kills it about 15 s later. Measured with a small node, stopped 100 times in each case:

| The node has | Executor | Stops that hung |
|---|---|---|
| an action server | `EventsCBGExecutor` | 48 of 100 |
| an action server | `horus_common::Executor` | 0 of 100 |
| an action server | the single-threaded or the multi-threaded one of rclcpp | 0 of 100 |
| a service only | `EventsCBGExecutor` | 0 of 100 |

**Why it happens** (rclcpp 28.1.23, ROS 2 Jazzy). At Ctrl-C two threads clean up at the same time: rclcpp shuts down on
the thread of its signal handler, and `main()` goes on after `spin()`. Both take the same locks, and there are two ways
to wait for ever:

1. **One thread waits for itself.** `main()` destroys the node while the signal thread holds the lock of a callback
   group. The signal thread then has the last reference to the action server. Deleting it asks for the lock that the
   thread already holds.
2. **The two threads wait for each other.** `main()` removes the node from the executor: it holds the lock of the
   callback group and wants the one of the shutdown. The signal thread holds the one of the shutdown and wants that of
   the group.

**The solution.** `main()` waits until the shutdown has ended, and cleans up only then. HORUS keeps
`EventsCBGExecutor`, for its low CPU load, and adds this wait in two places:

| Where | What it does | For |
|---|---|---|
| `horus_common::Executor::spin()` | returns only when a shutdown that has begun has ended | every program made by `horus_register_node()`, and every executor that code of HORUS creates |
| `horus_common::awaitShutdown()` | the same wait, called first in a destructor | a node with action servers or clients that is loaded into a container, which runs another executor |

```cpp
#include "horus_common/shutdown.hpp"

MyNode::~MyNode() { horus_common::awaitShutdown(get_node_base_interface()->get_context()); }
```

**What to do in a new package:**

- Register the node with `horus_register_node()`, and never create an executor of rclcpp.
- Call `awaitShutdown()` in the destructor of a class that owns an action server or client.
- Send the feedback of an action with `sendUnlessShutdown()`, of the same header: a goal throws when the program was told
  to end meanwhile, and a publisher does not.
- A program without HORUS that runs on `EventsCBGExecutor`, such as the driver of a sensor: offer a service in place of
  an action, or use the single-threaded or the multi-threaded executor.

**Its limit.** The wait calls `rclcpp::Context::shutdown()` a second time, which waits because the first call holds a
lock from its start to its end. If rclcpp changes that, the wait does nothing, and the hang can come back.

### One process for each node

ROS 2 can load several nodes into one process, which it calls composition. The C++ nodes of HORUS are built as components,
but HORUS starts each one as a program of its own and has no option for the other way: what it gains is less than what it
costs.

- **A crash takes more with it.** When one node crashes, every node of its process ends. With the supervisor and the
  generators among them the device stops until a reset, and with the recorder the rest of the trial is not recorded.
- **A small gain.** Messages arrive a little earlier, but the wait for the next cycle of a generator is much longer than that.
  Memory is saved mostly when the supervisor, the generators and the recorder share the process too: the case in which a
  crash costs the most.

## Test

`test_executor`: `spin()` returns only when a shutdown has ended, `cancel()` still ends it at once, and feedback that comes
too late is no error.
