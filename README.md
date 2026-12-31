<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="doc/logo_dark.png">
    <img src="doc/logo_light.png" width="420" alt="The logo of HORUS">
  </picture>
</p>

# HORUS

[![Build](https://github.com/horus-arch/horus/actions/workflows/build.yaml/badge.svg)](https://github.com/horus-arch/horus/actions/workflows/build.yaml)
[![Test](https://github.com/horus-arch/horus/actions/workflows/test.yaml/badge.svg)](https://github.com/horus-arch/horus/actions/workflows/test.yaml)
[![Lint](https://github.com/horus-arch/horus/actions/workflows/lint.yaml/badge.svg)](https://github.com/horus-arch/horus/actions/workflows/lint.yaml)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**Human Oriented Robotic Unified System**: an open-source ROS 2 (Jazzy) framework for robots that
physically interact with people, such as exoskeletons, wearable sensors and stimulators.

HORUS runs a study with one or more devices on a person: it moves the devices through ros2_control, stops them when
something breaks, calibrates the sensors for each subject, runs the protocols, and records every trial.

The core is device-agnostic. Devices and sensors live in their own repositories and depend on the
core, never the reverse.

> **Version 0.0.1:** Big Bang

## Build

HORUS needs ROS 2 Jazzy and the package `human_msgs`, the messages about the person. It is a repository of its own, so it is
cloned next to HORUS ([horus.repos](horus.repos) lists it for `vcs import`).

```bash
# in the src/ folder of a ROS 2 Jazzy workspace
git clone https://github.com/horus-arch/horus.git
git clone https://github.com/horus-arch/human_msgs.git
cd .. && rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

## Try it without hardware

Start the demo: a simulated exoskeleton, and sensors on the person who wears it.

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

Move it from another terminal, in which the workspace is sourced too:

```bash
horus run Walk
```

The same works on the page of the operator, `http://localhost:8080`, also from a tablet or another computer (see
[`horus_web`](horus_web/README.md)), and from Python. Everything works without the page:

```python
from horus_commander import Horus

with Horus() as horus:
    horus.run('Walk')
```

| Setup | What it shows |
|---|---|
| `demo` | an exoskeleton in position, with EMG, inertial sensors and insoles |
| `demo_sim` | the same exoskeleton moves the legs of a simulated person through straps, in MuJoCo |
| `demo_sensors` | only the sensors on the person, without a device |

The tests have more setups, such as two devices at the same time, every joint in torque, and a device that can fail. See
[`horus_system_tests`](horus_system_tests/README.md) for how to start them.

## How the parts work together

```mermaid
flowchart TB
  operator["Operator<br/>page, console or Python"] -->|start, stop, reset| supervisor["Supervisor<br/>one mode, the protocols"]
  supervisor -->|behavior| server["Generator server<br/>one for each device"]
  supervisor -.->|which devices may move| safety
  server -->|reference| safety["Safety controller<br/>limits, stops"]
  safety -->|command| driver["Driver of the device<br/>ros2_control"]
  driver -->|joint states, sensors| server
  sensors["Drivers of the sensors"] -->|raw data| human["Calibration and the state<br/>of the person"]
  human --> server
  session["Session"] -->|records every trial| disk[("Folder of the trial")]
```

- The **supervisor** has one mode for everything: `INIT`, `STANDBY`, `RUN`, `RECOVERY`, `EMERGENCY_STOP`. A device moves
  only in `RUN` and `RECOVERY`, and only when the protocol names it.
- A **protocol** is a behavior tree. Its steps ask a device for a **behavior**, such as `walk`, which a **generator**
  turns into references by the name of each joint.
- The **safety controller** is the only one that commands a device. When somebody presses the emergency stop, or when
  what it listens to goes silent, it stops the device by itself, in the control loop.
- A **setup** is one file: which devices, which sensors, which protocols, and with which settings.

What a device must do to work with HORUS is in [CONTRACT.md](CONTRACT.md). The package of a new one is made from its URDF
(see [horus_setup_assistant](horus_setup_assistant/README.md)):

```bash
horus new my_exo.urdf
```

## Packages

| Package | Purpose |
|---|---|
| [`horus_lint_common`](horus_lint_common/README.md) | the checks of format, comments and package files, the same for every package |
| [`horus_common`](horus_common/README.md) | what every package builds with, and the executor of every node |
| [`horus_msgs`](horus_msgs/README.md) | the messages between the nodes of HORUS |
| [`horus_control`](horus_control/README.md) | the safety controller, the only one that commands a device, and controllers above it such as a gravity compensation |
| [`horus_human_description`](horus_human_description/README.md) | the body of the person as a model with 23 segments, scaled to the subject |
| [`horus_estimators`](horus_estimators/README.md) | the state of the person from calibrated sensor data: the joint angles, and where the body is |
| [`horus_generator_core`](horus_generator_core/README.md) | the interface of a motion generator, and smooth curves to write one |
| [`horus_generators`](horus_generators/README.md) | the generators: Waypoints (home, sit), Pattern (walk), Guide (help towards a walk, in torque) and Manual (by hand) |
| [`horus_generator_server`](horus_generator_server/README.md) | runs the behaviors of a device, one at a time |
| [`horus_calibration_core`](horus_calibration_core/README.md) | the interface of a calibration, the files of each subject, and the host that runs them in a node |
| [`horus_device_calibration`](horus_device_calibration/README.md) | the calibrations of what a device measures: one node for any value of a device, by name, and a filter that applies a result inside the control loop |
| [`horus_human`](horus_human/README.md) | the sensing nodes for EMG and inertial sensors: raw data of a sensor in, calibrated data about the person out |
| [`horus_supervisor`](horus_supervisor/README.md) | decides who may move the devices, runs the protocols, stops when something breaks |
| [`horus_lifecycle_manager`](horus_lifecycle_manager/README.md) | brings the nodes of a setup up in a chosen order, and one of them back without touching the others |
| [`horus_bt`](horus_bt/README.md) | protocols as behavior trees, and the steps that move a device |
| [`horus_session`](horus_session/README.md) | keeps the subject, and records every trial into a folder that tells what happened |
| [`horus_commander`](horus_commander/README.md) | HORUS from Python and from the console, for scripts and studies, and the recordings as tables |
| [`horus_web`](horus_web/README.md) | the web page of the operator, and what connects a browser to HORUS |
| [`horus_launcher`](horus_launcher/README.md) | starts and stops a whole setup on request, so that the operator chooses it from the page |
| [`horus_bringup`](horus_bringup/README.md) | starts HORUS with one command: a setup, which is one file, or the page to choose one. It has the demos |
| [`horus_setup_assistant`](horus_setup_assistant/README.md) | makes the package of a new device from its URDF: `horus new` |
| [`horus_sim`](horus_sim/README.md) | an exoskeleton, an arm and the sensors on the person, all without hardware, to run and test HORUS on any computer |
| [`horus_system_tests`](horus_system_tests/README.md) | the tests of the whole system |
| [`horus`](horus/README.md) | metapackage: everything but the tests of the whole system |

A real device, a sensor or a study is not in this repository. It is a package of its own, next to HORUS. Where something new
goes is in [CONTRIBUTING.md](CONTRIBUTING.md).

## Middleware

HORUS runs on Cyclone DDS, not on the default of ROS 2 Jazzy, and it keeps its messages inside the computer (see
`horus_common` for the reason). The launch files of HORUS and its tests set both by themselves. A terminal in
which you use `ros2` commands, RViz or a recorder next to HORUS needs the same two settings, or it does not see HORUS:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Put both lines in `~/.bashrc` to have them in every terminal.

When a second computer has to see the topics, start HORUS with `discovery_range:=SUBNET`, and use `SUBNET` in the
second line on both computers.

## Checks

`make` alone shows the commands. They work offline, from the root of this repository, with the workspace sourced:

```bash
make check PACKAGE=horus_session
```

| Command | What it does |
|---|---|
| `make build` | builds HORUS in the workspace, with its tests |
| `make test` | runs the tests; none needs a device |
| `make format` | corrects the format of C++ and Python (clang-format, ruff) |
| `make check-format` | looks at the format, changes nothing |
| `make cppcheck` | looks for simple bugs in C++, in a second |
| `make tidy` | looks for deeper bugs and wrong names in C++ with clang-tidy; first `make build` |
| `make check` | format, cppcheck and tests: before a push |

With `PACKAGE=` a command works on one package, without it on all of HORUS. All the tests take long.

`make test` also checks that every class, function and member is documented, and the CMake and XML files
([horus_lint_common](horus_lint_common/README.md)).

What the checks need, once:

```bash
sudo apt install pipx clang-format clang-tidy cppcheck
pipx install pre-commit && pipx install ruff==0.8.6
pre-commit install                                             # once per clone
```

After that, each commit corrects the format and runs cppcheck, for the files that changed. On GitHub, a pull request
runs the same, the tests, and clang-tidy for the lines that it changes.

See [CONTRIBUTING.md](CONTRIBUTING.md).

## Documentation

The [documentation site](https://horus-arch.github.io/horus_docs/) has the first steps, the concepts, a guide to set up a
device, and tutorials. It is built from the repository [horus_docs](https://github.com/horus-arch/horus_docs).

## License

[MIT](LICENSE)
