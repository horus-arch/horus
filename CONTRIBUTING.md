# Contributing to HORUS

Please read the [Code of Conduct](CODE_OF_CONDUCT.md).

## Before you open a pull request

```bash
make format                        # clang-format and ruff correct the files
make check PACKAGE=<pkg>           # format, cppcheck, build and tests of one package
make tidy PACKAGE=<pkg>            # clang-tidy: bugs and names in C++
```

- **C++:** clang-format with `horus_lint_common/config/.clang-format` (2-space indent,
  100 columns). Editors find it through the `.clang-format` link at the repo root.
- **Python:** ruff with `horus_lint_common/config/ruff.toml` (single quotes, 99 columns).
- **Comments are mandatory:** an `@file` header in every file, a docblock (`@brief`, every `@param`,
  `@return`) on every function, `/**< ... */` after every member; Python docstrings on modules,
  classes and public functions. `colcon test` (`horus_doxygen`) and pre-commit (ruff) fail on
  anything undocumented. There is no opt-out.
- **Docs:** a change to a node's parameters, topics or services updates that package's `README.md`.

### Comment style

```cpp
/**
 * @file limiter.hpp
 * @brief Limits how fast a value can change.
 *
 * Longer explanation here, only when the design needs it (model, threads, safety).
 */

/** @brief Limits how fast a value can change. */
class Limiter
{
public:
  /**
   * @brief Move towards a target without exceeding the rate.
   * @param target  Wanted value [rad].
   * @param dt      Time since the last call [s].
   * @return The limited value [rad].
   */
  double update(double target, double dt);

private:
  /* -- Config --------------------------------- */
  double max_rate_{1.0}; /**< largest rate [rad/s] */
};
```

- Members and constants have the comment at the end of the line (`/**< ... */`). Inside a function, use a
  plain `/* ... */`, and only for what the code does not say by itself.
- Write the unit of every physical quantity.
- Say what the code does now, not what it did before or what may come later.

### Names

As in ROS 2, but functions in C++ are in `camelCase`. `make tidy` checks the names in C++; those in Python are
looked at in the review.

| What | Style | Example |
|---|---|---|
| package of the core | `snake_case`, begins with `horus_` | `horus_supervisor` |
| node, folder, file of C++ or Python | `snake_case`; a file with one class has its name | `generator_server`, `device_switch.cpp` |
| class, struct, message, service, action | `PascalCase` | `SafetyController`, `SwitchDevice` |
| function in C++ | `camelCase`; one that ROS calls keeps the name that ROS gives it | `switchOff()`, `on_activate()` |
| function in Python | `snake_case` | `emergency_stop()` |
| variable, parameter | `snake_case` | `recovery_timeout` |
| private member in C++, in Python | `snake_case_`, `_snake_case` | `devices_`, `_state` |
| constant in C++ | `k` and `PascalCase` | `kPeriod` |
| constant in Python or in a message, value of an enum | `UPPER_CASE` | `MODE_RUN`, `Mode::STANDBY` |
| topic, service, action by name | `snake_case`, below `/devices`, `/sensors`, `/human` or `/horus`, or of ROS | `/human/emg` |
| joint | `<side>_<joint>_<plane>` | `right_knee_sagittal` |
| behavior, setup | `snake_case` | `walk`, `demo_sim` |
| protocol, step of a tree | `PascalCase` | `Walk`, `ExecuteBehavior` |

- A name says what is inside: `joint_monitor`, `switching_rules`, `data_storage`, and not `watch`, `power`, `store`.
- What moves a device is an actuator. It can be a motor, a valve or a stimulation channel.

### README of a package

Every package has one, with the same sections in the same order. A section that does not apply is left out.

| Section | Content |
|---|---|
| `# package_name` | what it is and why it exists, in one paragraph, for somebody who does not know HORUS |
| `## Use` | the shortest commands or code that show it working |
| `## How it works` | what a user must know to use it well: states, rules, limits |
| `## Interface` | a table each for topics, services, actions and parameters: name, type, meaning, unit, default |
| `## Extend` | how to add a plugin, a message or a device |
| `## Test` | what the tests check, and how to run them if it is not plain `colcon test` |

- Every command is copied from a terminal where it worked.
- It describes the package as it is now. Plans and history do not belong in it.
- How to install, how to contribute and the license are in the README of the repository, not in each package.

### Tests

Test behavior that can break and would matter: safety, modes, calibration, stored data, and one trial on
the simulated device from start to end. Every fixed bug gets a test. Message, description and launch packages do not
need tests of their own.

| Kind | What it checks | Where |
|---|---|---|
| lint | format, comments, package files | every package |
| unit | one class or function; no node runs | every package with code, `test/test_*.cpp` or `.py` |
| one node | a real node; the test plays everything around it | the package of the node, with `add_launch_test` |
| whole system | a setup, as a user starts it | `horus_system_tests` |
| page | the code of the page, without a browser | `horus_web` |

- Write the smallest kind that can find the fault. A whole-system test takes minutes.
- The same case runs a second time, in MuJoCo or with another setting, only when its result can be different there.
- While you work, run only the tests of what you changed: `colcon test --packages-select <pkg> --ctest-args -R <test>`.
- A test needs no hardware. What only a real device can show is in the guide of that device.

## Where things are

Every package is in the root of the repository, and has the same folders:

| Folder | What is in it |
|---|---|
| `include/<package>/` | the headers |
| `src/` | the nodes, and what they are made of. A ros2_control controller is in `src/<controller>/`. In Python this folder has the name of the package |
| `plugins/` | what HORUS loads by its name: movements, calibrations, methods, steps of a tree. One file each |
| `parameters/` | the description of the parameters of each node, for generate_parameter_library |
| `config/` | settings: of controllers, behaviors and sensors |
| `setups/`, `trees/` | the setups, and their protocols |
| `launch/`, `urdf/`, `meshes/`, `rviz/`, `mujoco/`, `test/` | what their names say |

### Something new in HORUS

| New | Where |
|---|---|
| a small movement, one file | `horus_generators/plugins/` |
| a large one, such as a pattern generator (CPG), one driven by EMG, or a learned one | a package of its own, `horus_<name>_generator`: the movement in `plugins/`, its parts in `src/` |
| control that must run in every cycle of the control loop | `horus_control/src/<name>/` |
| a calibration | `plugins/` of the package that has the data: `horus_human` or `horus_device_calibration` |
| a method for the joint angles or the pose of the body | `horus_estimators/plugins/` |
| a step of a tree | `horus_bt/plugins/action/` or `condition/` |
| a demo | `horus_bringup/setups/`, with its protocols in `trees/` |
| a simulated device or sensor | `horus_sim` |

### Something of your own

It goes into a package of your own, next to HORUS, and nothing in HORUS changes:

| New | Folder in your package | How |
|---|---|---|
| a device | `config/`, `urdf/`, `trees/`, `setups/`: `horus new` makes all of them | [horus_setup_assistant](horus_setup_assistant/README.md), [CONTRACT.md](CONTRACT.md) |
| the driver of a sensor | a package that needs nothing of HORUS | [CONTRACT.md](CONTRACT.md), section 3 |
| a behavior: a movement that exists, with other settings | `config/behaviors.yaml` | [horus_generator_server](horus_generator_server/README.md) |
| a movement | `plugins/` | [horus_generator_core](horus_generator_core/README.md) |
| a controller | `src/`, and its settings in `config/controllers.yaml` | [horus_control](horus_control/README.md) |
| a calibration | `plugins/` | [horus_calibration_core](horus_calibration_core/README.md) |
| a protocol | `trees/` | [horus_bt](horus_bt/README.md) |
| a step of a tree | `plugins/` | [horus_bt](horus_bt/README.md) |
| a setup | `setups/` | [horus_bringup](horus_bringup/README.md) |

## A new package

Every CMake package calls `horus_package()` and has the lint block. Three do not: `horus`, which is only a list,
`horus_msgs`, which needs nothing of HORUS, and `horus_lint_common`, which `horus_common` is checked with:

```cmake
find_package(horus_common REQUIRED)
horus_package()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()
```

```xml
<test_depend>ament_lint_auto</test_depend>
<test_depend>horus_lint_common</test_depend>
```

It is added to the package table of the top-level `README.md`, and, when it is part of the core, to the `horus`
metapackage.

`horus_package()` also makes every test of the package run with the middleware of HORUS, Cyclone DDS, with the
messages kept inside the computer.

Every C++ executor in HORUS is `EventsCBGExecutor`. A C++ node is a component registered with
`horus_register_node()`; code that creates an executor itself uses `horus_common::Executor`:

```cmake
horus_register_node(my_component PLUGIN "my_pkg::MyNode" EXECUTABLE my_node)
```
