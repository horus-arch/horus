# horus_generator_core

What a motion generator is in HORUS. A generator answers one question, again and again: *what should the joints do
now?* It knows nothing about the device, the controllers or the protocol, so the same one works on any device.

This package has the interface of a generator, and two classes that help to write one.

## Use

```cpp
#include "horus_generator_core/joint_path.hpp"

/* from where the joint is, to 0.8 rad after 2 s */
horus_generator_core::JointPath path({2.0}, {{"right_knee_sagittal", {0.8}, {}}});
path.start({{"right_knee_sagittal", {0.1, 0.0}}});  /* position and velocity now */
auto commands = path.update(0.01);                  /* 0.01 s later */
```

## How it works

- **`Generator`** is the interface. The generator server calls `configure` once, `start` at the beginning of a
  movement and `update` at a fixed rate until `finished`.
- **`Curve`** is a smooth line through points. It never goes beyond them, so points inside the limits of a joint give
  a movement inside its limits. It can also be a cycle, whose end joins its beginning.
- **`JointPath`** is a movement of several joints through points, that starts where the joints are. A joint that already
  moves stops on the way: it goes on for at most 0.074 s times its velocity, for example 0.11 rad at 1.5 rad/s.

`Curve`, `JointPath` and the types of `joint_types.hpp` do not use ROS.

## Extend

To write a generator, make a class of `Generator` in a package of your own:

| Function | What it does |
|---|---|
| `configure` | reads the settings of the behavior, the parameters `<name>.*`, and subscribes to what the generator needs, such as `/human/...` topics |
| `start` | begins from where the joints are, so that nothing jumps |
| `update` | gives what each joint should do after `period` seconds: a position, a torque, or any other command of the device. It gets what the device measures now. What it leaves out rests, as between two behaviors |
| `finished` | true when the movement is over. Leave it out for a movement that repeats |
| `progress` | how much of the movement is done, 0 to 1, for who shows it. Without it, 0 |
| `finish` | somebody asks it to end. Return true when it ends by itself, soon, as a walk that completes its stride. Without it the server ends it at once |
| `inputs`, `check`, `set` | only for a movement that takes values while it runs: name the inputs, refuse a wrong value, and take one with the time to get there. `check` changes nothing, because the server asks it before a goal that may be refused |

A function that finds something wrong throws an exception with the reason, for people. An input that is a command of the safety
controller has its name, `<name>/<interface>`, so that a client finds its range.

Export the class with `PLUGINLIB_EXPORT_CLASS` and name it in the settings of a behavior.
[horus_generators](../horus_generators/README.md) is an example.

## Test

`test_curve`: the curves pass their points, do not overshoot and have no jumps. `test_joint_path`: the paths start where the
joints are, and a joint that moves stops soon, however long the path is.
