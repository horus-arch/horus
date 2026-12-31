# horus_setup_assistant

Makes the package of a new device from its URDF. It asks what HORUS must know about the device, such as which joints have an
actuator and what they do after a stop, and writes the files that say it. It is a wizard in the console.

## Use

```bash
horus new my_exo.urdf --into ~/my_ws/src
```

Every question has an answer already, and Enter takes it. Before anything is written it lists the files, and asks. Then:

```bash
colcon build --packages-select my_exo && source install/setup.bash
```

```bash
ros2 launch horus_bringup setup.launch.py setup:=my_exo
```

```bash
horus actuators my_exo on
```

```bash
horus run Home
```

There is no driver yet, so the mock of ros2_control stands for the device. A new device starts with its actuators off,
so somebody switches them on (`power_at_start` in its setup). To change an answer, for example to add a pose
or to name the driver, run it on the package:

```bash
horus new ~/my_ws/src/my_exo
```

From a script it asks nothing, and takes the usual answer to each question. `suggest`, `Device` and `Package` of
`horus_setup_assistant.device` do the same from Python:

```bash
horus new my_exo.urdf --into ~/my_ws/src --yes
```

## How it works

| It asks | It suggests |
|---|---|
| the name of the device, and what the operator reads | the name of the robot in the URDF |
| which joints have an actuator | all that move; those of the `ros2_control` part, when the URDF has one |
| the name of each joint in HORUS, `<side>_<joint>_<plane>` | from the words in its name, such as `kneeR`, and from its axis |
| position or torque | position |
| in torque: the torque of a joint while no behavior moves it and after a stop (`on_idle`, `on_stop`, see `horus_control`): a number, or `keep` | 0: a raised leg falls |
| in torque: the stiffness and the damping of each joint | nothing: they depend on the actuator and the leg |
| the driver, and the rate of the control loop | `mock_components/GenericSystem`, 500 Hz |
| the poses: `home`, and others | `home` with every joint at zero |
| the author, the email and the license | those of git |

What it writes:

```
my_exo/
  package.xml, CMakeLists.txt
  urdf/my_exo.urdf.xacro       the model, and its ros2_control part
  urdf/my_exo_model.urdf       a copy of the model, when a joint got another name or no installed package has the file
  config/controllers.yaml      the safety controller, and in torque a PID above it
  config/behaviors.yaml        a behavior for each pose, and `manual`
  trees/my_exo.xml             a protocol for each
  setups/my_exo.yaml           what is started
  .setup_assistant.yaml        the answers, and a mark of each file
```

- **A file that you changed stays.** When the package is made again, the list says `changed by hand: it stays`, and
  `--overwrite` makes it again. So it can be used at any time, also after a lot was written by hand.
- **A new version of the URDF:** give it with the same `--into`. The names, the poses and all other answers stay.
- **It refuses what cannot work**, before a file is written: a joint without a range, a velocity or an effort in its
  `<limit>`, which the safety controller needs, or a pose out of the range.
- **It says what is probably wrong:** a joint that counts extension as positive, an axis that does not fit the plane, a
  mesh that is in no installed package. It takes x of the root link as the front and z as up.
- A pose is reached at half the velocity limit at most, from anywhere in the range.
- In torque the mock moves nothing, because it has no physics. On a real leg a joint stays below its pose by the weight
  that it carries, divided by its stiffness. When that is more than the `arrive_tolerance` of the behavior, the behavior fails with
  "did not arrive". Then the stiffness is too low, or the device needs the gravity compensation of `horus_control` above the safety
  controller, as `config/torque_control.yaml` of `horus_sim` has it.

What it does not do: a device with joints in position and in torque, one in velocity, stimulation channels, the
sensors of the person, a simulation. They are a few lines in the files that it wrote (see `horus_control` and
`horus_bringup`).

## Interface

| `horus new <source>` | Meaning |
|---|---|
| `source` | a URDF or xacro file, a package that it made, or a file with answers, as `.setup_assistant.yaml` |
| `--into` | the folder that gets the package. The default is the current one |
| `--yes` | ask nothing: what the source does not say gets the usual answer |
| `--overwrite` | make files that were changed by hand again |
| `--arg name=value` | an argument of the xacro file |

## Test

`test_new_device`: the names that joints get; a package from a URDF, read as the launcher reads it; the questions, with
wrong answers; a file changed by hand stays, and the answers stay for a new URDF; descriptions and answers that cannot work
are refused. `test_new_device` of `horus_system_tests` starts what it made, in position, and in torque with physics, and
moves it to its poses.
