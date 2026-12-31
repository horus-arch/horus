# horus_launcher

Starts and stops a whole setup of HORUS on request. A setup is all the programs of one system: the devices, the
sensors, the supervisor, the session. With the launcher the operator chooses the setup on the page, and changes
it without a terminal. The launcher itself runs for as long as the computer is used for HORUS, next to the page.

## Use

Start HORUS without a setup (see `horus_bringup`), and look at what can be started:

```bash
ros2 launch horus_bringup horus.launch.py
```

```bash
ros2 topic echo --once /horus/launcher/state
```

Start a setup for a subject, and stop it:

```bash
ros2 service call /horus/launcher/start horus_msgs/srv/StartSetup "{setup: demo, subject: S01, create: true}"
```

```bash
ros2 service call /horus/launcher/stop std_srvs/srv/Trigger
```

The same is done on the page of the operator, in the screen `Setup`.

## How it works

**A setup is one file** that says what HORUS runs (see `horus_bringup` for what it can say). The name of the file is the
name of the setup. The launcher finds the files of the installed packages, and reads a file again when it starts it. It
checks every name in it first, so the request is refused with the reason when something is wrong, such as
`the package 'my_exo' is not installed`. Then it starts the setup as a person would in a terminal, with
`ros2 launch horus_launcher setup.launch.py`, and stops it as Ctrl-C does.

**The subject comes first.** A driver reads its settings when it starts, and some of them are made for one person: the
insoles that fit, or the length of a link. They are in `uses` of the file of the subject (see
`horus_human_description`), by the names that the setup gives to its sensors and devices:

```yaml
uses:
  insoles: config/insoles_42.yaml     # a sensor: the file that its driver gets, in place of `config` of the setup
  my_exo: {thigh_length: 0.42}        # a device: laid over the `arguments` of the setup
```

HORUS only chooses which file the driver gets, and writes nothing into it. What a subject does not name stays as the setup
says it, and a name that the setup does not have is left out and said in the log. The session refuses a subject for whom
the setup would have to start with something else (`stop it, and start it for S02`); a subject who uses the same can be
selected while it runs. Without a name the setup starts for the subject that was selected last, and with `none` for
nobody.

**What a setup runs with is kept.** `setup.launch.py` writes everything into one folder, which is there for as long as
the setup runs, and the nodes read their settings from it. The session copies it into each trial (`setup/`, see
`horus_session`):

```
<setup>.yaml            the setup, with what its base says and what the subject uses; it can be started again
used/parts.yaml         what a subject can replace: as the setup says it, and what it was started with
used/settings.yaml      the parameters of every node of HORUS
used/versions.yaml      the version of each package, and the commit it is built from
used/devices/<device>/  the settings of its controllers and its behaviors
used/sensors/<name>.yaml  the settings of its driver, from its own file
used/trees/             the protocols
```

**A key or a password of a driver** goes into the settings file of the driver, or into a file that it names. In the copy
the value of a setting is left out (`not kept`) when a word of its name is `key`, `apikey`, `token`, `password`, `secret`,
`credential` or `license`. HORUS only knows the name: a key in a setting called `code` is copied. Everything else is
written as it is, so nothing secret belongs in the setup itself. Any program on the ROS network can read a parameter of a
running node, so a driver that names a file is the safest.

**One setup at a time.** A second one is refused until the first is stopped.

| Request | Refused when |
|---|---|
| start | a setup runs, starts or stops; the name is not known; its file has a mistake; there is no such subject, or something that the subject uses is not there; a HORUS runs that this launcher did not start |
| stop | no setup runs; a device may move (the supervisor lists one in `may_move`); a trial is recorded |

So a setup is never taken away under a device that moves: stop the protocol first. When no supervisor speaks, a
stop is allowed, because then nothing can be asked.

| State | Meaning |
|---|---|
| `none` | no setup runs |
| `starting` | its programs are started, and its supervisor has not spoken yet |
| `running` | its supervisor speaks |
| `stopping` | its programs are told to end. In the demo this takes 2 to 5 s, and sometimes 15 s, when one program does not end by itself and is killed by its launch |
| `failed` | it ended without being asked to. Another one can be started |

**Stopping.** The launch of the setup is told to end, and ends its programs in its own way. Programs that are
still there after `stop_timeout` are told again, and after one and a half times that time they are killed.

**When the launcher is closed**, it ends the setup first. When the launcher is killed, the setup goes on without
it, and the next launcher finds it, says which one it is, and can stop it.

**It does not decide about motion.** That stays with the supervisor of the setup.

**With a body model** (`model` in `human`), every device gets how far the joints of the subject go, and nothing has to be written
for it: see [horus_device_calibration](../horus_device_calibration/README.md).

## Interface

| Topic or service | Type | Meaning |
|---|---|---|
| `~/state` | `horus_msgs/SetupState` | out, at every change and once per second, and kept: the setups that can be started, and the one that starts, runs, stops or failed |
| `~/start` | `horus_msgs/StartSetup` | start a setup by its name, for a subject, who is made if asked |
| `~/list_subjects` | `horus_msgs/ListSubjects` | the subjects of a setup, which does not need to run, and the one that was selected last |
| `~/stop` | `std_srvs/Trigger` | stop the setup that runs |
| `/horus/supervisor/state` | `horus_msgs/SupervisorState` | in: whether a device may move |
| `/horus/session/state` | `horus_msgs/SessionState` | in: whether a trial is recorded |

| Parameter, read at start | Default | Meaning |
|---|---|---|
| `folders` | none | more folders with setup files, next to those of the installed packages |
| `stop_timeout` | 20.0 | time that a setup has to end before its programs are told again [s] |

## Extend

A package brings its own setups with two lines in its `CMakeLists.txt`, and its files in a folder `setups`:

```cmake
install(DIRECTORY setups DESTINATION share/${PROJECT_NAME})
ament_index_register_resource(horus_setups)
```

A setup that needs more than its file can say names a launch file of its own instead of `devices`. Give it `web: false`
when that launch file would start the page too:

```yaml
title: My own way
launch: my_bringup/my_setup.launch.py    # <package>/<file in its launch folder>
arguments: {web: false}
```

HORUS does not know what such a launch file starts, so its subject is selected when it runs.

## Test

`test_setups` reads setup files: what each part gets, what a base and a subject change, what is kept of a setup that runs, and
that every mistake is refused with its reason. `test_check_running` finds a HORUS that runs already, and `test_launcher` starts, finds
again and stops a setup of simple programs. On the demo, `test_setups` of
[horus_system_tests](../horus_system_tests/README.md) does it with HORUS.
