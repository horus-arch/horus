# horus_calibration_core

What a calibration is in HORUS. A calibration turns data that was collected for a few seconds into a result, such
as the highest contraction of a muscle, and then corrects every sample with it. This package has the interface
that a calibration implements, the files that keep the results of each subject, and the host: the part with which every node
runs its calibrations in the same way.

## Use

A node that has calibrations owns one host, tells it the units that it sees, and passes every sample through it:

```cpp
#include "horus_calibration_core/calibration_host.hpp"

host_ = std::make_unique<horus_calibration_core::CalibrationHost<double>>(
  node, horus_calibration_core::kScalarCalibration);
host_->configure();                 /* in on_configure: reads `calibrations`, loads the plugins */

host_->unit("right_soleus");        /* when the first data of a unit arrives */
host_->add("right_soleus", value);  /* every sample: kept only while a calibration collects */
if (!host_->empty() && host_->apply("right_soleus", value)) {
  /* value is corrected: publish it */
}
```

The calibrations are listed in the settings of the node:

```yaml
calibrations: [mvc]
mvc:
  type: horus_human/EmgMvc
  duration: 3.0
  hint: contract as hard as you can
```

To see it work, follow the README of [horus_human](../horus_human/README.md).

## How it works

A **unit** is one sensor of the node: a muscle, a segment, a joint. Each unit has its own result and its own files.

| Part | Does |
|---|---|
| Calibration (a plugin) | only calculates: it takes samples, returns a result, and corrects a sample with a result |
| Host | the rest: the action, the subject, the files, and saying what is in use |
| Store | writes, finds and reads the files |

### What `~/calibrate` does

1. It collects the samples of the unit, or of all units, for the time of the goal or of the settings. With
   `<name>.until_done` it collects until somebody calls `~/finish`. It fails, for all its units, when fewer than 10 samples of
   one arrived, or none for more than `max_gap`: a sensor was lost in between.
2. It asks the calibration for the result of each unit. If one unit fails, nothing changes for any unit.
3. The results are used from then on, and saved when a subject is selected.
4. It ends when every result is applied, also by a controller that takes it. When one cannot be applied, it fails with
   the reason, and the result stays saved.

A cancel while it collects ends it without a result.

### Values that the operator types

Some values are found by hand, not collected, such as the most stimulation that the subject takes. The plugin
`horus_calibration_core/Typed` takes them. The goal of the same action carries the values, one per field, for one unit; they are
used and saved as a result is. They correct nothing: who needs them reads them on `/horus/calibrations`, or from the file.

```yaml
calibrations: [current]
current:
  type: horus_calibration_core/Typed
  fields: [threshold, maximum]
```

### Whose results are used

The subject comes from the session (`/horus/session/state`):

| Situation | What happens |
|---|---|
| a subject is selected | the newest file of each unit is loaded, or the older one that the operator chose; a unit without a file is not calibrated |
| a calibration ends with a subject | the result is saved in a new file, which is used from then on. The older files stay |
| the operator chooses an older file | it is used again, also after a restart, until the next calibration of that unit |
| a calibration ends without a subject | the result is used, and not saved |
| the subject changes | nothing of the subject before is used any more |
| the sensor starts again | a result that counts only until then goes out of use, such as the heading of an inertial sensor; the others stay |

### Files

```
<data_root>/subjects/<subject>/calibrations/<node>/<calibration>/<unit>/<time>.yaml   the result
                                                                        <time>.mcap   the messages it was made from
                                                                        in_use        the older file that was chosen
```

- The `.yaml` holds the node, the calibration, the unit, the plugin, the time and the result. A file that another plugin made is
  not loaded.
- The `.mcap` has what the node received while it collected, so that a result can be checked or calculated again. When it cannot
  be written, or there are more than 256 MB, the result counts all the same and the summary says so. Typed values have none.

### Rules

- **Nothing changes while a protocol runs,** on every node and for every device: no calibration starts, one that collects ends
  without a result, no older result is taken, and a change of the subject waits. The data of a trial must not change in its
  middle. A supervisor that is silent for a second forbids nothing, so a node also works without one.
- **The one exception is a step of the protocol itself** (`Calibrate` of [horus_bt](../horus_bt/README.md)). The
  supervisor lists it in `calibrating`, and only that one runs.
- One calibration collects at a time in a node.
- `apply()` says no when a calibration of the node has no result for the unit. With no calibration in the settings it says yes
  and changes nothing.
- The names of a unit and of a calibration name folders: letters, digits, `_` and `-`. A unit with another name is
  never calibrated, and the log says so once.

## Interface

What the host adds to its node:

| Action, service or topic | Type | Meaning |
|---|---|---|
| `~/calibrate` | `horus_msgs/Calibrate` | run a calibration, or take the values that were typed for one unit. Refused when the node is not active, another one runs, or a name is unknown |
| `~/finish` | `std_srvs/Trigger` | the calibration that collects is done: it ends now, with what it collected. Refused when none collects |
| `~/list_calibrations` | `horus_msgs/ListCalibrations` | the saved results of one unit for the subject, the newest first: when each was made, what it holds, and which one is in use |
| `~/load_calibration` | `horus_msgs/LoadCalibration` | use a saved result again |
| `/horus/calibrations` | `horus_msgs/CalibrationState` | out, at every change and once per second: the subject, and for each calibration and unit whether it has a result, its file, the typed values, and for a limit whether it is applied |
| `/horus/session/state` | `horus_msgs/SessionState` | in: the subject |
| `/horus/supervisor/state` | `horus_msgs/SupervisorState` | in: whether a protocol runs, and the calibrations that it runs |

| Parameter | Default | Meaning |
|---|---|---|
| `calibrations` | none | names of the calibrations of the node, applied in this order |
| `<name>.type` | | the plugin that calculates it |
| `<name>.duration` | 3.0 | how long it collects, when the goal does not say [s] |
| `<name>.until_done` | false | it collects until somebody calls `~/finish` |
| `<name>.hint` | "" | what the person or the operator must do while it collects, in a few words. The page shows it next to the button |
| `<name>.fields` | | of `Typed`: the names of the values that the operator types. At least one |
| `data_root` | `~/horus_data` | folder of the subjects, the same as the one of the session |
| `max_gap` | 0.5 | a calibration fails when a unit sends nothing for this time while it collects [s] |

## Extend

### A new calibration

It is a class with six functions, exported as a plugin:

```cpp
class Offset : public horus_calibration_core::ScalarCalibration
{
  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;
  void begin(const std::string & unit) override;                      /* start to collect */
  void add(const std::string & unit, const double & sample) override; /* one sample */
  horus_calibration_core::Result finish(const std::string & unit) override; /* the result, or why not */
  bool load(const std::string & unit, const YAML::Node & data) override;    /* use a result */
  bool apply(const std::string & unit, double & sample) const override;     /* correct one sample */
};
PLUGINLIB_EXPORT_CLASS(my_package::Offset, horus_calibration_core::ScalarCalibration)
```

- `finish()` does not change what `apply()` uses. Only `load()` does, also with a result that comes from a file.
- `configure()` reads the settings `<name>.*`. It is called again on the same node when the subject changes.
- `ScalarCalibration` works on one number. For another kind of sample, such as a message, derive from
  `Calibration<YourSample>` and give the host the name of that base class, as `horus_human` does.
- Put the plugins in a library of their own, not in the one of the node that asks for them, and export their description:
  `pluginlib_export_plugin_description_file(horus_calibration_core my_plugins.xml)`.

A calibration can say more about itself:

| Function | Says |
|---|---|
| `numbers()` | the names of the numbers in its result, so that a node can pass one on, such as a limit |
| `untilRestart()` | the result counts only until the sensor starts again |
| `fields()`, `type()`, `typed()` | it takes typed values: their names, the result of them, and those in use. Derive from `Typed` to check them |

### A node with calibrations

- Call every function of the host from the default callback group of the node. The host uses that group too, so nothing is locked.
- When each calibration handles other units: `unit(unit, calibration)`, and `add()` and `apply()` with the calibration first.
- `raw(topic, message)` gives a message as it arrived, for the `.mcap` file.
- When the results are applied somewhere else, such as in a controller: `listen()` gets every result that comes into use or
  goes out of it, and `unapplied()` says which are not applied yet, and why. `limits(calibration)` says that its results are
  limits of the subject.
- `started()` and `restarted()` say that a sensor started again.

## Test

`test_calibration_storage` (the files, also with a full disk), `test_raw_messages`, `test_typed`, and
`test_calibration_host` (a node, a session and an operator: when a calibration is done, what fails, and what is saved).
The nodes of `horus_human` and `horus_device_calibration` test the host with their own data.
