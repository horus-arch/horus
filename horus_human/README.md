# horus_human

The sensing nodes of HORUS. A sensor driver gives raw data and knows nothing about the person. A sensing node
turns that data into something about the person, with the calibrations of the subject. There is one node for each
kind of sensor: EMG and inertial sensors. A sensor that gives a finished result itself, such as an insole, needs none.

## Use

The demo starts both nodes with simulated sensors:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

From another terminal, select a subject and let the simulated person contract fully:

```bash
horus subject S01 --create
```

```bash
ros2 param set /sensors/emg contraction 1.0
```

The envelope of every muscle can be seen at once, calibrated or not:

```bash
ros2 topic echo --once /human/emg/envelope
```

Calibrate one muscle. It collects for 3 s:

```bash
horus calibrate /human/emg mvc --unit right_rectus_femoris
```

The result is in a file of the subject, and the raw data that it was made from is next to it (`.mcap`):

```bash
cat ~/horus_data/subjects/S01/calibrations/human/emg/mvc/right_rectus_femoris/*.yaml
```

With half the contraction, the activation of that muscle is 0.5. The other muscles are not calibrated, so they
are not in the message:

```bash
ros2 param set /sensors/emg contraction 0.5
```

```bash
ros2 topic echo --once /human/emg/muscle_activation
```

The inertial sensors are calibrated in the same way, all at once, while the person stands still:

```bash
horus calibrate /human/imus pose
```

## How it works

Every node does the same three steps: it processes the raw data, corrects it with the calibrations of the node, and
publishes the result. How a calibration is run, saved per subject and loaded again is in
[horus_calibration_core](../horus_calibration_core/README.md).
No node calibrates while a protocol runs, so the data of a trial do not change in its middle.

| Node | Raw data | Processing | Calibration that it has | Unit of a calibration | Out |
|---|---|---|---|---|---|
| `emg` | voltage of each channel | envelope | `EmgMvc`: divide by the highest contraction | a channel, by its name | envelope of every channel; activation of the calibrated muscles |
| `imus` | orientation and vectors of each sensor | none | `ImuStaticPose`: the strapping of the sensor, corrected by gravity, and its heading | the segment that the sensor is on | the calibrated sensors, given for their segments |

A unit that lacks a calibration of its node is left out of the output: a muscle without a maximum has no
activation, and a sensor that is not aligned does not say what its segment does.

### EMG

1. **Envelope.** A high-pass filter removes what is slower than `high_pass`: the offset, and the movement of the
   electrode and of its cable, which can be many times stronger than the muscle. 20 Hz with a Butterworth filter of
   second order is what De Luca et al. recommend for general use (*Filtering the surface EMG signal*, J. Biomech.
   2010, [doi:10.1016/j.jbiomech.2010.01.027](https://doi.org/10.1016/j.jbiomech.2010.01.027)). `mains` removes the
   50 or 60 Hz of the mains, only when it is set. The rest is rectified, and the root mean square of the last
   `envelope_window` is taken. It is published for every channel, with as many values as the sensor sent.
2. **Activation.** The last value of the envelope of each message is divided by the highest value that the envelope
   had while the subject contracted fully. It is marked as relative to the MVC.

The envelope is late by half of its window. `~/envelope_info` and `~/muscle_activation_info` say so, for who compares it with
another signal.

The MVC calibration fails when the highest value is below `<name>.minimum`: the subject did not contract, or the
electrode is off. The calibration that was in use then stays.

After a change of `envelope_window`, `high_pass` or `mains`, take the MVC again: a maximum that was found with other
filters is not the maximum of this envelope.

### Inertial sensors

Each sensor says in its message which segment it is on. A sensor without a segment is left out, and so is a second
sensor on a segment that already has one.

The sensors may come on several topics (`sources`), for example a suit of sensors and a sensor that a device
straps on the person. The node puts them together: each message that arrives publishes the whole body, the last
calibrated data of every segment, each with its own time. A segment goes away as soon as a message of its topic comes
without it, and one second after its topic went silent. When two topics have a sensor on the same segment, the topic that comes first in
`sources` gives it, and the other sensor is left out with a message in the log.

Each sensor names its own frame in its header, and the body model has a line for it: on which segment it is
strapped and turned how (`sensors` of `horus_human_description`, read from the frames of the body). The still pose
calibration starts from that strapping. While it collects, the person stands upright and still, so the axis z of
every segment points up, **with the feet parallel and the knees and the pelvis forward**: every segment then faces the
same way. This cannot be checked: a foot that is turned out counts as straight from then on. Gravity, as the sensor sees it, then corrects the tilt of the written strapping, for
example a strap that slipped. A turn of the strap about the vertical cannot be seen: it stays as written, and a
flexion then comes out partly as an abduction (10° off turns about a sixth of the flexion to the side). Where each
sensor faced in the pose becomes forward, so the sensors need no common heading and no magnetometer.

From then on the orientation is the one of the segment, in a frame whose x is where the person faced in the pose
and whose z points up, and the vectors are in the axes of the segment; the frame of the message becomes the one of
the segment, e.g. `human_right_upper_leg`. A sensor without orientation is aligned from its accelerometer: its
vectors are given in the axes of the segment, and its orientation stays not a number.

It fails, for that sensor, when the sensor names no frame, when the body model has no line for it (the message
names the line to add), when the line puts it on another segment, when gravity has to correct the strapping by more
than `<name>.max_correction`, when the sensor turned by more than `<name>.still`, or when it gave an orientation in
less than half of its samples. A file that has only the pose, without the strapping, is not loaded.

**When the sensors start again, the pose is taken again.** A sensor without a magnetometer chooses its heading anew at
every start. With the old pose two segments would stand turned against each other: on the simulated sensors a knee then
bent by 57° that was straight. So a result counts until the driver starts again, and one of an earlier day is not used: the
segment is not calibrated, and a protocol that `needs` the pose is refused. The node knows a new start by the publisher
of the driver, which is then another one. It goes on with the result when it starts again itself, and when the sensors were
only silent. For sensors that all find north and keep it, set `<name>.common_heading`: then the result stays. A sensor
without orientation has no heading, and its result stays too.

While two programs send on one topic, the node cannot say which start the data is from, and warns; for some seconds that
is also so after a driver was killed.

The node gives the orientation, the angular velocity, the acceleration and the magnetic field for each segment.
It does not give joint angles or positions: that is the work of an estimator (`horus_estimators`).

## Interface

The names are given for the namespace `/human`. Every node also has the action, the services and the parameters of
`horus_calibration_core`. It reports on `/diagnostics` twice per second how many units are calibrated, or an error when a
topic or one of its sensors is silent for `source_timeout`: a node that is `critical` in the supervisor then stops the
devices.

### emg

| Topic | Type | Meaning |
|---|---|---|
| `<source>` | `human_msgs/EmgArray` | in: the raw data of the sensor [V] |
| `/human/emg/envelope` | `human_msgs/EmgArray` | out: the envelope of every channel [V] |
| `/human/emg/muscle_activation` | `human_msgs/MuscleActivationArray` | out: the activation of each calibrated muscle, 1 at the MVC |
| `/human/emg/envelope_info`, `/human/emg/muscle_activation_info` | `human_msgs/EstimateInfo` | out, once: how it is calculated, and how late it is |

| Parameter | Default | Meaning |
|---|---|---|
| `source` | | topic with the raw data. It must be given |
| `envelope_window` | 0.1 | length of the window of the envelope [s] |
| `high_pass` | 20.0 | what is slower is removed [Hz]; 0 removes nothing, not even the offset |
| `mains` | 0.0 | frequency of the mains, 50 or 60, which is removed [Hz]; 0 removes nothing. A part of what the muscle gives goes with it |
| `source_timeout` | 1.0 | the sensor, or one of its electrodes, is silent after this time without data [s] |
| `<name>.minimum` | 0.00001 | of `EmgMvc`: the smallest maximum that counts as a contraction [V] |

### imus

| Topic | Type | Meaning |
|---|---|---|
| each of `<sources>` | `human_msgs/InertialSensorArray` | in: the sensors of one device at one moment |
| `/human/imus/inertial` | `human_msgs/InertialSensorArray` | out: the calibrated sensors of all the topics, with orientation and vectors given for their segments |

| Parameter | Default | Meaning |
|---|---|---|
| `sources` | | topics with the raw data. They must be given; the first one gives a segment that two have |
| `source_timeout` | 1.0 | a sensor is silent after this time without data [s], and its segment is left out |
| `<name>.still` | 0.05 | of `ImuStaticPose`: the largest turn of a sensor while it collects [rad] |
| `<name>.max_correction` | 0.6 | of `ImuStaticPose`: the largest correction of a written strapping by gravity [rad] |
| `<name>.common_heading` | `false` | of `ImuStaticPose`: the sensors have the same heading after every start, so a result stays in use |
| `<name>.prefix` | `human_` | of `ImuStaticPose`: in front of the segments in the frames of the body model |

## Extend

To use a node with another sensor, set `source` or `sources` to its topics. The sensor must publish the message of
the table above, in SI units.

A new calibration is a plugin: see `horus_calibration_core`. Its base class says which node can load it:
`horus_calibration_core::ScalarCalibration` for the envelope of the EMG node, `horus_human::InertialCalibration`
(in `calibration_types.hpp`) for the inertial one.

## Test

- **The calculations,** with known numbers: `test_envelope`, `test_emg_mvc` and `test_imu_static_pose` (a strap that slipped, any
  heading, and everything that gives no result).
- **Each node with its simulated sensor:** `test_test_emg_node.py` and `test_test_imu_node.py`. A unit is calibrated,
  saved with its raw data and loaded again; every subject has their own; a sensor that is lost, a protocol that starts
  and a cancel give no result; the node goes on when its sensor comes back; two topics give one body.
- **Both nodes:** `test_errors`, a step of the lifecycle that breaks off in the middle leaves nothing open.
