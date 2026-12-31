# horus_human_description

The body of the person as a model. HORUS knows the device from its robot description; this package gives the
same for the person who wears it: 23 segments and 22 joints, with the lengths and the masses of one subject. The
body is scaled from the measurements of the subject, and what was not measured comes from a table of proportions.
It is used to show the person, and by everything that needs to know where a joint of the body is.

## Use

Print the body of a person of 1.80 m and 80 kg as a robot description:

```bash
ros2 run horus_human_description body --height 1.80 --mass 80
```

The demo starts the node that keeps the body of the selected subject:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

```bash
rviz2 -d $(ros2 pkg prefix --share horus_sim)/rviz/exo.rviz
```

Select a subject, with what was measured [m, kg] and how far a joint goes [degrees]:

```bash
horus subject S01 --create --measure height=1.80 --measure mass=80 --limit right_knee_sagittal=0:95
```

```bash
horus subject --limits
```

The body in RViz follows at once. The same can be written in the file of the subject, on the screen `Subjects` of the page, and
from Python (`horus.measure`, `horus.limit`).

## How it works

### The file of a subject

```
<data_root>/subjects/<subject>/subject.yaml
```

```yaml
proportions: male       # table for what is not measured: male, female, or the path of a file

anthropometrics:
  mass: 80.0            # [kg]
  height: 1.80          # [m]
  hip_height: 0.0       # 0 means not measured
  ...

joint_limits:           # how far the joints of this subject go [degrees]; each side can be left out
  right_knee_sagittal: {min: 0, max: 95}

uses:                   # what is made for this subject, by the names in the setup (see horus_launcher)
  insoles: config/insoles_42.yaml     # the settings file of a sensor
  my_exo: {thigh_length: 0.42}        # the arguments of a device
```

The measurements are those of `human_msgs/Anthropometrics`. The node makes the file when a subject is selected for
the first time, with nothing measured, and reads it again whenever it changes. The part `uses` counts at the next start of the
setup.

### How far the joints go

The safety controller of a device keeps every joint within what the subject takes (see
[horus_device_calibration](../horus_device_calibration/README.md)). That is `joint_limits` of the subject, and for a
side that is not given the one of the table: the mean range of healthy adults when somebody else moves the joint.

| Joint | Least | Most |
|---|---|---|
| hip, sagittal | -17.4° | 130.4° |
| knee, sagittal | -1.0° | 137.7° |
| ankle, sagittal | -54.6° | 12.7° |
| shoulder, sagittal | | 168.8° |
| elbow, sagittal | -0.8° | 144.6° |
| elbow, transverse | -85.0° | 76.9° |

These are the values of `male`. They are from: Soucie, J. M. et al. (2011). Range of motion measurements: reference values and a
database for comparison studies. *Haemophilia*, 17(3), 500-507,
[doi:10.1111/j.1365-2516.2010.02399.x](https://doi.org/10.1111/j.1365-2516.2010.02399.x).

- **Half of all people go less far, and a patient may go much less far.** Type or measure the limits of a patient.
- The ankle was measured without weight on it. Standing up or sitting down bends it further.
- A joint that is not in the table has no limit from it, and a table of your own without `joint_limits` gives none.
- When the file of a subject cannot be read, no limit is known, and the device does not start.

### Scaling

With only the height and the mass the body is already complete. Every other measurement replaces an
estimate:

| Measurement | Gives |
|---|---|
| `ankle_height`, `knee_height`, `hip_height` | the lower leg and the upper leg, as the differences between them |
| `shoulder_height` | the height of the shoulder joints: the trunk below them is stretched to fit |
| `height` | the top of the head: the trunk and the head fill what is left above the hips |
| `hip_width`, `shoulder_width` | the distance between the hip joints, and between the shoulder joints |
| `elbow_span`, `wrist_span`, `arm_span` | the upper arm, the forearm and the hand |
| `foot_length` | the foot, from the heel to the tip of the toes |
| `sole_thickness` | lifts the whole body: it stands in its shoes |
| `foot_width` | nothing in the model: it is only kept |
| `mass` | the mass of each segment, as its share of the body |

- The legs are built up from the floor. The parts of the spine are never measured one by one: they keep the
  proportions of the table, and are stretched to fit between the hips, the shoulders and the top of the head.
- A measurement is taken on the skin, and a joint is inside the body. The table says how one gives the other, for
  example that the hip joints are 0.66 of the hip width apart. Those factors are assumptions.
- Measurements that cannot be those of a body, such as a knee above the hip, are refused with the reason.

The method is a class, `Proportional`, and can be replaced: see Extend.

### The tables of proportions, and their sources

[male.yaml](config/proportions/male.yaml) and [female.yaml](config/proportions/female.yaml) have two kinds of
numbers:

- **Mass, center of mass and radii of gyration** of each segment, as shares of the body mass and of the length of
  the segment. They are from: de Leva, P. (1996). Adjustments to Zatsiorsky-Seluyanov's segment inertia
  parameters. *Journal of Biomechanics*, 29(9), 1223-1230, table 4.
- **Where the joints are**, as shares of the body height. They are based on the 23-segment body model of
  [Xsens MVN](https://blog.xsens.com/hubfs/Downloads/Whitepapers/MVN_Whitepaper.pdf): the joint positions were read
  from the skeleton of its [free puppet model](https://www.xsens.com/entertainment/free-xsens-motion-capture-animation-assets).
  The same shares are used for men and women. Xsens did not publish the proportions or how it scales the model,
  so these shares are a reading of one model, not its method.

That source has fewer segments than this model. Where one of its segments covers several of these, its mass is
divided: the middle trunk between L5 and L3 and the upper trunk between T12 and T8, by their lengths; a fifth of
the head with the neck is taken as the neck; a tenth of the foot as the toes. Every such value is marked `assumed`
in the file.

The numbers are from young adults. Other studies found large errors of such tables for older and heavier people,
so use a table of your own when you have one.

### The model

Each segment is a link, named `human_<segment>` with the names of `human_msgs/Segment`. A joint of the body is
three hinges, one for each plane, in this order from the parent to the child:

| Plane | Name | Positive, the same on both sides |
|---|---|---|
| sagittal | `<joint>_sagittal` | flexion; at the ankle and the toes, toes up; for the trunk, bending forward |
| frontal | `<joint>_frontal` | abduction, away from the middle; for the trunk, bending to the right |
| transverse | `<joint>_transverse` | internal rotation; for the trunk, turning to the left |

The joints are `hip`, `knee`, `ankle`, `toe`, `clavicle`, `shoulder`, `elbow` and `wrist` with `right_` or `left_`
in front, and `l5_s1`, `l4_l3`, `l1_t12`, `t9_t8`, `t1_c7` and `c1_head` along the spine. Zero is standing upright
with the arms down. Every segment then has the axes of the body: x to the front, y to the left, z up.

A segment is drawn with a simple shape, unless a look is given: a round bar for a limb, a ball for the head, a
block for each part of the trunk, for a hand and for a foot. The lengths are those of the body. The widths are shares of those lengths,
chosen so that it looks like a person: they are not measurements, and nothing is calculated from them. The
inertia of a segment has no products: the axes of the body are taken as its main axes.

### The sensors on the body

An inertial sensor worn on the body is a link too, fixed on its segment and named by the frame that its driver
gives, e.g. `imus_right_upper_leg`. Its line in the settings says how it is strapped: the segment, and how its axes
are turned on it (`rpy`, as in a URDF), and where it is (`xyz`, which nothing uses yet). The calibration of the
sensors (`ImuStaticPose` of `horus_human`) reads it from the frames, and corrects its tilt with gravity, so it is
written as the sensor is meant to sit, not measured. Usual places, with the axes of a sensor as x along its
housing and z out of its top:

| Segment | Place | `rpy` [rad] |
|---|---|---|
| `pelvis` | flat on the sacrum: x up, z backward | `[0.0, -1.5708, 0.0]` |
| `right_upper_leg` | outside, above the knee: x up, z to the right | `[1.5708, -1.5708, 0.0]` |
| `left_upper_leg` | outside, above the knee: x up, z to the left | `[-1.5708, -1.5708, 0.0]` |
| `right_lower_leg`, `left_lower_leg` | flat on the shin: x up, z forward | `[3.1416, -1.5708, 0.0]` |
| `right_foot`, `left_foot` | on the bridge of the foot: x forward, z up | `[0.0, 0.0, 0.0]` |

```yaml
/human/model:
  ros__parameters:
    sensors: [imus_right_upper_leg]    # the frames that the drivers give
    imus_right_upper_leg: {segment: right_upper_leg, rpy: [1.5708, -1.5708, 0.0]}
```

A frame that is empty or twice, that begins with the prefix, a segment that is not one, or `rpy` or `xyz` that are
not three numbers end the node at its start, with the reason. The model is saved into each trial by the session,
so the strapping of a trial is kept with it.

### The look

A look draws the body with meshes instead of the simple shapes. It is a file:

```yaml
proportions: male          # table for what is not measured of the person of the meshes
anthropometrics:           # that person, measured like a subject
  height: 1.713
  hip_height: 0.855
meshes:                    # by kind of segment; a segment of a kind that is not here is not drawn
  upper_leg: package://my_package/meshes/upper_leg.stl
  pelvis:
    mesh: package://my_package/meshes/upper_body.stl
    origin: [0.0, 0.0, -0.060]   # where the frame of the mesh is in the segment [m]
```

- A mesh is in the axes of its segment, from its first joint, of the left side or of the middle. The right side is
  the left one mirrored.
- The body of the person of the meshes is built like the body of a subject. Each mesh is stretched along each axis
  as far as its segment is from that body to the body of the subject, so the meshes meet at the joints of the
  subject. Along an axis on which the segment hardly reaches (less than 0.01 m), it is stretched as the height.
- A mesh moves with its segment only. One mesh for the whole trunk, as in the look of `horus_sim`, does
  not bend with the spine, and is stretched as the pelvis alone: when the shoulder height or the hip width of the
  subject is measured, its head and its hips are no longer exactly where those of the subject are.

A link `human_floor` is fixed under the pelvis, where the floor is when the person stands. The model does not say
where the body is in the room: `horus_estimators` does, and reads the standing height from that link.

### The node

`human_model` follows the subject of the session and hands the description to a `robot_state_publisher`, which
publishes it and the frames of the segments.

| Situation | Body that is shown | On `/diagnostics` |
|---|---|---|
| a subject with a file | the one of the subject | OK, with the height, the mass, and how many values came from the table |
| no subject, or a subject without a folder | the one of the table | warning |
| a file that cannot be read, or cannot be a body | the one of the table | warning, with the reason |

The body moves with `/human/joint_states`, the angles that are measured, whoever writes them: `joint_angles` of
`horus_estimators`, or a sensor that measures them itself. The `robot_state_publisher` needs every joint of the body, so
the node fills in the others and gives it `joint_states_shown`:

- a joint that is not measured is at zero. When nothing is measured, the body stands;
- a joint that is lost keeps its last angle for 1 s, so that the picture does not jump with one lost message;
- 25 pictures per second are given at most.

`joint_states_shown` is for the picture only. Use `joint_states` for everything else: it has nothing that is made up.

## Interface

The names are given for the namespace `/human`.

| Topic or service | Type | Meaning |
|---|---|---|
| `/horus/session/state` | `horus_msgs/SessionState` | in: the subject, and whether a trial is recorded |
| `/horus/supervisor/state` | `horus_msgs/SupervisorState` | in: whether a device may move |
| `/human/robot_state_publisher/set_parameters` | `rcl_interfaces/SetParameters` | out: the description of the body, for the publisher |
| `/human/robot_description` | `std_msgs/String` | published by the `robot_state_publisher`: the body, and whose it is (`<horus_body subject= version=>`) |
| `/human/joint_states` | `sensor_msgs/JointState` | in: the angles of the joints that are measured [rad] |
| `/human/joint_states_shown` | `sensor_msgs/JointState` | out, for the picture: every joint of the body, zero where not measured [rad] |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, once per second: which body is shown |
| `/human/model/state` | `horus_msgs/BodyState` | out, once per second and kept: the selected subject, its measurements, how far its joints go, its table, and what of the body comes from the table |
| `/human/model/set_measurements` | `horus_msgs/SetMeasurements` | write the measurements of the selected subject into its file. Refused without a subject, while a trial is recorded or a device may move, when no body can be made of them, and when the file cannot be written: it is then not changed |
| `/human/model/set_joint_limits` | `horus_msgs/SetJointLimits` | the same for how far its joints go [rad] |

| Parameter | Default | Meaning |
|---|---|---|
| `data_root` | `~/horus_data` | folder of the subjects, the same as the one of the session |
| `proportions` | `male` | table for a subject whose file does not name one, and for no subject |
| `scaling` | `horus_human_description.scaling:Proportional` | the scaling method, as `module:Class` |
| `prefix` | `human_` | in front of the name of every link |
| `publisher` | `robot_state_publisher` | the node that gets the description |
| `look` | empty: simple shapes | file of a look: the body is drawn with meshes (see The look) |
| `sensors` | none | frames of the inertial sensors on the body, each with its own line (see The sensors on the body). Without sensors it is left out: a list cannot be empty in a file |
| `<frame>.segment` | | the segment that the sensor is strapped on |
| `<frame>.rpy` | `[0.0, 0.0, 0.0]` | how the axes of the sensor are turned on the segment [rad] |
| `<frame>.xyz` | `[0.0, 0.0, 0.0]` | where the sensor is on the segment [m] |

`body` takes `--height`, `--mass`, `--proportions`, `--prefix`, `--look`, or `--subject` with the folder of a
subject.

## Extend

**Other numbers:** copy a table, change it, and name its path as `proportions` in the file of a subject or in the
settings of the node. Say in `sources` where the numbers are from.

**Another method:** write a class with one function, and name it as `scaling`:

```python
from horus_human_description.scaling import Body, Scaling

class Mine(Scaling):
    def scale(self, measurements, table):
        ...
        return Body(height, mass, pelvis_height, segments)
```

It gets the measurements of the subject and the table, and returns where each segment hangs on its parent, where
it ends, its mass, its center of mass and its inertia. The robot description is written from that by the package.

## Test

- `test_subject_file`: the file of a subject. What is written keeps the rest of it, and what cannot be is refused, with the reason.
- `test_scaling`: a body from the height and the mass alone, and from each measurement. The tables are whole.
- `test_body_model`: the description is valid, a positive angle moves each joint the way of the table above, and sensors and meshes are
  where they belong.
- `test_test_human_model.py`: the node with a `robot_state_publisher` and a session that the test plays. The body follows the
  subject, its file and the measured angles, and what may not be written is refused.
