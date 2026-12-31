# horus_estimators

The estimators of HORUS. A sensing node says what one sensor means for the body: the orientation of a segment,
the activation of a muscle. An estimator puts such data together into the state of the person. Today there are
two: the joint angles of the person, and where the body is. Each one is a node with a fixed interface, and a
**method** that does the calculation. The method is a plugin that the settings name, so another one can take its
place without any other change.

## Use

The demo starts it with simulated sensors and the body of the subject:

```bash
ros2 launch horus_bringup setup.launch.py setup:=demo
```

```bash
rviz2 -d $(ros2 pkg prefix --share horus_sim)/rviz/exo.rviz
```

From another terminal, calibrate the inertial sensors while the person stands still. Before that no segment has
an orientation, so no joint is measured. The simulated person stands straight right after the start, and not after
`Home`, which bends the knees a little:

```bash
horus calibrate /human/imus pose
```

Start a protocol, and look at the joint angles of the person from another terminal while the device moves:

```bash
horus run Walk
```

```bash
ros2 topic echo --once /human/joint_states
```

In RViz the body of the subject now moves beside the device.

## How it works

| Node | Says | Methods today | To change it |
|---|---|---|---|
| `joint_angles` | the angles of the joints of the person | `horus_estimators/SegmentDifference` | `method.type` |
| `body_pose` | where the body is: the pose of its pelvis in another frame | `horus_estimators/NoLevel` | `method.type` |

```yaml
/human/body_pose:
  ros__parameters:
    method:
      type: horus_estimators/NoLevel    # the method
      parent_frame: exo_pelvis         # its own settings
      position: [0.0, 0.8, -0.855]
```

### The joint angles

The node `joint_angles` needs two things: the orientation of the segments, from the calibrated inertial sensors,
and the model of the body, which says which two segments a joint connects and how its three hinges turn. It gives
both to its method, and publishes what the method returns.

`SegmentDifference` takes, for each joint, the difference between the orientations of its two segments, and takes
that rotation apart into three angles, in the order of the hinges of the model: sagittal, frontal, transverse. It
is the method that the makers of inertial motion capture describe (Schepers, Giuberti and Bellusci, *Xsens MVN:
Consistent Tracking of Human Motion Using Inertial Sensing*), which follows the recommendations of the
International Society of Biomechanics.

| Rule | Why |
|---|---|
| a joint is measured only when both of its segments have a calibrated sensor | with one orientation there is no difference to take |
| and only when both were measured at the same moment, at most `method.max_difference` apart | the leg moves on in between: the difference would be an angle that the joint never had. The node warns |
| zero is the pose of the calibration of the sensors | in that pose every segment is taken to be aligned with the others |
| during the calibration of the sensors, every segment faces the same way: feet parallel, knees and pelvis forward | that calibration takes away the heading of each sensor for itself, so a foot that is turned out counts as straight from then on, and its flexion comes out partly as another angle. The person may look in any direction |
| a frontal angle is right between -90° and 90° | it is taken with an arcsine: a shoulder lifted to the side by more than a quarter turn is read wrong |
| no limit and no check is applied to an angle | the angles are given as they are calculated |

`/human/joint_states` has only the joints that are measured, each measurement once. With sensors on two topics a message can
have a part of the joints, and it is given when both segments of a joint were measured again. Everything that needs the angles
of the person reads this topic, and `horus_human_description` shows the body with it.

A sensor that measures the joint angles itself, such as a suit, writes that topic in place of this node: the setup leaves
`joint_angles` out, and maps the topic of the sensor (`remap`, see `horus_bringup`). Whoever
reads the topic does not notice the difference.

### Where the body is

The joints say how the segments stand to each other. Where the whole body is, is another question, with several
answers: the pelvis can be fixed, the feet can hold the body on a floor, another sensor can give its place. The
node `body_pose` publishes the pose of the pelvis as a transform, and its method gives that pose.

`NoLevel` estimates nothing: the pelvis is fixed in a frame of the settings, at the height at which the body
stands on a floor. That height comes from the model of the body, which has a link `human_floor` under the pelvis.
It is the right method when only the joint angles matter, or when what holds the pelvis is known, such as a device
that is fixed itself. A pose that stays is published once and kept (`/tf_static`); one that changes goes to `/tf`.

Limits:

- With `NoLevel` the pelvis does not move and does not tilt, whatever the person does.
- The model must have each joint as three hinges about the side, the front and the long axis of the body, in that
  order, as `horus_human_description` writes it. A joint of another form is left out, with a warning.
- The stamps of two sensors can be compared only on the same clock. In MuJoCo a sensor of the device has the simulated
  time, and the sensors of the person have the time of the computer: between two such segments no joint is measured.
- Near a frontal angle of a quarter turn the two other angles of a joint cannot be told apart.

## Interface

The names are given for the namespace `/human`.

### joint_angles

| Topic | Type | Meaning |
|---|---|---|
| `<source>` | `human_msgs/InertialSensorArray` | in: the calibrated inertial sensors, each given for its segment |
| `/human/robot_description` | `std_msgs/String` | in, kept: the model of the body. It is read again for each subject |
| `/human/joint_states` | `sensor_msgs/JointState` | out: the angles of the joints that are measured [rad] |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, twice per second: how many joints are measured, or an error without the model or without data for `source_timeout` |

| Parameter | Default | Meaning |
|---|---|---|
| `source` | | topic with the calibrated inertial sensors. It must be given |
| `method.type` | `horus_estimators/SegmentDifference` | the method that calculates the angles |
| `method.max_difference` | 0.1 | of `SegmentDifference`: longest time between the measurements of the two segments of a joint [s] |
| `source_timeout` | 1.0 | the sensors are silent after this time without data [s] |
| `description` | `robot_description` | topic with the model of the body |
| `prefix` | `human_` | what stands in front of the name of a segment in the name of its link |

### body_pose

| Topic | Type | Meaning |
|---|---|---|
| `/human/robot_description` | `std_msgs/String` | in, kept: the model of the body |
| `/tf_static` or `/tf` | `tf2_msgs/TFMessage` | out: the pose of `human_pelvis` in the frame that the method names |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out, twice per second: where the pelvis is and by which method, or a warning when it is not known |

| Parameter | Default | Meaning |
|---|---|---|
| `method.type` | | the method that says where the body is. It must be given |
| `method.parent_frame` | | of `NoLevel`: the frame in which the pelvis is fixed. It must be given |
| `method.position` | `[0, 0, 0]` | of `NoLevel`: in that frame, where the body stands (x, y) and the height of the floor under it (z) [m] |
| `description` | `robot_description` | topic with the model of the body |
| `prefix` | `human_` | what stands in front of the name of a segment in the name of its link |

## Extend

A new method is a class that is exported as a plugin, in a library of its own:

```cpp
class SingleLevel : public horus_estimators::BodyPoseMethod
{
  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
                 std::function<void()> changed) override;  /* settings <name>.*; subscribe to what it needs */
  void body(const urdf::Model & model, const std::string & prefix) override;      /* a new body */
  bool pose(geometry_msgs::msg::TransformStamped & transform) const override;     /* where the pelvis is */
  bool fixed() const override;                                                     /* does it stay? */
};
PLUGINLIB_EXPORT_CLASS(my_package::SingleLevel, horus_estimators::BodyPoseMethod)
```

- A method subscribes itself to the data that it needs, such as the contact of the feet, and calls `changed`
  whenever the pose is another one. The node then publishes it.
- A method for the joint angles derives from `horus_estimators::JointAnglesMethod`: it gets the joints of the
  body and the inertial sensors, and returns the angles of each joint, or nothing for a joint that it cannot
  measure.
- Export the description file for this package:
  `pluginlib_export_plugin_description_file(horus_estimators my_plugins.xml)`, and name the class as `method.type`.

## Test

- `test_joint_rotation`: what three hinges turned is found again, on both sides and whatever the frame of the sensors.
- `test_test_joint_angles.py`: the node with a body and sensors that the test plays. The angles of a pose are found; only measured
  joints are given, each once; a joint needs both of its segments, measured at the same moment.
- `test_test_body_pose.py`: the pelvis is where the settings say, and a taller body stands higher.
- `test_errors`: a step of the lifecycle that breaks off in the middle leaves nothing open.
- `test_calibration` in `horus_system_tests`: in the whole system the knee of the person follows the one of the device.
