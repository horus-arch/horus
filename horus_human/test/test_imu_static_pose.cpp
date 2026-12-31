/**
 * @file test_imu_static_pose.cpp
 * @brief The still pose calibration: a sensor whose strapping is written, a little off, and whose heading is any,
 *        gives the orientation and the vectors of its segment. A strapping that is not written, or far off, and a
 *        sensor that moved give no result.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include "horus_human/plugins/imu_static_pose.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2/buffer_core.hpp"

using horus_human::ImuStaticPose;
using human_msgs::msg::InertialSensor;

namespace
{

constexpr char kLeg[] = "right_lower_leg";        /**< the segment */
constexpr char kFrame[] = "imus_right_lower_leg"; /**< the frame of its sensor */
const tf2::Vector3 kLeft(0.0, 1.0, 0.0);          /**< the axis of flexion */
const tf2::Vector3 kUp(0.0, 0.0, 1.0);            /**< up */
/** @brief The strapping as it is written: flat on the front of the shin, x up, z forward. */
const tf2::Quaternion kWritten = [] {
  tf2::Matrix3x3 axes(
    0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0); /* columns: x, y, z of the sensor */
  tf2::Quaternion q;
  axes.getRotation(q);
  return q;
}();
constexpr double kHeading =
  2.0; /**< of the frame in which the sensor gives its orientation [rad] */

/** @brief How a sensor is really on its segment, and how it measures. */
struct Sensor
{
  tf2::Quaternion strapping = kWritten; /**< really */
  bool oriented = true;                 /**< it gives an orientation */
  std::string frame = kFrame;           /**< that it names */
};

/**
 * @brief What a sensor measures when its segment is turned about the axis to the left.
 * @param sensor  The sensor.
 * @param angle   Of the segment [rad].
 * @return The sample: the orientation of the sensor, and gravity and a turn of 2 rad/s in its axes.
 */
InertialSensor measured(const Sensor & sensor, double angle)
{
  const tf2::Quaternion segment(kLeft, angle);
  const tf2::Quaternion orientation = tf2::Quaternion(kUp, kHeading) * segment * sensor.strapping;
  const auto up = tf2::quatRotate(orientation.inverse(), tf2::Vector3(0.0, 0.0, 9.81));
  const auto rate = tf2::quatRotate(sensor.strapping.inverse(), tf2::Vector3(0.0, 2.0, 0.0));
  InertialSensor sample;
  sample.header.frame_id = sensor.frame;
  sample.orientation.x = sensor.oriented ? orientation.x() : std::nan("");
  sample.orientation.y = orientation.y();
  sample.orientation.z = orientation.z();
  sample.orientation.w = orientation.w();
  sample.linear_acceleration.x = up.x();
  sample.linear_acceleration.y = up.y();
  sample.linear_acceleration.z = up.z();
  sample.angular_velocity.x = rate.x();
  sample.angular_velocity.y = rate.y();
  sample.angular_velocity.z = rate.z();
  sample.magnetic_field.x = sample.magnetic_field.y = sample.magnetic_field.z = std::nan("");
  return sample;
}

/**
 * @brief The frames of a body model with the written strapping, and one more sensor on the other foot.
 * @return The frames.
 */
std::shared_ptr<tf2::BufferCore> frames()
{
  auto buffer = std::make_shared<tf2::BufferCore>();
  const auto add =
    [&buffer](const std::string & parent, const std::string & child, const tf2::Quaternion & q) {
      geometry_msgs::msg::TransformStamped mount;
      mount.header.frame_id = parent;
      mount.child_frame_id = child;
      mount.transform.rotation.x = q.x();
      mount.transform.rotation.y = q.y();
      mount.transform.rotation.z = q.z();
      mount.transform.rotation.w = q.w();
      buffer->setTransform(mount, "test", true);
    };
  add("human_right_upper_leg", "human_right_lower_leg", tf2::Quaternion::getIdentity());
  add("human_right_lower_leg", kFrame, kWritten);
  add("human_left_foot", "imus_left_foot", tf2::Quaternion::getIdentity());
  return buffer;
}

/**
 * @brief Calibrate with the segment still at an angle.
 * @param pose    The calibration.
 * @param sensor  The sensor.
 * @param angle   Of the segment while it collects [rad].
 * @return The result.
 */
horus_calibration_core::Result calibrated(ImuStaticPose & pose, const Sensor & sensor, double angle)
{
  pose.begin(kLeg);
  for (int i = 0; i < 50; ++i) {
    pose.add(kLeg, measured(sensor, angle));
  }
  return pose.finish(kLeg);
}

/**
 * @brief The angles of an orientation about the axes x, y and z.
 * @param sample  With the orientation.
 * @return Roll, pitch and yaw [rad].
 */
tf2::Vector3 angles(const InertialSensor & sample)
{
  const auto & q = sample.orientation;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  return {roll, pitch, yaw};
}

}  // namespace

TEST(ImuStaticPose, TheSensorGivesWhatItsSegmentDoes)
{
  ImuStaticPose pose(frames());
  Sensor sensor;
  /* the strap sits 0.2 rad tilted to the side, which gravity shows */
  sensor.strapping = tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 0.2) * kWritten;
  const auto result = calibrated(pose, sensor, 0.0);
  ASSERT_TRUE(result.ok) << result.summary;
  EXPECT_EQ(result.summary.rfind("aligned: the strapping corrected by 0.200 rad", 0), 0U)
    << result.summary;
  auto sample = measured(sensor, 0.4);
  EXPECT_FALSE(pose.apply(kLeg, sample)); /* not loaded yet */
  ASSERT_TRUE(pose.load(kLeg, result.data));
  ASSERT_TRUE(pose.apply(kLeg, sample));

  /* the segment is turned by 0.4 rad about the axis to the left, and by nothing else: the heading is gone */
  const auto turned = angles(sample);
  EXPECT_NEAR(turned.x(), 0.0, 1e-9);
  EXPECT_NEAR(turned.y(), 0.4, 1e-9);
  EXPECT_NEAR(turned.z(), 0.0, 1e-9);
  /* the turn is about that axis, and gravity is seen from the tilted segment */
  EXPECT_NEAR(sample.angular_velocity.x, 0.0, 1e-9);
  EXPECT_NEAR(sample.angular_velocity.y, 2.0, 1e-9);
  EXPECT_NEAR(sample.angular_velocity.z, 0.0, 1e-9);
  EXPECT_NEAR(sample.linear_acceleration.x, -9.81 * std::sin(0.4), 1e-9);
  EXPECT_NEAR(sample.linear_acceleration.y, 0.0, 1e-9);
  EXPECT_NEAR(sample.linear_acceleration.z, 9.81 * std::cos(0.4), 1e-9);
  EXPECT_TRUE(std::isnan(sample.magnetic_field.x)); /* what was not measured stays so */
  EXPECT_EQ(sample.header.frame_id, "human_right_lower_leg");
}

TEST(ImuStaticPose, ThePoseOfTheCalibrationIsZero)
{
  ImuStaticPose pose(frames());
  const auto result =
    calibrated(pose, Sensor{}, 0.2); /* the person stood with the leg a little bent */
  ASSERT_TRUE(result.ok) << result.summary;
  ASSERT_TRUE(pose.load(kLeg, result.data));
  auto sample = measured(Sensor{}, 0.5);
  ASSERT_TRUE(pose.apply(kLeg, sample));
  EXPECT_NEAR(angles(sample).y(), 0.3, 1e-9);
}

TEST(ImuStaticPose, AStrapTurnedAboutTheVerticalIsNotSeen)
{
  /* the limit of the method: the strap is turned by 0.2 rad about the leg, and gravity cannot show it */
  ImuStaticPose pose(frames());
  Sensor sensor;
  sensor.strapping = tf2::Quaternion(kUp, 0.2) * kWritten;
  const auto result = calibrated(pose, sensor, 0.0);
  ASSERT_TRUE(result.ok) << result.summary;
  EXPECT_EQ(result.summary.rfind("aligned: the strapping corrected by 0.000 rad", 0), 0U)
    << result.summary;
  ASSERT_TRUE(pose.load(kLeg, result.data));
  auto sample = measured(sensor, 0.4);
  ASSERT_TRUE(pose.apply(kLeg, sample));
  EXPECT_GT(
    std::fabs(angles(sample).x()), 0.05); /* a part of the flexion shows as a turn to the side */
}

TEST(ImuStaticPose, ASensorWithoutOrientationIsAlignedFromGravity)
{
  ImuStaticPose pose(frames());
  Sensor sensor;
  sensor.oriented = false;
  sensor.strapping = tf2::Quaternion(tf2::Vector3(0.0, 1.0, 0.0), 0.1) * kWritten;
  const auto result = calibrated(pose, sensor, 0.0);
  ASSERT_TRUE(result.ok) << result.summary;
  ASSERT_TRUE(pose.load(kLeg, result.data));
  auto sample = measured(sensor, 0.4);
  ASSERT_TRUE(pose.apply(kLeg, sample));
  EXPECT_TRUE(std::isnan(sample.orientation.w)); /* the orientation of the segment is not known */
  EXPECT_NEAR(sample.angular_velocity.y, 2.0, 1e-9);
  EXPECT_NEAR(sample.linear_acceleration.x, -9.81 * std::sin(0.4), 1e-9);
  EXPECT_NEAR(sample.linear_acceleration.z, 9.81 * std::cos(0.4), 1e-9);
}

TEST(ImuStaticPose, AnOrientationThatIsMostlyMissingGivesNoResult)
{
  ImuStaticPose pose(frames());
  Sensor sensor;
  pose.begin(kLeg);
  for (int i = 0; i < 50; ++i) {
    sensor.oriented = i < 5;
    pose.add(kLeg, measured(sensor, 0.0));
  }
  const auto result = pose.finish(kLeg);
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.summary.find("in only 5 of 50 samples"), std::string::npos) << result.summary;
}

TEST(ImuStaticPose, ASensorThatMovedGivesNoResult)
{
  ImuStaticPose pose(frames());
  pose.begin(kLeg);
  for (int i = 0; i < 50; ++i) {
    pose.add(kLeg, measured(Sensor{}, 0.004 * i)); /* 0.196 rad in all: 0.098 from the mean */
  }
  const auto result = pose.finish(kLeg);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.summary.rfind("the sensor moved by 0.098 rad", 0), 0U) << result.summary;
}

TEST(ImuStaticPose, AStrappingThatIsNotWrittenRightIsRefused)
{
  ImuStaticPose pose(frames());
  EXPECT_FALSE(pose.finish(kLeg).ok); /* never began */

  Sensor nameless;
  nameless.frame = "";
  EXPECT_EQ(
    calibrated(pose, nameless, 0.0).summary,
    "the sensor names no frame: its driver must give it in header.frame_id");

  Sensor unknown;
  unknown.frame = "imus_right_thigh";
  EXPECT_EQ(
    calibrated(pose, unknown, 0.0).summary,
    "the strapping of 'imus_right_thigh' is not written: add it to `sensors` of the body model, on "
    "right_lower_leg");

  Sensor elsewhere;
  elsewhere.frame = "imus_left_foot";
  EXPECT_EQ(
    calibrated(pose, elsewhere, 0.0).summary,
    "the body model has 'imus_left_foot' on 'human_left_foot', its driver says right_lower_leg");

  Sensor upside_down;
  upside_down.strapping = tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), 3.0) * kWritten;
  const auto result = calibrated(pose, upside_down, 0.0);
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.summary.find("off the written one"), std::string::npos) << result.summary;
}

TEST(ImuStaticPose, AHeadingCountsOnlyUntilTheSensorStartsAgain)
{
  ImuStaticPose pose(frames());
  EXPECT_TRUE(pose.untilRestart(calibrated(pose, Sensor{}, 0.0).data));
  Sensor sensor;
  sensor.oriented = false; /* only the strapping, which stays */
  EXPECT_FALSE(pose.untilRestart(calibrated(pose, sensor, 0.0).data));

  rclcpp::init(0, nullptr);
  const auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "with_magnetometers",
    rclcpp::NodeOptions().append_parameter_override("pose.common_heading", true));
  pose.configure(node, "pose");
  EXPECT_FALSE(pose.untilRestart(calibrated(pose, Sensor{}, 0.0).data));
  rclcpp::shutdown();
}

TEST(ImuStaticPose, AWrongResultIsRefused)
{
  ImuStaticPose pose(frames());
  YAML::Node before; /* of the calibration that came before this one */
  before["sensor_to_segment"] = std::vector<double>{0.0, 0.0, 0.0, 1.0};
  YAML::Node three;
  three["sensor_in_segment"] = std::vector<double>{0.0, 0.0, 1.0};
  three["heading"] = std::vector<double>{0.0};
  YAML::Node long_one;
  long_one["sensor_in_segment"] = std::vector<double>{0.0, 0.0, 1.0, 1.0};
  long_one["heading"] = std::vector<double>{0.0};
  YAML::Node headless;
  headless["sensor_in_segment"] = std::vector<double>{0.0, 0.0, 0.0, 1.0};
  EXPECT_FALSE(pose.load(kLeg, before));
  EXPECT_FALSE(pose.load(kLeg, three));
  EXPECT_FALSE(pose.load(kLeg, long_one));
  EXPECT_FALSE(pose.load(kLeg, headless));
  auto sample = measured(Sensor{}, 0.0);
  EXPECT_FALSE(pose.apply(kLeg, sample));
}
