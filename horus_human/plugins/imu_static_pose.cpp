/**
 * @file imu_static_pose.cpp
 * @brief Implementation of ImuStaticPose.
 */

#include "horus_human/plugins/imu_static_pose.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "horus_human/imu_static_pose_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.hpp"

namespace horus_human
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< not known */
const tf2::Vector3 kUp{0.0, 0.0, 1.0};                            /**< z: up */

/**
 * @brief Rotate a vector of a message.
 * @param rotation  The rotation.
 * @param vector    Changed in place. A vector that is not a number stays so.
 */
void turn(const tf2::Quaternion & rotation, geometry_msgs::msg::Vector3 & vector)
{
  const auto turned = tf2::quatRotate(rotation, tf2::Vector3(vector.x, vector.y, vector.z));
  vector.x = turned.x();
  vector.y = turned.y();
  vector.z = turned.z();
}

/**
 * @brief Write an angle for people.
 * @param angle  [rad].
 * @return For example "0.098 rad".
 */
std::string radians(double angle)
{
  std::ostringstream text;
  text << std::fixed << std::setprecision(3) << angle << " rad";
  return text.str();
}

/**
 * @brief The mean of orientations that are close: their sum. q and -q are the same orientation.
 * @param samples  Not empty.
 * @param moved    Set to the largest angle between the mean and a sample [rad].
 * @return The mean, of length one; of length zero when the samples cancel out.
 */
tf2::Quaternion mean(const std::vector<tf2::Quaternion> & samples, double & moved)
{
  tf2::Quaternion sum(0.0, 0.0, 0.0, 0.0);
  for (const auto & sample : samples) {
    sum += sample * (sample.dot(samples.front()) < 0.0 ? -1.0 : 1.0);
  }
  moved = 0.0;
  if (sum.length2() <= 0.0) {
    return sum;
  }
  sum.normalize();
  for (const auto & sample : samples) {
    moved = std::max<double>(moved, sum.angleShortestPath(sample.normalized()));
  }
  return sum;
}

/**
 * @brief The mean direction of vectors.
 * @param samples  Not empty.
 * @param moved    Set to the largest angle between the mean and a sample [rad].
 * @return The mean, of length one; of length zero when there is none.
 */
tf2::Vector3 mean(const std::vector<tf2::Vector3> & samples, double & moved)
{
  tf2::Vector3 sum(0.0, 0.0, 0.0);
  for (const auto & sample : samples) {
    sum += sample;
  }
  moved = 0.0;
  if (sum.length2() <= 0.0) {
    return sum;
  }
  sum.normalize();
  for (const auto & sample : samples) {
    moved = std::max<double>(moved, sum.angle(sample));
  }
  return sum;
}

}  // namespace

ImuStaticPose::ImuStaticPose(std::shared_ptr<tf2::BufferCore> frames) : frames_(std::move(frames))
{
}

void ImuStaticPose::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  const auto params = imu_static_pose::ParamListener(node, name).get_params();
  still_ = params.still;
  max_correction_ = params.max_correction;
  common_heading_ = params.common_heading;
  prefix_ = params.prefix;
  if (!frames_) {
    auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    /* no thread of its own: the executor of the node takes the frames */
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer, node, false);
    frames_ = buffer;
  }
}

void ImuStaticPose::begin(const std::string & unit)
{
  collected_[unit] = Collected{};
}

void ImuStaticPose::add(const std::string & unit, const human_msgs::msg::InertialSensor & sample)
{
  auto & collected = collected_[unit];
  collected.frame = sample.header.frame_id;
  const auto & q = sample.orientation;
  if (std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w)) {
    collected.orientations.emplace_back(q.x, q.y, q.z, q.w);
  }
  const auto & a = sample.linear_acceleration;
  if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)) {
    collected.accelerations.emplace_back(a.x, a.y, a.z);
  }
}

horus_calibration_core::Result ImuStaticPose::finish(const std::string & unit)
{
  horus_calibration_core::Result result;
  const auto found = collected_.find(unit);
  if (
    found == collected_.end() ||
    (found->second.orientations.empty() && found->second.accelerations.empty())) {
    result.summary = "the sensor gives neither orientation nor acceleration";
    return result;
  }
  const auto & collected = found->second;
  if (
    !collected.orientations.empty() &&
    collected.orientations.size() < collected.accelerations.size() / 2) {
    result.summary = "the sensor gave an orientation in only " +
                     std::to_string(collected.orientations.size()) + " of " +
                     std::to_string(collected.accelerations.size()) + " samples";
    return result;
  }

  /* -- The strapping, as the body model has it ------------------------------------------------- */
  const std::string & frame = collected.frame;
  if (frame.empty()) {
    result.summary = "the sensor names no frame: its driver must give it in header.frame_id";
    return result;
  }
  const std::string segment = prefix_ + unit;
  std::string parent;
  if (!frames_ || !frames_->_getParent(frame, tf2::TimePointZero, parent)) {
    result.summary = "the strapping of '" + frame +
                     "' is not written: add it to `sensors` of the body model, on " + unit;
    return result;
  }
  if (parent != segment) {
    result.summary =
      "the body model has '" + frame + "' on '" + parent + "', its driver says " + unit;
    return result;
  }
  tf2::Quaternion mount;
  try {
    const auto rotation =
      frames_->lookupTransform(parent, frame, tf2::TimePointZero).transform.rotation;
    mount = tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w).normalized();
  } catch (const tf2::TransformException & error) {
    result.summary = "the strapping of '" + frame + "' cannot be read: " + error.what();
    return result;
  }

  /* -- Up, as the sensor sees it in the pose ---------------------------------------------------- */
  double moved = 0.0;
  tf2::Quaternion pose;
  tf2::Vector3 up;
  const bool oriented = !collected.orientations.empty();
  if (oriented) {
    pose = mean(collected.orientations, moved);
    if (pose.length2() <= 0.0) {
      result.summary = "the orientations of the sensor are not valid";
      return result;
    }
    up = tf2::quatRotate(pose.inverse(), kUp);
  } else {
    up = mean(collected.accelerations, moved);
    if (up.length2() <= 0.0) {
      result.summary = "the accelerations of the sensor are not valid";
      return result;
    }
  }
  if (moved > still_) {
    result.summary = "the sensor moved by " + radians(moved) + " while it had to be still";
    return result;
  }

  /* -- The correction: the least turn that makes up of the sensor the z of the segment ----------- */
  const tf2::Vector3 seen = tf2::quatRotate(mount, up).normalized();
  const tf2::Quaternion correction = tf2::shortestArcQuat(seen, kUp);
  const double corrected = correction.getAngleShortestPath();
  if (corrected > max_correction_) {
    result.summary = "the strapping of '" + frame + "' is " + radians(corrected) +
                     " off the written one, more than " + radians(max_correction_) +
                     ": check its line in the body model, and that the person stood upright";
    return result;
  }
  const tf2::Quaternion sensor_in_segment = (correction * mount).normalized();
  double heading = kNaN;
  if (oriented) {
    /* the segment in the pose: z up, so only a turn about z is left */
    const tf2::Quaternion facing = pose * sensor_in_segment.inverse();
    heading = 2.0 * std::atan2(facing.z(), facing.w());
  }

  result.ok = true;
  for (const double value :
       {sensor_in_segment.x(), sensor_in_segment.y(), sensor_in_segment.z(),
        sensor_in_segment.w()}) {
    result.data["sensor_in_segment"].push_back(value);
  }
  result.data["heading"].push_back(heading);
  result.summary = "aligned: the strapping corrected by " + radians(corrected) + ", it moved by " +
                   radians(moved) + (oriented ? "" : "; no orientation, only the vectors");
  return result;
}

bool ImuStaticPose::load(const std::string & unit, const YAML::Node & data)
{
  std::vector<double> values;
  std::vector<double> heading;
  try {
    values = data["sensor_in_segment"].as<std::vector<double>>();
    heading = data["heading"].as<std::vector<double>>();
  } catch (const YAML::Exception &) {
    return false;
  }
  if (values.size() != 4 || heading.size() != 1) {
    return false;
  }
  tf2::Quaternion rotation(values[0], values[1], values[2], values[3]);
  if (!std::isfinite(rotation.length2()) || std::fabs(rotation.length2() - 1.0) > 1e-3) {
    return false;
  }
  aligned_[unit] = Alignment{rotation.normalized(), heading[0]};
  return true;
}

bool ImuStaticPose::untilRestart(const YAML::Node & data) const
{
  const auto heading = data["heading"].as<std::vector<double>>(std::vector<double>{});
  return !common_heading_ && !heading.empty() && std::isfinite(heading.front());
}

bool ImuStaticPose::apply(const std::string & unit, human_msgs::msg::InertialSensor & sample) const
{
  const auto found = aligned_.find(unit);
  if (found == aligned_.end()) {
    return false;
  }
  const auto & [sensor_in_segment, heading] = found->second;
  auto & q = sample.orientation;
  if (std::isfinite(heading)) {
    /* the segment in a frame that faces where the person faced in the pose */
    const tf2::Quaternion segment = tf2::Quaternion(kUp, -heading) *
                                    tf2::Quaternion(q.x, q.y, q.z, q.w) *
                                    sensor_in_segment.inverse();
    q.x = segment.x();
    q.y = segment.y();
    q.z = segment.z();
    q.w = segment.w();
  } else {
    q.x = q.y = q.z = q.w =
      kNaN; /* without a heading the orientation of the segment is not known */
  }
  turn(sensor_in_segment, sample.angular_velocity);
  turn(sensor_in_segment, sample.linear_acceleration);
  turn(sensor_in_segment, sample.magnetic_field);
  sample.header.frame_id = prefix_ + unit;
  return true;
}

}  // namespace horus_human

PLUGINLIB_EXPORT_CLASS(horus_human::ImuStaticPose, horus_human::InertialCalibration)
