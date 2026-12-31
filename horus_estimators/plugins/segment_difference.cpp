/**
 * @file segment_difference.cpp
 * @brief Implementation of SegmentDifference.
 */

#include "horus_estimators/plugins/segment_difference.hpp"

#include <cmath>
#include <string>
#include <unordered_map>

#include "horus_estimators/segment_difference_parameters.hpp"
#include "joint_rotation.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

namespace horus_estimators
{

namespace
{

/** @brief What a sensor says of its segment. */
struct Measured
{
  tf2::Quaternion orientation; /**< of the segment */
  rclcpp::Time at;             /**< when it was measured */
};

}  // namespace

void SegmentDifference::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  max_difference_ = segment_difference::ParamListener(node, name).get_params().max_difference;
}

void SegmentDifference::body(const std::vector<BodyJoint> & joints)
{
  joints_ = joints;
}

std::vector<std::optional<JointAngles3>> SegmentDifference::estimate(
  const human_msgs::msg::InertialSensorArray & segments)
{
  std::unordered_map<std::string, Measured> measured;
  for (const auto & sensor : segments.sensors) {
    const auto & q = sensor.orientation;
    const tf2::Quaternion orientation(q.x, q.y, q.z, q.w);
    if (
      !sensor.segment.name.empty() && std::isfinite(orientation.length2()) &&
      orientation.length2() > 0.0) {
      measured.emplace(
        sensor.segment.name, Measured{orientation.normalized(), rclcpp::Time(sensor.header.stamp)});
    }
  }
  std::vector<std::optional<JointAngles3>> angles;
  angles.reserve(joints_.size());
  for (const auto & joint : joints_) {
    const auto parent = measured.find(joint.parent);
    const auto child = measured.find(joint.child);
    if (parent == measured.end() || child == measured.end()) {
      angles.emplace_back(std::nullopt);
      continue;
    }
    const double apart = std::fabs((child->second.at - parent->second.at).seconds());
    if (apart > max_difference_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000,
        "%s and %s were measured %.3f s apart: the joint between them is not measured",
        joint.parent.c_str(), joint.child.c_str(), apart);
      angles.emplace_back(std::nullopt);
      continue;
    }
    angles.emplace_back(
      jointAngles(parent->second.orientation, child->second.orientation, joint.signs));
  }
  return angles;
}

}  // namespace horus_estimators

PLUGINLIB_EXPORT_CLASS(horus_estimators::SegmentDifference, horus_estimators::JointAnglesMethod)
