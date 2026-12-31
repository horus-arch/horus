/**
 * @file no_level.cpp
 * @brief Implementation of NoLevel.
 */

#include "horus_estimators/plugins/no_level.hpp"

#include "horus_estimators/no_level_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_estimators
{

void NoLevel::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
  std::function<void()>)
{
  const auto params = no_level::ParamListener(node, name).get_params();
  parent_frame_ = params.parent_frame;
  position_ = {params.position[0], params.position[1], params.position[2]};
}

void NoLevel::body(const urdf::Model & model, const std::string & prefix)
{
  /* The model says where the floor is under the standing body: a link fixed to the pelvis. */
  const auto floor = model.getLink(prefix + "floor");
  known_ = floor && floor->parent_joint && floor->parent_joint->type == urdf::Joint::FIXED;
  if (known_) {
    pelvis_height_ = -floor->parent_joint->parent_to_joint_origin_transform.position.z;
  }
}

bool NoLevel::pose(geometry_msgs::msg::TransformStamped & transform) const
{
  if (!known_) {
    return false;
  }
  transform.header.frame_id = parent_frame_;
  transform.transform.translation.x = position_[0];
  transform.transform.translation.y = position_[1];
  transform.transform.translation.z = position_[2] + pelvis_height_;
  transform.transform.rotation.x = 0.0;
  transform.transform.rotation.y = 0.0;
  transform.transform.rotation.z = 0.0;
  transform.transform.rotation.w = 1.0;
  return true;
}

}  // namespace horus_estimators

PLUGINLIB_EXPORT_CLASS(horus_estimators::NoLevel, horus_estimators::BodyPoseMethod)
