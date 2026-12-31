/**
 * @file body_pose_node.cpp
 * @brief Implementation of BodyPoseNode.
 */

#include "horus_estimators/body_pose_node.hpp"

#include <chrono>
#include <iomanip>
#include <sstream>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_estimators
{

namespace
{

constexpr std::chrono::milliseconds kReport{500}; /**< between two reports */

}  // namespace

BodyPoseNode::BodyPoseNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("body_pose", options),
  listener_(
    std::make_shared<body_pose_node::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params()),
  loader_("horus_estimators", "horus_estimators::BodyPoseMethod")
{
}

/* -- Lifecycle --------------------------------------------------------------------------------- */

BodyPoseNode::CallbackReturn BodyPoseNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
  params_ = listener_->get_params();
  try {
    method_ = loader_.createSharedInstance(params_.method.type);
    method_->configure(node, "method", [this]() { publish(); });
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "method %s: %s", params_.method.type.c_str(), e.what());
    method_.reset();
    return CallbackReturn::FAILURE;
  }
  body_ = false;
  /* The same topics as tf2 uses. A pose that stays is published once and kept for who comes later. */
  fixed_pub_ = rclcpp::create_publisher<tf2_msgs::msg::TFMessage>(
    get_node_topics_interface(), "/tf_static", rclcpp::QoS(1).reliable().transient_local());
  moving_pub_ = rclcpp::create_publisher<tf2_msgs::msg::TFMessage>(
    get_node_topics_interface(), "/tf", rclcpp::QoS(100));
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    get_node_topics_interface(), "/diagnostics", rclcpp::QoS(10));
  description_sub_ = create_subscription<std_msgs::msg::String>(
    params_.description, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & msg) { onDescription(msg); });
  return CallbackReturn::SUCCESS;
}

BodyPoseNode::CallbackReturn BodyPoseNode::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  active_ = true;
  report_timer_ = create_wall_timer(kReport, [this]() { report(); });
  publish();
  return CallbackReturn::SUCCESS;
}

BodyPoseNode::CallbackReturn BodyPoseNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  active_ = false;
  report_timer_.reset();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

BodyPoseNode::CallbackReturn BodyPoseNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  description_sub_.reset();
  fixed_pub_.reset();
  moving_pub_.reset();
  diagnostics_pub_.reset();
  method_.reset();
  return CallbackReturn::SUCCESS;
}

BodyPoseNode::CallbackReturn BodyPoseNode::on_error(const rclcpp_lifecycle::State & state)
{
  (void)on_deactivate(state);
  return on_cleanup(state);
}

/* -- The pose ---------------------------------------------------------------------------------- */

void BodyPoseNode::onDescription(const std_msgs::msg::String & msg)
{
  urdf::Model model;
  if (!model.initString(msg.data)) {
    RCLCPP_ERROR(get_logger(), "the model of the body cannot be read: the one before is kept");
    return;
  }
  method_->body(model, params_.prefix);
  body_ = true;
  publish();
}

void BodyPoseNode::publish()
{
  geometry_msgs::msg::TransformStamped transform;
  if (!active_ || !method_ || !method_->pose(transform)) {
    message_.clear();
    return;
  }
  transform.header.stamp = now();
  transform.child_frame_id = params_.prefix + "pelvis";
  tf2_msgs::msg::TFMessage msg;
  msg.transforms.push_back(transform);
  (method_->fixed() ? fixed_pub_ : moving_pub_)->publish(msg);

  const auto & place = transform.transform.translation;
  std::ostringstream text;
  text << std::fixed << std::setprecision(2) << "the pelvis is at " << place.x << ", " << place.y
       << ", " << place.z << " m in " << transform.header.frame_id;
  message_ = text.str();
}

void BodyPoseNode::report()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
  if (!body_) {
    status.message = "no model of the body on " + params_.description;
  } else if (message_.empty()) {
    status.message = "the place of the body is not known";
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = message_ + " (" + params_.method.type + ")";
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace horus_estimators

RCLCPP_COMPONENTS_REGISTER_NODE(horus_estimators::BodyPoseNode)
