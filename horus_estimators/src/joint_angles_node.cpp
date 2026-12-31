/**
 * @file joint_angles_node.cpp
 * @brief Implementation of JointAnglesNode.
 */

#include "horus_estimators/joint_angles_node.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"
#include "urdf/model.h"

namespace horus_estimators
{

namespace
{

constexpr std::chrono::milliseconds kReport{500}; /**< between two reports */

/**
 * @brief Whether a hinge turns about one axis of the body, and which way.
 * @param joint  The hinge.
 * @param axis   0, 1 or 2 for x, y or z.
 * @return +1 or -1 for the way it turns, or 0 when it is not a hinge about that axis.
 */
double turns(const urdf::Joint & joint, int axis)
{
  if (joint.type != urdf::Joint::REVOLUTE && joint.type != urdf::Joint::CONTINUOUS) {
    return 0.0;
  }
  const std::array<double, 3> parts{joint.axis.x, joint.axis.y, joint.axis.z};
  for (int other = 0; other < 3; ++other) {
    if (other != axis && std::fabs(parts[other]) > 1e-6) {
      return 0.0;
    }
  }
  return std::fabs(std::fabs(parts[axis]) - 1.0) < 1e-6 ? std::copysign(1.0, parts[axis]) : 0.0;
}

}  // namespace

JointAnglesNode::JointAnglesNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("joint_angles", options),
  listener_(std::make_shared<joint_angles_node::ParamListener>(
    get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params()),
  loader_("horus_estimators", "horus_estimators::JointAnglesMethod")
{
}

/* -- Lifecycle --------------------------------------------------------------------------------- */

JointAnglesNode::CallbackReturn JointAnglesNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
  params_ = listener_->get_params();
  try {
    method_ = loader_.createSharedInstance(params_.method.type);
    method_->configure(node, "method");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "method %s: %s", params_.method.type.c_str(), e.what());
    method_.reset();
    return CallbackReturn::FAILURE;
  }
  joints_pub_ = create_publisher<JointState>("joint_states", rclcpp::QoS(10));
  /* Not a publisher of the lifecycle: the node reports as long as it runs. */
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    get_node_topics_interface(), "/diagnostics", rclcpp::QoS(10));
  /* The model is published once and kept, and again for each subject. */
  description_sub_ = create_subscription<std_msgs::msg::String>(
    params_.description, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::String & msg) { onDescription(msg); });
  return CallbackReturn::SUCCESS;
}

JointAnglesNode::CallbackReturn JointAnglesNode::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  heard_at_ = {};
  inertial_sub_ = create_subscription<InertialSensorArray>(
    params_.source, rclcpp::SensorDataQoS(),
    [this](const InertialSensorArray & msg) { onInertial(msg); });
  report_timer_ = create_wall_timer(kReport, [this]() { report(); });
  return CallbackReturn::SUCCESS;
}

JointAnglesNode::CallbackReturn JointAnglesNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  inertial_sub_.reset();
  report_timer_.reset();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

JointAnglesNode::CallbackReturn JointAnglesNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  description_sub_.reset();
  joints_pub_.reset();
  diagnostics_pub_.reset();
  joints_.clear();
  given_.clear();
  method_.reset();
  return CallbackReturn::SUCCESS;
}

JointAnglesNode::CallbackReturn JointAnglesNode::on_error(const rclcpp_lifecycle::State & state)
{
  (void)on_deactivate(state);
  return on_cleanup(state);
}

/* -- The model --------------------------------------------------------------------------------- */

void JointAnglesNode::onDescription(const std_msgs::msg::String & msg)
{
  urdf::Model model;
  if (!model.initString(msg.data)) {
    RCLCPP_ERROR(get_logger(), "the model of the body cannot be read: the one before is kept");
    return;
  }
  const auto & prefix = params_.prefix;
  const auto segment = [&prefix](const urdf::Link & link) {
    /* A segment is a link with a mass, named with the prefix. The links between hinges have none. */
    return link.inertial && link.name.rfind(prefix, 0) == 0 ? link.name.substr(prefix.size())
                                                            : std::string();
  };
  std::vector<BodyJoint> joints;
  for (const auto & [name, link] : model.links_) {
    const std::string child = segment(*link);
    if (child.empty() || !link->parent_joint) {
      continue;
    }
    /* From the segment up to the one it hangs on: the hinges come in the order transverse,
       frontal, sagittal, about z, x and y. */
    BodyJoint joint;
    joint.child = child;
    urdf::LinkConstSharedPtr above = link;
    bool known = true;
    for (const int axis : {2, 0, 1}) {
      const auto hinge = above->parent_joint;
      const double sign = hinge ? turns(*hinge, axis) : 0.0;
      if (sign == 0.0) {
        known = false;
        break;
      }
      const std::size_t place = axis == 2 ? 2 : (axis == 0 ? 1 : 0);
      joint.hinges[place] = hinge->name;
      joint.signs[place] = sign;
      above = model.getLink(hinge->parent_link_name);
    }
    if (!known || !above || segment(*above).empty()) {
      RCLCPP_WARN(
        get_logger(), "the joint above %s is not three hinges about y, x and z: it is left out",
        name.c_str());
      continue;
    }
    joint.parent = segment(*above);
    joints.push_back(std::move(joint));
  }
  joints_ = std::move(joints);
  given_.assign(joints_.size(), Given{});
  method_->body(joints_);
  RCLCPP_INFO(get_logger(), "the model of the body has %zu joints", joints_.size());
}

/* -- The data ---------------------------------------------------------------------------------- */

void JointAnglesNode::onInertial(const InertialSensorArray & msg)
{
  heard_at_ = std::chrono::steady_clock::now();
  if (joints_.empty()) {
    return; /* without the model nobody knows which segments a joint connects */
  }
  std::unordered_map<std::string, std::int64_t> times; /* when each segment was measured [ns] */
  for (const auto & sensor : msg.sensors) {
    times.emplace(sensor.segment.name, rclcpp::Time(sensor.header.stamp).nanoseconds());
  }
  const auto angles = method_->estimate(msg);
  JointState measured;
  std::int64_t latest = 0;
  for (std::size_t joint = 0; joint < joints_.size() && joint < angles.size(); ++joint) {
    if (!angles[joint]) {
      continue;
    }
    const auto parent = times[joints_[joint].parent];
    const auto child = times[joints_[joint].child];
    auto & last = given_[joint];
    if (parent == last.parent || child == last.child) {
      continue; /* one of them is what its sensor said before: the angle is not of one moment */
    }
    last = Given{parent, child, heard_at_};
    latest = std::max({latest, parent, child});
    for (std::size_t i = 0; i < 3; ++i) {
      measured.name.push_back(joints_[joint].hinges[i]);
      measured.position.push_back((*angles[joint])[i]);
    }
  }
  if (!measured.name.empty()) {
    measured.header.stamp = rclcpp::Time(latest);
    joints_pub_->publish(measured);
  }
}

void JointAnglesNode::report()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  const std::chrono::duration<double> longest{params_.source_timeout};
  if (joints_.empty()) {
    status.message = "no model of the body on " + params_.description;
  } else if (std::chrono::steady_clock::now() - heard_at_ > longest) {
    status.message = "no data from " + params_.source;
  } else {
    const auto now = std::chrono::steady_clock::now();
    const auto measured = std::count_if(
      given_.begin(), given_.end(),
      [now, longest](const Given & last) { return now - last.at <= longest; });
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message =
      std::to_string(measured) + " of " + std::to_string(joints_.size()) + " joints measured";
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace horus_estimators

RCLCPP_COMPONENTS_REGISTER_NODE(horus_estimators::JointAnglesNode)
