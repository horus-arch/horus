/**
 * @file gravity_compensation.cpp
 * @brief Implementation of GravityCompensation.
 */

#include "horus_control/gravity_compensation/gravity_compensation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "pluginlib/class_list_macros.hpp"

namespace horus_control
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< no command */
constexpr char kSafetyController[] = "safety_controller"; /**< the controller that it writes into */
constexpr int kWarnEvery = 2000; /**< least time between two warnings [ms] */
}  // namespace

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;

CallbackReturn GravityCompensation::on_init()
{
  try {
    listener_ = std::make_shared<gravity_compensation::ParamListener>(get_node());
    params_ = listener_->get_params();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration GravityCompensation::command_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : params_.joints) {
    config.names.push_back(std::string(kSafetyController) + "/" + joint + "/effort");
  }
  return config;
}

InterfaceConfiguration GravityCompensation::state_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : positions_) {
    config.names.push_back(joint + "/position");
  }
  return config;
}

CallbackReturn GravityCompensation::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto & g = params_.gravity;
  std::string why;
  if (!model_.load(get_robot_description(), params_.joints, {g[0], g[1], g[2]}, why)) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", why.c_str());
    return CallbackReturn::ERROR;
  }
  positions_ = model_.positions();
  q_.assign(positions_.size(), 0.0);
  weight_.assign(params_.joints.size(), 0.0);
  extra_.set(Extra{std::vector<double>(params_.joints.size(), 0.0), 0});
  seen_ = 0;
  subscription_ = get_node()->create_subscription<control_msgs::msg::MultiDOFCommand>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    [this](const control_msgs::msg::MultiDOFCommand & msg) { onReference(msg); });
  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensation::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  extra_.set([this](Extra & extra) {
    std::fill(extra.values.begin(), extra.values.end(), 0.0);
    seen_ = extra.count;
  });
  age_ = 0.0;
  for (const auto & reference : references_) {
    (void)reference->set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensation::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & command : command_interfaces_) {
    (void)command.set_value(kNaN);
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
GravityCompensation::on_export_reference_interfaces_list()
{
  references_.clear();
  for (const auto & joint : params_.joints) {
    hardware_interface::InterfaceInfo info;
    info.name = joint + "/effort";
    info.data_type = "double";
    info.initial_value = "0.0";
    references_.push_back(std::make_shared<hardware_interface::CommandInterface>(
      hardware_interface::InterfaceDescription(get_node()->get_name(), info)));
  }
  return references_;
}

void GravityCompensation::onReference(const control_msgs::msg::MultiDOFCommand & msg)
{
  auto & clock = *get_node()->get_clock();
  const auto logger = get_node()->get_logger();
  if (msg.values.size() != msg.dof_names.size()) {
    RCLCPP_WARN_THROTTLE(
      logger, clock, kWarnEvery, "a reference with %zu names and %zu values is refused",
      msg.dof_names.size(), msg.values.size());
    return;
  }
  std::vector<double> given(params_.joints.size(), kNaN);
  for (std::size_t i = 0; i < msg.dof_names.size(); ++i) {
    const auto found = std::find(params_.joints.begin(), params_.joints.end(), msg.dof_names[i]);
    if (found == params_.joints.end() || !std::isfinite(msg.values[i])) {
      RCLCPP_WARN_THROTTLE(
        logger, clock, kWarnEvery,
        "a reference is refused: %s is no joint of it, or its value is no number",
        msg.dof_names[i].c_str());
      return;
    }
    given[static_cast<std::size_t>(found - params_.joints.begin())] = msg.values[i];
  }
  const auto now = std::chrono::steady_clock::now();
  const bool old =
    std::chrono::duration<double>(now - heard_at_).count() > params_.reference_timeout;
  heard_at_ = now;
  extra_.set([&given, old](Extra & extra) {
    for (std::size_t i = 0; i < extra.values.size(); ++i) {
      if (!std::isnan(given[i])) {
        extra.values[i] = given[i];
      } else if (old) {
        extra.values[i] = 0.0;
      }
    }
    ++extra.count;
  });
}

return_type GravityCompensation::update_reference_from_subscribers(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  age_ += period.seconds();
  /* when the box is busy, the last values stay for one cycle */
  (void)extra_.try_get([this](const Extra & extra) {
    if (extra.count == seen_) {
      return;
    }
    seen_ = extra.count;
    age_ = 0.0;
    for (std::size_t i = 0; i < extra.values.size() && i < references_.size(); ++i) {
      (void)references_[i]->set_value(extra.values[i]);
    }
  });
  if (age_ > params_.reference_timeout) { /* whoever gave it has ended, or failed */
    for (const auto & reference : references_) {
      (void)reference->set_value(0.0);
    }
  }
  return return_type::OK;
}

return_type GravityCompensation::update_and_write_commands(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  bool known = true;
  for (std::size_t i = 0; i < q_.size(); ++i) {
    q_[i] =
      state_interfaces_[i].get_optional().value_or(q_[i]); /* a failed read keeps the last one */
    known = known && std::isfinite(q_[i]);
  }
  if (!known) {
    for (auto & command : command_interfaces_) {
      (void)command.set_value(
        kNaN); /* without a joint the weight is not known: no command, and a stop follows */
    }
    return return_type::OK;
  }
  if (!model_.compute(q_, weight_)) {
    return return_type::ERROR;
  }
  for (std::size_t i = 0; i < weight_.size(); ++i) {
    const double extra = references_[i]->get_optional().value_or(0.0);
    (void)command_interfaces_[i].set_value(
      params_.gain * weight_[i] + (std::isfinite(extra) ? extra : 0.0));
  }
  return return_type::OK;
}

}  // namespace horus_control

PLUGINLIB_EXPORT_CLASS(
  horus_control::GravityCompensation, controller_interface::ChainableControllerInterface)
