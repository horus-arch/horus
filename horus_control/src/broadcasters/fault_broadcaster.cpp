/**
 * @file fault_broadcaster.cpp
 * @brief Implementation of FaultBroadcaster.
 */

#include "horus_control/broadcasters/fault_broadcaster.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "pluginlib/class_list_macros.hpp"

namespace horus_control
{

namespace
{
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using diagnostic_msgs::msg::DiagnosticStatus;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< not known */
}  // namespace

DiagnosticStatus faultStatus(const std::string & name, double value)
{
  DiagnosticStatus status;
  status.name = name;
  if (!std::isfinite(value)) {
    status.level = DiagnosticStatus::WARN;
    status.message = "the fault is not known";
    return status;
  }
  if (value == 0.0) {
    status.level = DiagnosticStatus::OK;
    status.message = "no fault";
    return status;
  }
  std::ostringstream number;
  if (value == std::round(value)) {
    number << static_cast<long long>(value); /* NOLINT(runtime/int): the width of a fault number */
  } else {
    number << value;
  }
  status.level = DiagnosticStatus::ERROR;
  status.message = "fault " + number.str();
  return status;
}

FaultBroadcaster::CallbackReturn FaultBroadcaster::on_init()
{
  try {
    listener_ = std::make_shared<fault_broadcaster::ParamListener>(get_node());
    params_ = listener_->get_params();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "wrong parameters: %s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration FaultBroadcaster::command_interface_configuration() const
{
  return InterfaceConfiguration{interface_configuration_type::NONE, {}};
}

InterfaceConfiguration FaultBroadcaster::state_interface_configuration() const
{
  return InterfaceConfiguration{interface_configuration_type::INDIVIDUAL, params_.interfaces};
}

FaultBroadcaster::CallbackReturn FaultBroadcaster::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = listener_->get_params();
  values_ = std::vector<std::atomic<double>>(params_.interfaces.size());
  for (auto & value : values_) {
    value = kNaN;
  }
  const auto node = get_node();
  pub_ =
    node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  timer_ = node->create_wall_timer(
    std::chrono::duration<double>(1.0 / params_.publish_rate), [this]() { publish(); });
  return CallbackReturn::SUCCESS;
}

FaultBroadcaster::CallbackReturn FaultBroadcaster::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  /* by name: the order of the loaned interfaces is not that of the parameter */
  index_.clear();
  for (const auto & name : params_.interfaces) {
    std::size_t found = state_interfaces_.size();
    for (std::size_t i = 0; i < state_interfaces_.size(); ++i) {
      if (state_interfaces_[i].get_name() == name) {
        found = i;
      }
    }
    if (found == state_interfaces_.size()) {
      RCLCPP_ERROR(get_node()->get_logger(), "the device has no state interface %s", name.c_str());
      return CallbackReturn::FAILURE; /* not ERROR: then nothing could activate it again */
    }
    index_.push_back(found);
  }
  active_ = true;
  return CallbackReturn::SUCCESS;
}

FaultBroadcaster::CallbackReturn FaultBroadcaster::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type FaultBroadcaster::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (std::size_t i = 0; i < index_.size(); ++i) {
    values_[i] = state_interfaces_[index_[i]].get_optional().value_or(kNaN);
  }
  return controller_interface::return_type::OK;
}

void FaultBroadcaster::publish()
{
  if (!active_) {
    return; /* it says nothing: the supervisor and the page see that it is silent */
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = get_node()->now();
  const std::string node = get_node()->get_fully_qualified_name();
  for (std::size_t i = 0; i < params_.interfaces.size(); ++i) {
    msg.status.push_back(faultStatus(node + "/" + params_.interfaces[i], values_[i]));
  }
  pub_->publish(msg);
}

}  // namespace horus_control

PLUGINLIB_EXPORT_CLASS(horus_control::FaultBroadcaster, controller_interface::ControllerInterface)
