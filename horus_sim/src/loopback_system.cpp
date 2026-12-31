/**
 * @file loopback_system.cpp
 * @brief Implementation of LoopbackSystem.
 */

#include "horus_sim/loopback_system.hpp"

#include <array>
#include <cmath>
#include <sstream>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace horus_sim
{

namespace
{
const char kInject[] = "device/inject_fault"; /**< command: the Fault to simulate */
const char kFault[] = "device/fault"; /**< state: the number of the fault it has, 0 for none */
constexpr int kStays =
  10; /**< added to it: the fault is still there at the first try to start again */

/**
 * @brief Whether a list of interfaces has one.
 * @param interfaces  Descriptions by name.
 * @param name        The interface.
 * @return True when it is there.
 */
template <typename Map>
bool has(const Map & interfaces, const std::string & name)
{
  return interfaces.find(name) != interfaces.end();
}

constexpr double kGravity = 9.81; /**< what an accelerometer at rest reads, upwards [m/s^2] */

/**
 * @brief The values of an inertial sensor that does not move.
 * @param rpy      Its orientation, as roll, pitch and yaw of a URDF [rad].
 * @param heading  Its orientation turned by this angle about the vertical [rad].
 * @return Each value by its interface: orientation, angular velocity and linear acceleration.
 */
std::map<std::string, double> still(const std::array<double, 3> & rpy, double heading)
{
  const double cr = std::cos(rpy[0] / 2), sr = std::sin(rpy[0] / 2);
  const double cp = std::cos(rpy[1] / 2), sp = std::sin(rpy[1] / 2);
  const double cy = std::cos((rpy[2] + heading) / 2), sy = std::sin((rpy[2] + heading) / 2);
  const double x = sr * cp * cy - cr * sp * sy, y = cr * sp * cy + sr * cp * sy;
  const double z = cr * cp * sy - sr * sp * cy, w = cr * cp * cy + sr * sp * sy;
  /* gravity in the axes of the sensor: the last row of its rotation matrix */
  return {
    {"orientation.x", x},
    {"orientation.y", y},
    {"orientation.z", z},
    {"orientation.w", w},
    {"angular_velocity.x", 0.0},
    {"angular_velocity.y", 0.0},
    {"angular_velocity.z", 0.0},
    {"linear_acceleration.x", kGravity * 2 * (x * z - w * y)},
    {"linear_acceleration.y", kGravity * 2 * (y * z + w * x)},
    {"linear_acceleration.z", kGravity * (1 - 2 * (x * x + y * y))}};
}
}  // namespace

LoopbackSystem::CallbackReturn LoopbackSystem::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  if (staying_ == Fault::LINK) {
    staying_ = Fault::NONE;
    RCLCPP_ERROR(get_logger(), "the device does not answer");
    return CallbackReturn::FAILURE;
  }
  const auto result = mock_components::GenericSystem::on_configure(previous_state);
  has_inject_ = has(gpio_command_interfaces_, kInject);
  has_fault_ = has(gpio_state_interfaces_, kFault);
  torque_bias_.clear();
  for (const auto & joint : info_.joints) {
    const auto bias = joint.parameters.find("torque_bias");
    if (bias != joint.parameters.end()) {
      torque_bias_[joint.name] = std::stod(bias->second);
    }
  }
  fixed_.clear();
  for (const auto & sensor : info_.sensors) {
    const auto bias = sensor.parameters.find("bias");
    const auto rpy = sensor.parameters.find("rpy");
    std::map<std::string, double> values;
    if (rpy != sensor.parameters.end()) {
      std::array<double, 3> angles{};
      std::istringstream(rpy->second) >> angles[0] >> angles[1] >> angles[2];
      const auto heading = sensor.parameters.find("heading");
      values = still(angles, heading != sensor.parameters.end() ? std::stod(heading->second) : 0.0);
    }
    for (const auto & value : sensor.state_interfaces) {
      if (bias != sensor.parameters.end()) {
        fixed_[sensor.name + "/" + value.name] = std::stod(bias->second);
      } else if (values.count(value.name) > 0) {
        fixed_[sensor.name + "/" + value.name] = values.at(value.name);
      }
    }
  }
  clear();
  return result;
}

LoopbackSystem::CallbackReturn LoopbackSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (staying_ == Fault::DEVICE) {
    staying_ = Fault::NONE;
    RCLCPP_ERROR(get_logger(), "the device still has its fault");
    return CallbackReturn::FAILURE;
  }
  clear();
  return CallbackReturn::SUCCESS;
}

LoopbackSystem::CallbackReturn LoopbackSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "the actuators are stopped");
  return CallbackReturn::SUCCESS;
}

LoopbackSystem::CallbackReturn LoopbackSystem::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(get_logger(), "the link is lost: the actuators are stopped and the link is closed");
  clear();
  return CallbackReturn::SUCCESS;
}

LoopbackSystem::return_type LoopbackSystem::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto result = mock_components::GenericSystem::read(time, period);
  for (const auto & [joint, bias] : torque_bias_) {
    const double commanded = get_command<double>(joint + "/effort");
    set_state(joint + "/effort", (std::isfinite(commanded) ? commanded : 0.0) + bias);
  }
  for (const auto & [value, number] : fixed_) {
    set_state(value, number);
  }
  if (fails(Fault::LINK)) {
    return return_type::ERROR;
  }
  return result;
}

LoopbackSystem::return_type LoopbackSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  const double code = has_inject_ ? get_command<double>(kInject) : 0.0;
  if (fails(Fault::DEVICE)) {
    if (has_fault_) {
      set_state(
        kFault, code); /* the device says which fault it has: here the number that made it fail */
    }
    return return_type::DEACTIVATE;
  }
  return return_type::OK;
}

bool LoopbackSystem::fails(Fault fault)
{
  if (!has_inject_) {
    return false;
  }
  const double value = get_command<double>(kInject);
  const int code = std::isfinite(value) ? static_cast<int>(value) : 0;
  if (static_cast<Fault>(code % kStays) != fault) {
    return false;
  }
  /* once: the request is taken, so that it does not fail again by itself after it was started again */
  set_command(kInject, 0.0);
  staying_ = code >= kStays ? fault : Fault::NONE;
  return true;
}

void LoopbackSystem::clear()
{
  if (has_inject_) {
    set_command(kInject, 0.0);
  }
  if (has_fault_) {
    set_state(kFault, 0.0);
  }
}

}  // namespace horus_sim

PLUGINLIB_EXPORT_CLASS(horus_sim::LoopbackSystem, hardware_interface::SystemInterface)
