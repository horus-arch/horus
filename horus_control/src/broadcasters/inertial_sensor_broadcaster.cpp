/**
 * @file inertial_sensor_broadcaster.cpp
 * @brief Implementation of InertialSensorBroadcaster.
 */

#include "horus_control/broadcasters/inertial_sensor_broadcaster.hpp"

#include <limits>
#include <string>

#include "pluginlib/class_list_macros.hpp"

namespace horus_control
{

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< a value that is not given */
}  // namespace

using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;

InertialSensorBroadcaster::CallbackReturn InertialSensorBroadcaster::on_init()
{
  try {
    listener_ = std::make_shared<inertial_sensor_broadcaster::ParamListener>(get_node());
    params_ = listener_->get_params();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "wrong parameters: %s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration InertialSensorBroadcaster::command_interface_configuration() const
{
  return InterfaceConfiguration{interface_configuration_type::NONE, {}};
}

InterfaceConfiguration InertialSensorBroadcaster::state_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & name : params_.sensors) {
    for (const auto & interface :
         semantic_components::IMUSensor(name).get_state_interface_names()) {
      config.names.push_back(interface);
    }
  }
  return config;
}

InertialSensorBroadcaster::CallbackReturn InertialSensorBroadcaster::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = listener_->get_params();
  sensors_.clear();
  message_ = Message();
  for (const auto & name : params_.sensors) {
    sensors_.emplace_back(name);
    human_msgs::msg::InertialSensor sensor;
    sensor.header.frame_id = name;
    sensor.name = name;
    sensor.segment.name = params_.sensors_map.at(name).segment;
    sensor.magnetic_field.x = sensor.magnetic_field.y = sensor.magnetic_field.z = kNaN;
    message_.sensors.push_back(sensor);
  }
  pub_ = get_node()->create_publisher<Message>("~/inertial", rclcpp::SystemDefaultsQoS());
  realtime_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Message>>(pub_);
  return CallbackReturn::SUCCESS;
}

InertialSensorBroadcaster::CallbackReturn InertialSensorBroadcaster::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    if (!sensors_[i].assign_loaned_state_interfaces(state_interfaces_)) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "the device does not give all the values of sensor '%s'",
        params_.sensors[i].c_str());
      return CallbackReturn::FAILURE; /* not ERROR: then nothing could activate it again */
    }
  }
  return CallbackReturn::SUCCESS;
}

InertialSensorBroadcaster::CallbackReturn InertialSensorBroadcaster::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (auto & sensor : sensors_) {
    sensor.release_interfaces();
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type InertialSensorBroadcaster::update(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  message_.header.stamp = time;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    auto & sensor = message_.sensors[i];
    sensor.header.stamp = time;
    const auto q = sensors_[i].get_orientation();
    sensor.orientation.x = q[0];
    sensor.orientation.y = q[1];
    sensor.orientation.z = q[2];
    sensor.orientation.w = q[3];
    const auto w = sensors_[i].get_angular_velocity();
    sensor.angular_velocity.x = w[0];
    sensor.angular_velocity.y = w[1];
    sensor.angular_velocity.z = w[2];
    const auto a = sensors_[i].get_linear_acceleration();
    sensor.linear_acceleration.x = a[0];
    sensor.linear_acceleration.y = a[1];
    sensor.linear_acceleration.z = a[2];
  }
  realtime_pub_->try_publish(message_);
  return controller_interface::return_type::OK;
}

}  // namespace horus_control

PLUGINLIB_EXPORT_CLASS(
  horus_control::InertialSensorBroadcaster, controller_interface::ControllerInterface)
