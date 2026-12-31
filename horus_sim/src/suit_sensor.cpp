/**
 * @file suit_sensor.cpp
 * @brief Implementation of SuitSensor.
 */

#include "horus_sim/suit_sensor.hpp"

#include <chrono>
#include <cstddef>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_sim
{

SuitSensor::SuitSensor(const rclcpp::NodeOptions & options)
: SensorNode("suit", options),
  listener_(
    std::make_shared<suit_sensor::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
}

bool SuitSensor::connect()
{
  params_ = listener_->get_params();
  if (!params_.present) {
    return false;
  }
  joints_pub_ = create_publisher<JointState>("~/joint_states", rclcpp::QoS(10));
  return true;
}

void SuitSensor::start()
{
  robot_sub_ = create_subscription<JointState>(
    params_.joint_states, rclcpp::QoS(1).best_effort(), [this](const JointState & msg) {
      for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
        angles_[msg.name[i]] = msg.position[i];
      }
    });
  timer_ =
    create_wall_timer(std::chrono::duration<double>(1.0 / params_.rate), [this]() { publish(); });
}

void SuitSensor::stop()
{
  timer_.reset();
  robot_sub_.reset();
}

void SuitSensor::disconnect()
{
  joints_pub_.reset();
  angles_.clear();
}

void SuitSensor::publish()
{
  JointState msg;
  msg.header.stamp = now();
  for (const auto & [joint, angle] : angles_) {
    msg.name.push_back(joint);
    msg.position.push_back(angle);
  }
  joints_pub_->publish(msg);
  sent();
}

}  // namespace horus_sim

RCLCPP_COMPONENTS_REGISTER_NODE(horus_sim::SuitSensor)
