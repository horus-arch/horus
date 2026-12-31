/**
 * @file emg_sensor.cpp
 * @brief Implementation of EmgSensor.
 */

#include "horus_sim/emg_sensor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_sim
{

namespace
{

/**
 * @brief The muscle that a channel name such as "right_soleus" means.
 * @param name  Name of the channel.
 * @return The muscle, with its side when the name starts with it.
 */
human_msgs::msg::Muscle muscle(const std::string & name)
{
  human_msgs::msg::Muscle muscle;
  muscle.name = name;
  for (const auto & [prefix, side] :
       {std::pair<std::string, uint8_t>{"left_", human_msgs::msg::Muscle::SIDE_LEFT},
        std::pair<std::string, uint8_t>{"right_", human_msgs::msg::Muscle::SIDE_RIGHT}}) {
    if (name.rfind(prefix, 0) == 0) {
      muscle.side = side;
      muscle.name = name.substr(prefix.size());
    }
  }
  return muscle;
}

}  // namespace

EmgSensor::EmgSensor(const rclcpp::NodeOptions & options)
: SensorNode("emg", options),
  listener_(
    std::make_shared<emg_sensor::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
}

bool EmgSensor::connect()
{
  params_ = listener_->get_params();
  rclcpp::sleep_for(
    rclcpp::Duration::from_seconds(params_.connect_time).to_chrono<std::chrono::nanoseconds>());
  if (!params_.present) {
    return false;
  }
  batch_ = std::max<std::size_t>(
    1, static_cast<std::size_t>(std::lround(params_.sample_rate / params_.rate)));
  msg_ = human_msgs::msg::EmgArray();
  sample_ = 0;
  for (const auto & name : params_.muscles) {
    auto & channel = msg_.channels.emplace_back();
    channel.name = name;
    channel.muscle = muscle(name);
    channel.sample_rate = static_cast<float>(params_.sample_rate);
    channel.quality = 1.0F;
    channel.voltage.resize(batch_);
  }

  emg_pub_ = create_publisher<human_msgs::msg::EmgArray>("~/emg", rclcpp::QoS(10));
  info_pub_ = create_publisher<human_msgs::msg::EmgInfo>(
    "~/emg_info", rclcpp::QoS(1).reliable().transient_local());
  return true;
}

void EmgSensor::start()
{
  human_msgs::msg::EmgInfo info;
  info.header.stamp = now();
  info.device.name = get_name();
  info.device.manufacturer = "HORUS";
  info.device.model = "simulated EMG sensor";
  info.signal.calibrated = true; /* in volts */
  info.electrode_type = human_msgs::msg::EmgInfo::ELECTRODE_SURFACE;
  info_pub_->publish(info);

  timer_ = create_wall_timer(
    std::chrono::duration<double>(static_cast<double>(batch_) / params_.sample_rate),
    [this]() { publish(); });
}

void EmgSensor::stop()
{
  timer_.reset();
}

void EmgSensor::disconnect()
{
  emg_pub_.reset();
  info_pub_.reset();
}

void EmgSensor::publish()
{
  if (listener_->is_old(params_)) {
    params_ = listener_->get_params();
  }
  const double strength = params_.amplitude * params_.contraction;
  const double step = 2.0 * M_PI * params_.frequency / params_.sample_rate;
  /* The time of the first sample of this message. */
  const rclcpp::Time first =
    now() - rclcpp::Duration::from_seconds(static_cast<double>(batch_ - 1) / params_.sample_rate);
  msg_.header.stamp = first;
  auto & samples = msg_.channels.front().voltage;
  for (std::size_t i = 0; i < batch_; ++i) {
    samples[i] = static_cast<float>(strength * std::sin(step * static_cast<double>(sample_ + i)));
  }
  sample_ += batch_;
  for (auto & channel : msg_.channels) {
    channel.header.stamp = first;
    channel.voltage = samples; /* every muscle gives the same signal */
  }
  emg_pub_->publish(msg_);
  sent();
}

}  // namespace horus_sim

RCLCPP_COMPONENTS_REGISTER_NODE(horus_sim::EmgSensor)
