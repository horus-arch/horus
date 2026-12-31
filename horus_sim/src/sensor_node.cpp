/**
 * @file sensor_node.cpp
 * @brief Implementation of SensorNode.
 */

#include "horus_sim/sensor_node.hpp"

#include <cstdio>

namespace horus_sim
{

namespace
{

constexpr std::chrono::seconds kReport{1}; /**< time between two reports */

}  // namespace

SensorNode::SensorNode(const std::string & name, const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode(name, options)
{
}

SensorNode::CallbackReturn SensorNode::on_configure(const rclcpp_lifecycle::State &)
{
  if (!connect()) {
    RCLCPP_ERROR(get_logger(), "the sensor is not there");
    disconnect();
    return CallbackReturn::FAILURE;
  }
  /* Not a publisher of the lifecycle: it is this node that reports, not its data. */
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    get_node_topics_interface(), "/diagnostics", rclcpp::QoS(10));
  return CallbackReturn::SUCCESS;
}

SensorNode::CallbackReturn SensorNode::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  sent_ = 0;
  reported_at_ = std::chrono::steady_clock::now();
  start();
  report_timer_ = create_wall_timer(kReport, [this]() { report(); });
  return CallbackReturn::SUCCESS;
}

SensorNode::CallbackReturn SensorNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  report_timer_.reset();
  stop();
  LifecycleNode::on_deactivate(state);
  return present() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

SensorNode::CallbackReturn SensorNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  disconnect();
  diagnostics_pub_.reset();
  return CallbackReturn::SUCCESS;
}

SensorNode::CallbackReturn SensorNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  close();
  return CallbackReturn::SUCCESS;
}

SensorNode::CallbackReturn SensorNode::on_error(const rclcpp_lifecycle::State &)
{
  close();
  return CallbackReturn::SUCCESS;
}

void SensorNode::close()
{
  report_timer_.reset();
  stop();
  disconnect();
  diagnostics_pub_.reset();
}

void SensorNode::report()
{
  const auto now_steady = std::chrono::steady_clock::now();
  const double seconds = std::chrono::duration<double>(now_steady - reported_at_).count();
  const double rate = seconds > 0.0 ? static_cast<double>(sent_) / seconds : 0.0;
  sent_ = 0;
  reported_at_ = now_steady;

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  status.hardware_id = "simulated";
  char text[48];
  std::snprintf(text, sizeof(text), "sending %.0f messages per second", rate);
  const bool gone = !present();
  status.message = gone ? "the sensor is gone" : text;
  status.level = rate > 0.0 && !gone ? diagnostic_msgs::msg::DiagnosticStatus::OK
                                     : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
  if (gone) {
    RCLCPP_ERROR(get_logger(), "the sensor is gone");
    deactivate(); /* returns ERROR, so on_error() disconnects: unconfigured */
  }
}

}  // namespace horus_sim
