/**
 * @file emg_sensor.hpp
 * @brief A simulated EMG sensor: every muscle gives an oscillation whose strength can be set.
 *
 * The signal is a sine, not a real EMG: its envelope is exactly known, so a calibration can be checked with a
 * number. The parameter `contraction` can be changed while the node runs, as a person would contract or relax.
 */

#ifndef HORUS_SIM__EMG_SENSOR_HPP_
#define HORUS_SIM__EMG_SENSOR_HPP_

#include <cstddef>
#include <memory>

#include "horus_sim/emg_sensor_parameters.hpp"
#include "horus_sim/sensor_node.hpp"
#include "human_msgs/msg/emg_array.hpp"
#include "human_msgs/msg/emg_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

namespace horus_sim
{

/** @brief Publishes the samples of every muscle in short messages, as a driver does. */
class EmgSensor : public SensorNode
{
public:
  /**
   * @brief Make the node, unconfigured.
   * @param options  Options of the node.
   */
  explicit EmgSensor(const rclcpp::NodeOptions & options);

private:
  /**
   * @brief Read the settings, and make the message and its publishers.
   * @return False when `present` is false.
   */
  bool connect() override;

  /** @brief Say once what the sensor is, and start to send. */
  void start() override;

  /** @brief Stop sending. */
  void stop() override;

  /** @brief Give up the publishers. */
  void disconnect() override;

  /** @brief Publish the next samples of every muscle. */
  void publish();

  /* -- Settings -------------------------------- */
  std::shared_ptr<emg_sensor::ParamListener> listener_; /**< reads them */
  emg_sensor::Params params_;                           /**< the values */
  std::size_t batch_{1};                                /**< samples of one message */

  /* -- State ----------------------------------- */
  human_msgs::msg::EmgArray msg_; /**< the message, with what never changes already in it */
  std::size_t sample_{0};         /**< index of the next sample */

  /* -- ROS ------------------------------------- */
  rclcpp_lifecycle::LifecyclePublisher<human_msgs::msg::EmgArray>::SharedPtr
    emg_pub_; /**< the samples */
  rclcpp_lifecycle::LifecyclePublisher<human_msgs::msg::EmgInfo>::SharedPtr
    info_pub_;                         /**< what the sensor is */
  rclcpp::TimerBase::SharedPtr timer_; /**< one message each time */
};

}  // namespace horus_sim

#endif  // HORUS_SIM__EMG_SENSOR_HPP_
