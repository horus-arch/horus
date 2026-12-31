/**
 * @file inertial_sensor_broadcaster.hpp
 * @brief Publishes the inertial sensors of a device that are strapped on the person, as those of the person.
 *
 * A device may carry an inertial sensor on a strap of the person, for example on the shank. Its data is the
 * person's, not the device's: this broadcaster publishes it as human_msgs/InertialSensorArray, so the inertial
 * node of HORUS calibrates it as any other sensor on the body. An inertial sensor fixed on the device itself is
 * published by the stock IMU broadcaster instead, with a link in the description of the device.
 */

#ifndef HORUS_CONTROL__BROADCASTERS__INERTIAL_SENSOR_BROADCASTER_HPP_
#define HORUS_CONTROL__BROADCASTERS__INERTIAL_SENSOR_BROADCASTER_HPP_

#include <memory>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "horus_control/inertial_sensor_broadcaster_parameters.hpp"
#include "human_msgs/msg/inertial_sensor_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "semantic_components/imu_sensor.hpp"

namespace horus_control
{

/** @brief ros2_control broadcaster of the inertial sensors of a device that are on the person. See the README. */
class InertialSensorBroadcaster : public controller_interface::ControllerInterface
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn; /**< of a callback */

  /**
   * @brief Read the parameters.
   * @return SUCCESS, or ERROR when they are wrong.
   */
  CallbackReturn on_init() override;

  /**
   * @brief It commands nothing.
   * @return An empty configuration.
   */
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
    const override;

  /**
   * @brief The ten state interfaces of each sensor.
   * @return Their names.
   */
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
    const override;

  /**
   * @brief Make the publisher, and the message with the name, segment and frame of each sensor.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Find the interfaces of each sensor by name.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS, or FAILURE when one is missing.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Give the interfaces back.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Read the sensors and publish them, in the control loop. It never waits: a message that the
   *        publisher is still sending is skipped.
   * @param time    Of the loop: the time of the measurement.
   * @param period  Since the last cycle.
   * @return OK.
   */
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Message = human_msgs::msg::InertialSensorArray; /**< what it publishes */

  inertial_sensor_broadcaster::Params params_;                           /**< parameters */
  std::shared_ptr<inertial_sensor_broadcaster::ParamListener> listener_; /**< reads them */

  std::vector<semantic_components::IMUSensor> sensors_; /**< one per parameter sensor */
  Message message_;                                     /**< filled in the loop, then published */
  rclcpp::Publisher<Message>::SharedPtr pub_;           /**< ~/inertial */
  std::unique_ptr<realtime_tools::RealtimePublisher<Message>>
    realtime_pub_; /**< publishes outside the control loop */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__BROADCASTERS__INERTIAL_SENSOR_BROADCASTER_HPP_
