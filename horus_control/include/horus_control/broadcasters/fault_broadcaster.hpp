/**
 * @file fault_broadcaster.hpp
 * @brief Publishes the fault number of a device on /diagnostics, so that the operator reads which fault it has.
 *
 * A broadcaster: it claims state interfaces only, and ros2_control keeps it running when the driver reports a
 * fault and becomes inactive. After a lost link it is switched off with every other controller.
 */

#ifndef HORUS_CONTROL__BROADCASTERS__FAULT_BROADCASTER_HPP_
#define HORUS_CONTROL__BROADCASTERS__FAULT_BROADCASTER_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "horus_control/fault_broadcaster_parameters.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_control
{

/**
 * @brief Say how a fault number is.
 * @param name   Name of the status, e.g. /devices/exo/fault_broadcaster/device/fault.
 * @param value  The number that the driver gives: 0 for no fault, not a number when it is not known.
 * @return OK for 0, ERROR with the number otherwise, WARN when it is not known.
 */
diagnostic_msgs::msg::DiagnosticStatus faultStatus(const std::string & name, double value);

/** @brief ros2_control broadcaster of the fault numbers of a device. See the README. */
class FaultBroadcaster : public controller_interface::ControllerInterface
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
   * @brief The state interfaces of the fault numbers.
   * @return Their names.
   */
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
    const override;

  /**
   * @brief Make the publisher and its timer.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Find each interface by its name, and start to publish.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS, or FAILURE when an interface is missing.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Stop publishing.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Read the fault numbers, in the control loop.
   * @param time    Of the loop.
   * @param period  Since the last cycle.
   * @return OK.
   */
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /** @brief Publish the fault numbers on /diagnostics, outside the control loop. */
  void publish();

  fault_broadcaster::Params params_;                           /**< parameters */
  std::shared_ptr<fault_broadcaster::ParamListener> listener_; /**< reads them */

  std::vector<std::size_t> index_;          /**< of each parameter interface in state_interfaces_ */
  std::vector<std::atomic<double>> values_; /**< the last numbers, one per interface */
  std::atomic<bool> active_{false};         /**< it publishes only while active */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_; /**< /diagnostics */
  rclcpp::TimerBase::SharedPtr timer_;                                      /**< publishes */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__BROADCASTERS__FAULT_BROADCASTER_HPP_
