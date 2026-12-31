/**
 * @file loopback_system.hpp
 * @brief The driver of the simulated exoskeleton: it follows every command, and it can fail when asked to.
 *
 * It is the mock of ros2_control with the two failures of a real device added, so that HORUS can be tested
 * against them. It is also an example of what the driver of a device does when it fails (CONTRACT.md).
 */

#ifndef HORUS_SIM__LOOPBACK_SYSTEM_HPP_
#define HORUS_SIM__LOOPBACK_SYSTEM_HPP_

#include <map>
#include <string>

#include "mock_components/generic_system.hpp"

namespace horus_sim
{

/** @brief What can be wrong with the device, as the value written to `device/inject_fault`. */
enum class Fault
{
  NONE = 0,   /**< nothing */
  DEVICE = 1, /**< the device reports a fault: the link still works */
  LINK = 2    /**< the link to the device is lost */
};

/**
 * @brief The mock of ros2_control, which fails when `device/inject_fault` is written.
 *
 * A device fault makes write() return DEACTIVATE, a lost link makes read() return ERROR. Activating the driver
 * again clears both. With 10 added to the value, the fault is still there at the first try to start again, which
 * then fails.
 */
class LoopbackSystem : public mock_components::GenericSystem
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn; /**< result of a lifecycle step */
  using return_type = hardware_interface::return_type;       /**< result of a control cycle */

  /**
   * @brief Connect: a new link has no fault.
   * @param previous_state  The state before.
   * @return The result of the mock of ros2_control, FAILURE while the link is still lost.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Enable the actuators, and clear the fault.
   * @param previous_state  The state before.
   * @return SUCCESS, FAILURE while the device still has its fault.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Stop the actuators in the way of the device. Nothing real moves here.
   * @param previous_state  The state before.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Called by ros2_control after read() or write() returned ERROR: stop the actuators, close the link.
   * @param previous_state  The state before.
   * @return SUCCESS, so that the driver can be configured again.
   */
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Read the joints. The torque that a joint reports is the commanded one, or none, plus the
   *        `torque_bias` of that joint in the description: the raw value of a sensor that was not zeroed.
   *        Every value of a `<sensor>` reads the `bias` of that sensor, and an inertial sensor with `rpy` reads
   *        the values of a sensor that does not move.
   * @param time    Now.
   * @param period  Since the last cycle.
   * @return ERROR when the link is lost.
   */
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief Send the commands.
   * @param time    Now.
   * @param period  Since the last cycle.
   * @return DEACTIVATE when the device reports a fault.
   */
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /**
   * @brief Whether the test asked for this fault. A request is taken once.
   * @param fault  The fault that this cycle could have.
   * @return True when the device fails with it now.
   */
  bool fails(Fault fault);

  /** @brief Forget a request to fail. */
  void clear();

  bool has_inject_{false}; /**< the description has `device/inject_fault` */
  bool has_fault_{false};  /**< the description has `device/fault` */
  std::map<std::string, double>
    torque_bias_; /**< by joint: what its torque sensor reads too much [Nm] */
  std::map<std::string, double>
    fixed_; /**< by value of a sensor: what it reads all the time, a bias or that of a still sensor */
  Fault staying_{Fault::NONE}; /**< a fault that the next try to start again still finds */
};

}  // namespace horus_sim

#endif  // HORUS_SIM__LOOPBACK_SYSTEM_HPP_
