/**
 * @file gravity_compensation.hpp
 * @brief A controller above the safety controller that carries the weight of the device: it commands, in every
 *        cycle, the torque that holds each joint against gravity, and adds a torque that a behavior gives by name.
 *
 *     torque = gain * G(q) + extra
 *
 * G(q) comes from the masses in the description of the device (`<inertial>` of each link), whose root link stands
 * still. The extra torque arrives on `~/reference` (control_msgs/MultiDOFCommand), each value by the name of its
 * joint, or from a controller above it through its reference interfaces `<joint>/effort`. One that arrives on the
 * topic counts for 0.1 s: who gives it sends it all the time. It writes into
 * `safety_controller/<joint>/effort`, so the safety controller still decides what reaches the hardware.
 */

#ifndef HORUS_CONTROL__GRAVITY_COMPENSATION__GRAVITY_COMPENSATION_HPP_
#define HORUS_CONTROL__GRAVITY_COMPENSATION__GRAVITY_COMPENSATION_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "control_msgs/msg/multi_dof_command.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "horus_control/gravity_compensation/gravity_model.hpp"
#include "horus_control/gravity_compensation_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"

namespace horus_control
{

/** @brief ros2_control controller that carries the weight of the device. See the README. */
class GravityCompensation : public controller_interface::ChainableControllerInterface
{
public:
  /**
   * @brief Read the parameters.
   * @return SUCCESS, or ERROR when they are wrong.
   */
  controller_interface::CallbackReturn on_init() override;

  /**
   * @brief The effort of each joint, in the safety controller.
   * @return `safety_controller/<joint>/effort` for each joint.
   */
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  /**
   * @brief The position of every joint that moves in the description: the weight depends on all of them.
   * @return `<joint>/position` for each.
   */
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  /**
   * @brief Build the model from the description, and listen for the extra torque.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS, or ERROR when the description has no such joints.
   */
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Start without extra torque.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS.
   */
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Command nothing any more: the safety controller then takes the behavior's values again.
   * @param previous_state  Of the lifecycle.
   * @return SUCCESS.
   */
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

protected:
  /**
   * @brief Where a controller above writes the extra torque: `<joint>/effort` for each joint.
   * @return The interfaces.
   */
  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list()
    override;

  /**
   * @brief Take the newest extra torque of `~/reference`, in the control loop. It never waits.
   * @param time    Of the loop.
   * @param period  Since the last cycle.
   * @return OK.
   */
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief Compute the torques and write them, in the control loop.
   * @param time    Of the loop.
   * @param period  Since the last cycle.
   * @return OK, or ERROR when the model fails.
   */
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /** @brief An extra torque from `~/reference`. */
  struct Extra
  {
    std::vector<double> values; /**< of each joint [Nm] or [N] */
    std::uint64_t count{0};     /**< how many arrived until now */
  };

  /**
   * @brief Take an extra torque by the names of its joints, in the thread of the node.
   * @param msg  `dof_names` and `values` [Nm] or [N]; a joint that it does not name keeps its last value, as long as
   *             the messages go on.
   */
  void onReference(const control_msgs::msg::MultiDOFCommand & msg);

  gravity_compensation::Params params_;                           /**< parameters */
  std::shared_ptr<gravity_compensation::ParamListener> listener_; /**< reads them */
  GravityModel model_;                                            /**< G(q) */
  std::vector<std::string> positions_; /**< the joints that it reads, in the order of the model */
  std::vector<double> q_;              /**< their positions [rad] or [m] */
  std::vector<double> weight_;         /**< G(q) of each joint of `joints` [Nm] or [N] */
  std::vector<hardware_interface::CommandInterface::SharedPtr>
    references_; /**< where the extra torque of each joint is, from above or from `~/reference` */
  realtime_tools::RealtimeThreadSafeBox<Extra> extra_; /**< node thread to control loop */
  std::chrono::steady_clock::time_point heard_at_;     /**< when the last one arrived */
  std::uint64_t seen_{0}; /**< the last one that the control loop took */
  double age_{0.0};       /**< since then, in the control loop [s] */
  rclcpp::Subscription<control_msgs::msg::MultiDOFCommand>::SharedPtr
    subscription_; /**< `~/reference` */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__GRAVITY_COMPENSATION__GRAVITY_COMPENSATION_HPP_
