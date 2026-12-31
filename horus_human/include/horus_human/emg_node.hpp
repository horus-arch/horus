/**
 * @file emg_node.hpp
 * @brief The node that turns the raw EMG of a sensor into the activation of each muscle.
 *
 * For every channel of the sensor it makes the envelope and corrects it with the calibrations of the subject.
 * A unit of its calibrations is a channel, by its name. The channels are not listed in the settings: a channel
 * is known when its first data arrives.
 *
 * Every callback of this node runs in its default callback group, one after the other, so nothing is locked.
 */

#ifndef HORUS_HUMAN__EMG_NODE_HPP_
#define HORUS_HUMAN__EMG_NODE_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_calibration_core/calibration_host.hpp"
#include "horus_human/emg_node_parameters.hpp"
#include "horus_human/envelope.hpp"
#include "human_msgs/msg/emg_array.hpp"
#include "human_msgs/msg/estimate_info.hpp"
#include "human_msgs/msg/muscle_activation_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_human
{

/** @brief Raw EMG in; the envelope of every channel and the activation of each calibrated muscle out. */
class EmgNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  /** @brief Result of a lifecycle transition. */
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Declare the parameters.
   * @param options  Options of the node.
   */
  explicit EmgNode(const rclcpp::NodeOptions & options);

  /**
   * @brief Load the calibrations, so that a wrong setting is found at the start.
   * @param previous_state  Not used.
   * @return SUCCESS, or FAILURE when a calibration is wrong.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Listen to the sensor.
   * @param previous_state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Stop listening, and end a calibration that collects.
   * @param previous_state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Forget the calibrations and the channels.
   * @param previous_state  Not used.
   * @return SUCCESS.
   */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Stop and close everything after a step that broke off in the middle, so that nothing goes on.
   * @param previous_state  Passed on.
   * @return SUCCESS: the node is unconfigured, and can be configured again.
   */
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

private:
  using EmgArray = human_msgs::msg::EmgArray;         /**< in */
  using EstimateInfo = human_msgs::msg::EstimateInfo; /**< how an output is made */
  using MuscleActivationArray = human_msgs::msg::MuscleActivationArray; /**< out */
  using Host = horus_calibration_core::CalibrationHost<double>;         /**< of the calibrations */

  /**
   * @brief Take one message of the sensor, and publish the envelope of every channel and the activation of the
   *        muscles that are calibrated.
   * @param msg  Samples of every channel.
   */
  void onEmg(const EmgArray & msg);

  /** @brief Say on /diagnostics whether data arrives, and how many muscles are calibrated. */
  void report();

  /* -- Settings -------------------------------- */
  std::shared_ptr<emg_node::ParamListener> listener_; /**< reads them */
  emg_node::Params params_;                           /**< the values */

  /* -- State ----------------------------------- */
  std::unique_ptr<Host> host_;                       /**< the calibrations */
  std::map<std::string, Envelope> envelopes_;        /**< by channel */
  std::chrono::steady_clock::time_point heard_at_{}; /**< when the sensor spoke last */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<EmgArray>::SharedPtr emg_sub_; /**< the sensor */
  rclcpp_lifecycle::LifecyclePublisher<MuscleActivationArray>::SharedPtr
    activation_pub_;                                                       /**< the muscles */
  rclcpp_lifecycle::LifecyclePublisher<EmgArray>::SharedPtr envelope_pub_; /**< every channel */
  std::vector<rclcpp::Publisher<EstimateInfo>::SharedPtr>
    info_pubs_; /**< how late each output is, said once and kept */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                         /**< health */
  rclcpp::TimerBase::SharedPtr report_timer_; /**< reports at a fixed rate */
};

}  // namespace horus_human

#endif  // HORUS_HUMAN__EMG_NODE_HPP_
