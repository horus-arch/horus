/**
 * @file imu_node.hpp
 * @brief The node that turns what inertial sensors measure into what the body segments do.
 *
 * Every sensor says which segment it is on. That segment is the unit of its calibrations. A sensor without a
 * segment is not on the body and is left out, and so is a second sensor on the same segment: in one message the
 * first one is kept, and between two topics the one of the topic that comes first in `sources`.
 *
 * The sensors may come on several topics, for example a suit of sensors and a sensor of a device. Each message
 * publishes the whole body: the last calibrated data of every segment, each with its own time. Data older than
 * the time after which a topic is silent is left out.
 *
 * Every callback of this node runs in its default callback group, one after the other, so nothing is locked.
 */

#ifndef HORUS_HUMAN__IMU_NODE_HPP_
#define HORUS_HUMAN__IMU_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_calibration_core/calibration_host.hpp"
#include "horus_human/imu_node_parameters.hpp"
#include "human_msgs/msg/inertial_sensor_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_human
{

/** @brief Raw inertial sensors in; the calibrated ones out, given for their segments. */
class ImuNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  /** @brief Result of a lifecycle transition. */
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Declare the parameters.
   * @param options  Options of the node.
   */
  explicit ImuNode(const rclcpp::NodeOptions & options);

  /**
   * @brief Load the calibrations, so that a wrong setting is found at the start.
   * @param previous_state  Not used.
   * @return SUCCESS, or FAILURE when a calibration is wrong.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Listen to the sensors.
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
   * @brief Forget the calibrations.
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
  using InertialSensor = human_msgs::msg::InertialSensor;               /**< one sensor */
  using InertialSensorArray = human_msgs::msg::InertialSensorArray;     /**< in and out */
  using Host = horus_calibration_core::CalibrationHost<InertialSensor>; /**< of the calibrations */

  /** @brief One of the topics of the sensors. */
  struct Source
  {
    std::string topic; /**< its name */
    std::vector<std::uint8_t>
      sender; /**< who sends, as the messages say it: only good to see a change */
    std::string
      start; /**< which start of the driver sends, as the graph of ROS names it; empty: not known */
    std::chrono::steady_clock::time_point heard_at{};         /**< when it spoke last */
    std::chrono::steady_clock::time_point looked_at{};        /**< when the graph was asked last */
    rclcpp::Subscription<InertialSensorArray>::SharedPtr sub; /**< listens to it */
  };

  /** @brief The last calibrated data of a segment. */
  struct Latest
  {
    InertialSensor sensor;                      /**< given for the segment */
    std::chrono::steady_clock::time_point at{}; /**< when it arrived */
  };

  /**
   * @brief Take one message of the sensors, and publish every segment that is calibrated.
   * @param source  Place of its topic in `sources`.
   * @param msg     The sensors of that topic at one moment.
   * @param info    Who sent it.
   */
  void onInertial(
    std::size_t source, const InertialSensorArray & msg, const rclcpp::MessageInfo & info);

  /**
   * @brief Notice that the driver of a topic started again: it then sends with another publisher.
   * @param source  Place of its topic in `sources`.
   * @param info    Who sent the last message.
   */
  void checkStart(std::size_t source, const rclcpp::MessageInfo & info);

  /** @brief Say on /diagnostics whether data arrives, and how many segments are calibrated. */
  void report();

  /* -- Settings -------------------------------- */
  std::shared_ptr<imu_node::ParamListener> listener_; /**< reads them */
  imu_node::Params params_;                           /**< the values */

  /* -- State ----------------------------------- */
  std::unique_ptr<Host> host_;    /**< the calibrations */
  std::set<std::string> ignored_; /**< sensors that were said to be left out, as `topic name` */
  std::map<std::string, std::size_t>
    owner_; /**< by segment: the first topic of `sources` that has it */
  std::map<std::string, Latest> latest_; /**< by segment: its last calibrated data */

  /* -- ROS ------------------------------------- */
  std::vector<Source> sources_; /**< the topics of the sensors, in the order of `sources` */
  rclcpp_lifecycle::LifecyclePublisher<InertialSensorArray>::SharedPtr
    inertial_pub_; /**< the segments */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                         /**< health */
  rclcpp::TimerBase::SharedPtr report_timer_; /**< reports at a fixed rate */
};

}  // namespace horus_human

#endif  // HORUS_HUMAN__IMU_NODE_HPP_
