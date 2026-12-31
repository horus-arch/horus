/**
 * @file joint_angles_node.hpp
 * @brief The node that calculates the joint angles of the person from the orientation of the body segments.
 *
 * It reads the calibrated inertial sensors, which give the orientation of the segment that each one is on, and
 * the model of the body, which says which segments a joint connects and how its three hinges turn. How the angles
 * are calculated from that is a method, loaded as a plugin (joint_angles_method.hpp).
 *
 * It gives only the joints that are measured, each measurement once: when the sensors come on several topics, a message
 * of one of them repeats what the others said last, and a joint waits until both of its segments were measured again.
 * The picture of the whole body is made from them elsewhere
 * (horus_human_description).
 *
 * Every callback of this node runs in its default callback group, one after the other, so nothing is locked.
 */

#ifndef HORUS_ESTIMATORS__JOINT_ANGLES_NODE_HPP_
#define HORUS_ESTIMATORS__JOINT_ANGLES_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_estimators/joint_angles_method.hpp"
#include "horus_estimators/joint_angles_node_parameters.hpp"
#include "human_msgs/msg/inertial_sensor_array.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"

namespace horus_estimators
{

/** @brief Orientation of the body segments in; joint angles of the person out. */
class JointAnglesNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  /** @brief Result of a lifecycle transition. */
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Declare the parameters.
   * @param options  Options of the node.
   */
  explicit JointAnglesNode(const rclcpp::NodeOptions & options);

  /**
   * @brief Load the method, so that a wrong setting is found at the start, and listen for the model.
   * @param previous_state  Not used.
   * @return SUCCESS, or FAILURE when the method cannot be loaded or a setting of it is wrong.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Listen to the sensors.
   * @param previous_state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Stop listening to the sensors.
   * @param previous_state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Forget the model.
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
  using InertialSensorArray = human_msgs::msg::InertialSensorArray; /**< in */
  using JointState = sensor_msgs::msg::JointState;                  /**< out */

  /**
   * @brief Read the model of the body: which joints it has, and how they turn.
   * @param msg  A robot description.
   */
  void onDescription(const std_msgs::msg::String & msg);

  /** @brief When a joint was last given. */
  struct Given
  {
    std::int64_t parent{0};                     /**< when its upper segment was measured [ns] */
    std::int64_t child{0};                      /**< when its lower segment was measured [ns] */
    std::chrono::steady_clock::time_point at{}; /**< when it was published */
  };

  /**
   * @brief Take the orientation of the segments at one moment, and publish the angles of the joints whose two segments
   *        were both measured again. When there is none, nothing is published.
   * @param msg  The calibrated sensors, each with its segment.
   */
  void onInertial(const InertialSensorArray & msg);

  /** @brief Say on /diagnostics whether data arrives, and how many joints are measured. */
  void report();

  /* -- Settings -------------------------------- */
  std::shared_ptr<joint_angles_node::ParamListener> listener_; /**< reads them */
  joint_angles_node::Params params_;                           /**< the values */
  pluginlib::ClassLoader<JointAnglesMethod> loader_;           /**< loads the method */

  /* -- State ----------------------------------- */
  std::shared_ptr<JointAnglesMethod> method_;        /**< calculates the angles */
  std::vector<BodyJoint> joints_;                    /**< of the model */
  std::vector<Given> given_;                         /**< for each of joints_ */
  std::chrono::steady_clock::time_point heard_at_{}; /**< when the sensors spoke last */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_; /**< the model */
  rclcpp::Subscription<InertialSensorArray>::SharedPtr inertial_sub_;      /**< the sensors */
  rclcpp_lifecycle::LifecyclePublisher<JointState>::SharedPtr joints_pub_; /**< measured */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                         /**< health */
  rclcpp::TimerBase::SharedPtr report_timer_; /**< reports at a fixed rate */
};

}  // namespace horus_estimators

#endif  // HORUS_ESTIMATORS__JOINT_ANGLES_NODE_HPP_
