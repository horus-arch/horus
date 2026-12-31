/**
 * @file body_pose_node.hpp
 * @brief The node that says where the body of the person is: the pose of its pelvis in another frame.
 *
 * How that pose is found is a method, loaded as a plugin (body_pose_method.hpp). The node gives the method the
 * model of the body, and publishes the pose as a transform whenever the method says that it changed.
 *
 * Every callback of this node runs in its default callback group, one after the other, so nothing is locked.
 */

#ifndef HORUS_ESTIMATORS__BODY_POSE_NODE_HPP_
#define HORUS_ESTIMATORS__BODY_POSE_NODE_HPP_

#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_estimators/body_pose_method.hpp"
#include "horus_estimators/body_pose_node_parameters.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace horus_estimators
{

/** @brief Publishes the pose of the pelvis that its method gives. */
class BodyPoseNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  /** @brief Result of a lifecycle transition. */
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Declare the parameters.
   * @param options  Options of the node.
   */
  explicit BodyPoseNode(const rclcpp::NodeOptions & options);

  /**
   * @brief Load the method, so that a wrong setting is found at the start, and listen for the model.
   * @param previous_state  Not used.
   * @return SUCCESS, or FAILURE when the method cannot be loaded or a setting of it is wrong.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Publish the pose from now on.
   * @param previous_state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Stop publishing the pose.
   * @param previous_state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Forget the method and the model.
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
  /**
   * @brief Give the model of the body to the method.
   * @param msg  A robot description.
   */
  void onDescription(const std_msgs::msg::String & msg);

  /** @brief Publish the pose of the pelvis, when the node is active and the method knows it. */
  void publish();

  /** @brief Say on /diagnostics where the body is. */
  void report();

  /* -- Settings -------------------------------- */
  std::shared_ptr<body_pose_node::ParamListener> listener_; /**< reads them */
  body_pose_node::Params params_;                           /**< the values */
  pluginlib::ClassLoader<BodyPoseMethod> loader_;           /**< loads the method */

  /* -- State ----------------------------------- */
  std::shared_ptr<BodyPoseMethod> method_; /**< says where the body is */
  bool body_{false};                       /**< a model of the body was read */
  bool active_{false};                     /**< the node is active */
  std::string message_;                    /**< the pose in words, for /diagnostics */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_; /**< the model */
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr fixed_pub_; /**< a pose that stays: kept */
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr moving_pub_; /**< a pose that changes */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                         /**< health */
  rclcpp::TimerBase::SharedPtr report_timer_; /**< reports at a fixed rate */
};

}  // namespace horus_estimators

#endif  // HORUS_ESTIMATORS__BODY_POSE_NODE_HPP_
