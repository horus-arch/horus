/**
 * @file joint_angles_method.hpp
 * @brief The interface of a method that calculates the joint angles of the person.
 *
 * The node `joint_angles` reads the model of the body and the sensors, and publishes the result. How the angles
 * are calculated is a method, loaded as a plugin, so that another one can take its place with one line of the
 * settings.
 */

#ifndef HORUS_ESTIMATORS__JOINT_ANGLES_METHOD_HPP_
#define HORUS_ESTIMATORS__JOINT_ANGLES_METHOD_HPP_

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "human_msgs/msg/inertial_sensor_array.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_estimators
{

/** @brief One joint of the body model: the two segments that it connects, and its three hinges. */
struct BodyJoint
{
  std::string parent;                /**< the segment that it hangs on */
  std::string child;                 /**< the segment that hangs on it */
  std::array<std::string, 3> hinges; /**< their names: sagittal, frontal, transverse */
  std::array<double, 3> signs{};     /**< +1 or -1: the way each one turns about y, x and z */
};

/** @brief The angles of one joint, in the order of its hinges: sagittal, frontal, transverse [rad]. */
using JointAngles3 = std::array<double, 3>;

/** @brief Base of every method that calculates joint angles. */
class JointAnglesMethod
{
public:
  virtual ~JointAnglesMethod() = default;

  /**
   * @brief Read the settings, and subscribe to what the method needs besides the inertial sensors.
   * @param node  The node that hosts it. Callbacks of its default group never run at the same time as the
   *              other functions of the method.
   * @param name  Its settings are the parameters `<name>.*`.
   * @throws std::exception with the reason when a setting is wrong.
   */
  virtual void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) = 0;

  /**
   * @brief Take the joints of the body. It is called again for each new body.
   * @param joints  Every joint of the model, sorted by name.
   */
  virtual void body(const std::vector<BodyJoint> & joints) = 0;

  /**
   * @brief Calculate the angles at one moment.
   * @param segments  The calibrated inertial sensors, each given for its segment.
   * @return One entry for each joint of body(), in the same order: its angles, or nothing when it cannot be
   *         measured.
   */
  virtual std::vector<std::optional<JointAngles3>> estimate(
    const human_msgs::msg::InertialSensorArray & segments) = 0;
};

}  // namespace horus_estimators

#endif  // HORUS_ESTIMATORS__JOINT_ANGLES_METHOD_HPP_
