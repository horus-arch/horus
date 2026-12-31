/**
 * @file body_pose_method.hpp
 * @brief The interface of a method that says where the body of the person is.
 *
 * The joints say how the segments stand to each other. Where the whole body is, the pose of its pelvis in
 * another frame, is a question of its own, with several answers: the pelvis can be fixed, the feet can hold the
 * body on a floor, another sensor can give its place. Each answer is a method, loaded as a plugin by the node
 * `body_pose`, so that one line of the settings changes it.
 */

#ifndef HORUS_ESTIMATORS__BODY_POSE_METHOD_HPP_
#define HORUS_ESTIMATORS__BODY_POSE_METHOD_HPP_

#include <functional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "urdf/model.h"

namespace horus_estimators
{

/** @brief Base of every method that places the body. */
class BodyPoseMethod
{
public:
  virtual ~BodyPoseMethod() = default;

  /**
   * @brief Read the settings, and subscribe to what the method needs.
   * @param node     The node that hosts it. Callbacks of its default group never run at the same time as the
   *                 other functions of the method.
   * @param name     Its settings are the parameters `<name>.*`.
   * @param changed  To call whenever the pose of the body changed, so that the node publishes it.
   * @throws std::exception with the reason when a setting is wrong.
   */
  virtual void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
    std::function<void()> changed) = 0;

  /**
   * @brief Take the model of the body. It is called again for each new body.
   * @param model   The robot description of the body.
   * @param prefix  What stands in front of the name of a segment in the name of its link.
   */
  virtual void body(const urdf::Model & model, const std::string & prefix) = 0;

  /**
   * @brief Give the pose of the pelvis.
   * @param transform  Receives the frame in which the body is placed, and the pose of the pelvis in it. The
   *                   node sets the time and the name of the frame of the pelvis.
   * @return False while the pose is not known.
   */
  virtual bool pose(geometry_msgs::msg::TransformStamped & transform) const = 0;

  /**
   * @brief Whether the pose only changes with the body, not with time.
   * @return True for a body that stays where it is: its pose is then published once and kept.
   */
  [[nodiscard]] virtual bool fixed() const = 0;
};

}  // namespace horus_estimators

#endif  // HORUS_ESTIMATORS__BODY_POSE_METHOD_HPP_
