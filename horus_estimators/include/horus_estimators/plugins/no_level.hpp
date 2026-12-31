/**
 * @file no_level.hpp
 * @brief The body stays where it is put: the pelvis is fixed in another frame.
 *
 * Nothing is estimated. The settings say where the body stands and how high the floor is, and the model of the
 * body says how high the pelvis is above the floor when the person stands. It is the right answer when only the
 * joint angles matter, or when what holds the pelvis is known, such as a device that is fixed itself.
 */

#ifndef HORUS_ESTIMATORS__PLUGINS__NO_LEVEL_HPP_
#define HORUS_ESTIMATORS__PLUGINS__NO_LEVEL_HPP_

#include <array>
#include <functional>
#include <string>

#include "horus_estimators/body_pose_method.hpp"

namespace horus_estimators
{

/** @brief Places the pelvis at a fixed spot, at standing height above a floor. */
class NoLevel : public BodyPoseMethod
{
public:
  /**
   * @brief Read where the body stands.
   * @param node     The node that hosts it.
   * @param name     Its settings are the parameters `<name>.*`.
   * @param changed  Not used: the pose only changes with the body.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
    std::function<void()> changed) override;

  /**
   * @brief Read from the model how high the pelvis is above the floor when the person stands.
   * @param model   The robot description of the body, with a link `<prefix>floor` fixed under the pelvis.
   * @param prefix  What stands in front of the name of a segment in the name of its link.
   */
  void body(const urdf::Model & model, const std::string & prefix) override;

  /**
   * @brief Give the pose of the pelvis.
   * @param transform  Receives the frame of the settings and the pose of the pelvis in it.
   * @return False while no body with a floor was given.
   */
  bool pose(geometry_msgs::msg::TransformStamped & transform) const override;

  /**
   * @brief The pose only changes with the body.
   * @return True.
   */
  [[nodiscard]] bool fixed() const override { return true; }

private:
  std::string parent_frame_;                      /**< the frame in which the pelvis is fixed */
  std::array<double, 3> position_{0.0, 0.0, 0.0}; /**< where the body stands, and the floor [m] */
  double pelvis_height_{0.0};                     /**< of the standing body above the floor [m] */
  bool known_{false};                             /**< a body with a floor was given */
};

}  // namespace horus_estimators

#endif  // HORUS_ESTIMATORS__PLUGINS__NO_LEVEL_HPP_
