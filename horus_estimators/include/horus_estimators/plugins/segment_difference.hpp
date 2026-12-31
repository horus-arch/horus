/**
 * @file segment_difference.hpp
 * @brief Joint angles as the difference between the orientations of two neighbouring segments.
 *
 * The simplest method, and the one that the makers of inertial motion capture describe: the rotation between the
 * two segments of a joint is taken apart into three angles, in the order of its hinges. A
 * joint is measured when both of its segments have an orientation of the same moment. No limit and no check is
 * applied to the angles.
 */

#ifndef HORUS_ESTIMATORS__PLUGINS__SEGMENT_DIFFERENCE_HPP_
#define HORUS_ESTIMATORS__PLUGINS__SEGMENT_DIFFERENCE_HPP_

#include <string>
#include <vector>

#include "horus_estimators/joint_angles_method.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_estimators
{

/** @brief The angles of a joint from the orientations of its two segments at the same moment. */
class SegmentDifference : public JointAnglesMethod
{
public:
  /**
   * @brief Read the settings.
   * @param node  The node that hosts it.
   * @param name  Its settings are the parameters `<name>.*`.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Take the joints of the body.
   * @param joints  Every joint of the model.
   */
  void body(const std::vector<BodyJoint> & joints) override;

  /**
   * @brief Calculate the angles of every joint whose two segments have an orientation of the same moment.
   * @param segments  The calibrated inertial sensors, each given for its segment.
   * @return One entry for each joint, nothing for a joint without both orientations.
   */
  std::vector<std::optional<JointAngles3>> estimate(
    const human_msgs::msg::InertialSensorArray & segments) override;

private:
  rclcpp::Logger logger_{rclcpp::get_logger("segment_difference")}; /**< of the node */
  rclcpp::Clock::SharedPtr clock_; /**< of the node. Not the node: it holds the method */
  double max_difference_{0.1};     /**< between the measurements of two segments [s] */
  std::vector<BodyJoint> joints_;  /**< of the body */
};

}  // namespace horus_estimators

#endif  // HORUS_ESTIMATORS__PLUGINS__SEGMENT_DIFFERENCE_HPP_
