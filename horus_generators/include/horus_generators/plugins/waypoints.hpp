/**
 * @file waypoints.hpp
 * @brief Generator that goes through points and ends: home, sit, stand.
 */

#ifndef HORUS_GENERATORS__PLUGINS__WAYPOINTS_HPP_
#define HORUS_GENERATORS__PLUGINS__WAYPOINTS_HPP_

#include <string>
#include <vector>

#include "horus_generator_core/curve.hpp"
#include "horus_generator_core/generator.hpp"
#include "horus_generator_core/joint_path.hpp"

namespace horus_generators
{

/**
 * @brief Goes smoothly through one or more points. Its commands are those of the safety controller. A position begins
 *        where the joint is. Any other command, such as a gain, has its first value from the first moment.
 *
 * It can check at the end that the joints are where they should be: `arrive_tolerance`.
 */
class Waypoints : public horus_generator_core::Generator
{
public:
  /**
   * @brief Read the points.
   * @param node  The node with the parameters.
   * @param name  Name of the behavior.
   * @throws std::invalid_argument when a setting is wrong.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Begin from where the joints are.
   * @param now  Position and velocity of the joints.
   * @throws std::invalid_argument when the position of a joint that it moves is not known.
   */
  void start(const horus_generator_core::JointStates & now) override;

  /**
   * @brief Move on in time.
   * @param now     Where the joints are: it matters at the end, when it checks that they arrived.
   * @param period  Time since the last call [s].
   * @return Every command.
   * @throws std::runtime_error when a joint is not where it should be, and `arrive_timeout` is over.
   */
  horus_generator_core::JointCommands update(
    const horus_generator_core::Measurements & now, double period) override;

  /**
   * @brief Whether it is at the last point.
   * @return True from the last point on; with a tolerance, when every joint is there.
   */
  [[nodiscard]] bool finished() const override { return finished_; }

  /**
   * @brief How much of the time has passed.
   * @return 0 to 1.
   */
  [[nodiscard]] double progress() const override;

private:
  /** @brief A command that is no position. */
  struct Part
  {
    horus_generator_core::JointCommand command; /**< its value is the last one */
    horus_generator_core::Curve curve;          /**< over the time since the start */
  };

  /**
   * @brief Compare where the joints are with where they should be.
   * @param now     Where they are.
   * @param wanted  Where they should be: only positions.
   * @return What is wrong with the first joint that is too far away; empty when all are there.
   */
  [[nodiscard]] std::string missing(
    const horus_generator_core::Measurements & now,
    const horus_generator_core::JointCommands & wanted) const;

  horus_generator_core::JointPath path_; /**< the positions */
  std::vector<Part> parts_;              /**< every other command */
  double duration_{0.0};                 /**< time of the last point [s] */
  double tolerance_{0.0}; /**< how far a joint may be from the last point; 0: no check [rad] */
  double timeout_{0.0};   /**< how long it waits for the joints at the end [s] */
  double time_{0.0};      /**< since the start [s] */
  bool finished_{false};  /**< it is at the last point */
};

}  // namespace horus_generators

#endif  // HORUS_GENERATORS__PLUGINS__WAYPOINTS_HPP_
