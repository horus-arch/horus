/**
 * @file joint_path.hpp
 * @brief A smooth movement of several joints through points, from wherever they are.
 *
 * A joint that already moves stops on the way: it goes on for at most 0.074 s times its velocity, however long the
 * movement is.
 */

#ifndef HORUS_GENERATOR_CORE__JOINT_PATH_HPP_
#define HORUS_GENERATOR_CORE__JOINT_PATH_HPP_

#include <string>
#include <vector>

#include "horus_generator_core/curve.hpp"
#include "horus_generator_core/joint_types.hpp"

namespace horus_generator_core
{

/** @brief The points that one joint passes. */
struct JointPoints
{
  std::string joint;              /**< name */
  std::vector<double> positions;  /**< one per time of the path [rad] */
  std::vector<double> velocities; /**< one per time [rad/s], or empty to choose smooth ones */
};

/** @brief A movement that goes through points and ends at the last one. */
class JointPath
{
public:
  /** @brief An empty path, that is already finished. */
  JointPath() = default;

  /**
   * @brief A path through points. It is ready to move after start().
   * @param times   When to be at each point, from the start, increasing [s].
   * @param joints  The points of every joint.
   * @throws std::invalid_argument when the points are not valid.
   */
  JointPath(std::vector<double> times, std::vector<JointPoints> joints);

  /**
   * @brief Begin from where the joints are, without a jump.
   * @param now  Position and velocity of the joints.
   * @throws std::invalid_argument when a joint is not there.
   */
  void start(const JointStates & now);

  /**
   * @brief Move on in time.
   * @param period  Time since the last call [s].
   * @return The position of every joint.
   */
  JointCommands update(double period);

  /**
   * @brief Whether the last point was reached in time.
   * @return True from the last point on.
   */
  [[nodiscard]] bool finished() const { return time_ >= duration(); }

  /**
   * @brief How much of the time has passed.
   * @return 0 to 1.
   */
  [[nodiscard]] double progress() const;

private:
  /**
   * @brief What is left of the velocity at the start, until it is gone.
   * @param velocity  At the start [rad/s].
   * @return How much farther the joint is because of it [rad].
   */
  [[nodiscard]] double stopping(double velocity) const;

  /**
   * @brief Time of the last point.
   * @return [s], 0 for an empty path.
   */
  [[nodiscard]] double duration() const { return times_.empty() ? 0.0 : times_.back(); }

  std::vector<double> times_;       /**< of the points, from the start */
  std::vector<JointPoints> joints_; /**< the points */
  std::vector<Curve> curves_;       /**< one per joint, made in start() */
  std::vector<double> velocities_;  /**< of each joint at the start [rad/s] */
  double time_{0.0};                /**< since the start */
};

}  // namespace horus_generator_core

#endif  // HORUS_GENERATOR_CORE__JOINT_PATH_HPP_
