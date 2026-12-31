/**
 * @file joint_monitor.hpp
 * @brief Watches what the joints do while a device moves: whether one leaves its range, moves too fast or pushes too
 *        hard.
 *
 * The safety controller limits what it commands, but a joint can still go elsewhere: a controller above in a
 * cascade commands torques, a person pushes, an actuator fails. So it also watches what is measured.
 *
 * Two things make the rules gentle where they must be. A joint that is already out of its range when a movement
 * begins, for example one that rests on its end stop, may come back, only not go farther out: otherwise the device
 * could never be brought back. And a speed is the mean over 0.05 s, not the change of one cycle, so the noise of a
 * position sensor does not stop the device.
 *
 * A joint whose position is not known any more, for example because its encoder failed, breaks a rule too: nobody
 * could see where it goes.
 *
 * A joint in position does not say how hard it pushes: its actuator decides. So the measured torque is watched too,
 * when the device gives one. A short peak is no fault, a torque that stays above the limit is.
 *
 * Only the decision: no ROS and no clock, so every rule can be tested without a robot.
 */

#ifndef HORUS_CONTROL__SAFETY_CONTROLLER__JOINT_MONITOR_HPP_
#define HORUS_CONTROL__SAFETY_CONTROLLER__JOINT_MONITOR_HPP_

#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

#include "horus_control/safety_controller/safety_state.hpp"

namespace horus_control
{

/** @brief The limits of one joint that is watched, from the description of the device. */
struct MonitoredJoint
{
  double min{
    -std::numeric_limits<double>::infinity()}; /**< lowest position [rad or m]; none: infinite */
  double max{
    std::numeric_limits<double>::infinity()}; /**< highest position [rad or m]; none: infinite */
  double speed{
    std::numeric_limits<double>::infinity()}; /**< fastest speed [rad/s or m/s]; none: infinite */
};

/** @brief A joint that broke a rule. */
struct Violation
{
  Reason reason{Reason::NONE}; /**< which rule */
  std::size_t index{0};        /**< which joint, in the order of configure() */
};

/** @brief Watches the positions of the joints of a device while it moves. */
class JointMonitor
{
public:
  /** Time over which a speed is measured [s]. */
  static constexpr double kWindow = 0.05;

  /**
   * @brief Set what is watched.
   * @param joints           The limits of each joint.
   * @param range_tolerance  How far a joint may go out of its range [rad or m].
   * @param speed_tolerance  How much faster than its limit a joint may move, as a share of it: 0.5 is half.
   * @param position_timeout Longest time without the position of a joint [s].
   */
  void configure(
    const std::vector<MonitoredJoint> & joints, double range_tolerance, double speed_tolerance,
    double position_timeout);

  /**
   * @brief Change the range of a joint, for example to what the subject takes. A joint that is out of the new range
   *        may come back, as at the start of a movement.
   * @param index  The joint, in the order of configure().
   * @param min    Lowest position [rad or m].
   * @param max    Highest position [rad or m].
   */
  void range(std::size_t index, double min, double max);

  /**
   * @brief A movement begins. A joint that is out of its range now may come back, not go farther out.
   * @param positions  Of every joint, in the order of configure(); not a number when it is not known.
   */
  void start(const std::vector<double> & positions);

  /**
   * @brief Look at one cycle of the movement.
   * @param positions  As in start().
   * @param period     Time since the last cycle [s].
   * @return The first joint that broke a rule, or none.
   */
  Violation update(const std::vector<double> & positions, double period);

private:
  /**
   * @brief How far a joint is out of its range.
   * @param index     The joint.
   * @param position  Where it is.
   * @return The distance, 0 inside its range [rad or m].
   */
  [[nodiscard]] double out(std::size_t index, double position) const;

  std::vector<MonitoredJoint> joints_; /**< in the order of configure() */
  double range_tolerance_{0.0};        /**< [rad or m] */
  double speed_tolerance_{0.0};        /**< share of the limit */
  double position_timeout_{0.0};       /**< [s] */
  std::vector<double> allowed_;        /**< how far each joint may be out of its range [rad or m] */
  std::vector<double> from_;           /**< where each joint was when the time of its speed began */
  std::vector<double> unknown_;        /**< how long the position of each joint is not known [s] */
  double elapsed_{0.0};                /**< since the time of the speed began [s] */
};

/** @brief Watches the measured torque of the joints of a device while it moves. */
class EffortMonitor
{
public:
  /**
   * @brief Set what is watched.
   * @param limits     Highest torque of each joint, both ways [Nm, or N].
   * @param tolerance  How much more a joint may have, as a share of its limit: 0.1 is a tenth.
   * @param timeout    How long it may have more than that [s]. 0: not at all.
   */
  void configure(const std::vector<double> & limits, double tolerance, double timeout);

  /** @brief A movement begins. */
  void start();

  /**
   * @brief Look at one cycle of the movement.
   * @param efforts  Of every joint, in the order of configure() [Nm, or N]. One that is not a number says nothing: the
   *                 time neither goes on nor starts again.
   * @param period   Time since the last cycle [s].
   * @return The first joint that has had too much torque for too long, or none.
   */
  std::optional<std::size_t> update(const std::vector<double> & efforts, double period);

private:
  std::vector<double> most_;  /**< the highest torque that each joint may have [Nm, or N] */
  std::vector<double> above_; /**< how long each has had more [s]; negative: it has not */
  double timeout_{0.0};       /**< how long it may [s] */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__SAFETY_CONTROLLER__JOINT_MONITOR_HPP_
