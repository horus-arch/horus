/**
 * @file device_command.hpp
 * @brief One command of a device, whatever it is: its range, and what it does when no behavior gives it.
 *
 * A command is a name with a value. The safety controller does not ask what it means: when no behavior gives it, it
 * keeps its value, or it gets a number of the settings. `on_idle` says which of the two while nothing is wrong, and
 * `on_stop` after a stop. A joint in position, velocity or effort takes its range from the description of the device;
 * any other command has it in the settings.
 *
 * Only a position is different, because its joint may be elsewhere: it changes not faster than its joint may move, and
 * it goes on from where the joint is.
 *
 * ros2_control can limit a joint too (enforce_command_limits), but it switches the controller off when a joint
 * is 0.01 rad beyond its limit, and the device loses its torque. Here such a joint is brought back slowly.
 */

#ifndef HORUS_CONTROL__SAFETY_CONTROLLER__DEVICE_COMMAND_HPP_
#define HORUS_CONTROL__SAFETY_CONTROLLER__DEVICE_COMMAND_HPP_

#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "joint_limits/joint_limits.hpp"

namespace horus_control
{

/** @brief What the settings say about one command. */
struct CommandSetting
{
  std::string name;             /**< `<name>/<interface>`, e.g. right_knee_sagittal/position */
  std::string on_stop;          /**< `keep`, or a number */
  std::optional<double> min;    /**< lowest value, when it is given */
  std::optional<double> max;    /**< highest value, when it is given */
  std::string on_idle{};        /**< as on_stop; empty: the same */
  std::optional<double> rate{}; /**< fastest change per second, when it is given */
};

/** @brief A lowest and a highest value. */
struct Range
{
  double min{0.0}; /**< lowest value */
  double max{0.0}; /**< highest value */

  /**
   * @brief What the subject leaves of the range: never more than all of it.
   * @param least  The least that the subject takes; not a number: no such limit.
   * @param most   The most that the subject takes; not a number: no such limit.
   * @return The smaller range.
   */
  [[nodiscard]] Range within(double least, double most) const;
};

/** @brief One command, ready for the control loop. */
struct DeviceCommand
{
  std::string name;  /**< `<name>/<interface>` */
  std::string owner; /**< the part before the last slash: a joint, or another name of the device */
  bool position{false}; /**< it is the position of a joint */
  bool pushes{false};   /**< it is the velocity or the torque of a joint: kept, it goes on */
  std::optional<double> on_idle{}; /**< its number while nothing is wrong; none: it is kept */
  std::optional<double> on_stop{}; /**< the same after a stop */
  Range range{};                   /**< what it may be */
  double rate{0.0};                /**< fastest change per second, both ways; 0: it may jump */
  double back{0.0}; /**< the same, for a value outside the range on its way back into it */

  /**
   * @brief The value closest to the target that the range allows now.
   * @param target  Wanted value.
   * @param last    Value of the last cycle. A command with a rate moves from it, not faster than the rate. A joint
   *                that is outside the range comes back slowly, whatever the behavior wants: a person is in it.
   * @param period  Time since the last cycle [s].
   * @param least   The least that the subject takes; not a number: no such limit.
   * @param most    The most that the subject takes; not a number: no such limit.
   * @return The value to command.
   */
  [[nodiscard]] double limit(
    double target, double last, double period,
    double least = std::numeric_limits<double>::quiet_NaN(),
    double most = std::numeric_limits<double>::quiet_NaN()) const;

  /**
   * @brief The value while no behavior gives it. A number comes at once, also with a rate; only a position goes there
   *        as fast as its joint may.
   * @param number  on_idle or on_stop.
   * @param last    Value of the last cycle.
   * @param period  Time since the last cycle [s].
   * @param least   The least that the subject takes; not a number: no such limit.
   * @param most    The most that the subject takes; not a number: no such limit.
   * @return The value to command.
   */
  [[nodiscard]] double rest(
    const std::optional<double> & number, double last, double period,
    double least = std::numeric_limits<double>::quiet_NaN(),
    double most = std::numeric_limits<double>::quiet_NaN()) const;

  /**
   * @brief Where a position goes on from when the state of the device changes. While the actuators were weak, or held,
   *        its joint may have gone elsewhere, and must not be pulled back.
   * @param last       Value of the last cycle.
   * @param measured   Where the joint is; not a number: not known.
   * @param tolerance  A joint that is farther than this from the command is where it goes on from.
   * @return The value to command. Of any other command, the last one.
   */
  [[nodiscard]] double from(double last, double measured, double tolerance) const;

  /**
   * @brief Say what somebody may not have meant. The settings count all the same.
   * @return For people; empty when there is nothing to say.
   */
  [[nodiscard]] std::string warning() const;
};

/** @brief The limits of the joints of a device, by the name of the joint. */
using JointLimits = std::unordered_map<std::string, joint_limits::JointLimits>;

/**
 * @brief Make the commands of a device from its settings.
 *
 * - A joint in `position`, `velocity` or `effort` takes its range from its limits, which it must have. `min`
 *   and `max` can only make that range smaller.
 * - Any other command needs `min` and `max`.
 * - `on_idle` and `on_stop` are `keep`, or a number of the range.
 *
 * @param settings  One per command, in the order of the control loop. A joint may have several.
 * @param joints    The limits of the joints, from the description of the device.
 * @param back      How fast a joint in position that is outside its range comes back, as a share of its velocity
 *                  limit.
 * @return The commands, in the same order.
 * @throws std::invalid_argument with the reason, for people.
 */
std::vector<DeviceCommand> makeCommands(
  const std::vector<CommandSetting> & settings, const JointLimits & joints, double back = 1.0);

}  // namespace horus_control

#endif  // HORUS_CONTROL__SAFETY_CONTROLLER__DEVICE_COMMAND_HPP_
