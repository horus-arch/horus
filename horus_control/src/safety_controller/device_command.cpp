/**
 * @file device_command.cpp
 * @brief The range of a command, and the rules of makeCommands.
 */

#include "horus_control/safety_controller/device_command.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <stdexcept>
#include <system_error>

namespace horus_control
{

namespace
{

/**
 * @brief Read what a command does while no behavior gives it.
 * @param setting  Its settings, for the reason.
 * @param key      Of the setting, for the reason.
 * @param text     From the settings.
 * @param range    Of the command.
 * @return The number that it gets, none when it keeps its value.
 * @throws std::invalid_argument when it is neither, or outside the range.
 */
std::optional<double> numberOf(
  const CommandSetting & setting, const std::string & key, const std::string & text,
  const Range & range)
{
  if (text == "keep") {
    return std::nullopt;
  }
  double number = 0.0;
  const char * end = text.data() + text.size();
  const auto read = std::from_chars(text.data(), end, number);
  if (read.ec != std::errc{} || read.ptr != end || !std::isfinite(number)) {
    throw std::invalid_argument(
      setting.name + ": " + key + " must be keep or a number, not '" + text + "'");
  }
  if (number < range.min || number > range.max) {
    throw std::invalid_argument(
      setting.name + ": " + key + " is outside its range, " + std::to_string(range.min) + " to " +
      std::to_string(range.max));
  }
  return number;
}

}  // namespace

Range Range::within(double least, double most) const
{
  const double lowest = std::isnan(least) ? min : std::clamp(least, min, max);
  return {lowest, std::max(lowest, std::isnan(most) ? max : std::clamp(most, min, max))};
}

double DeviceCommand::limit(
  double target, double last, double period, double least, double most) const
{
  const auto left = range.within(least, most);
  const double inside = std::clamp(target, left.min, left.max);
  if (rate <= 0.0) {
    return inside;
  }
  const double step = (last < left.min || last > left.max ? back : rate) * period;
  return last + std::clamp(inside - last, -step, step);
}

double DeviceCommand::rest(
  const std::optional<double> & number, double last, double period, double least, double most) const
{
  if (!number) {
    return last;
  }
  return position ? limit(*number, last, period, least, most) : *number;
}

double DeviceCommand::from(double last, double measured, double tolerance) const
{
  /* written this way, a joint that is not known changes nothing */
  return position && std::abs(measured - last) > tolerance ? measured : last;
}

std::string DeviceCommand::warning() const
{
  if (position && (on_idle || on_stop)) {
    return name + " has a number: the joint moves there by itself, without a behavior";
  }
  if (pushes && !(on_idle && on_stop)) {
    return name + " has keep: its last value goes on pushing the joint, without a behavior";
  }
  return "";
}

std::vector<DeviceCommand> makeCommands(
  const std::vector<CommandSetting> & settings, const JointLimits & joints, double back)
{
  std::vector<DeviceCommand> commands;
  for (const auto & setting : settings) {
    const auto slash = setting.name.rfind('/');
    if (slash == std::string::npos || slash == 0 || slash + 1 == setting.name.size()) {
      throw std::invalid_argument(setting.name + ": a command is <name>/<interface>");
    }
    DeviceCommand command;
    command.name = setting.name;
    command.owner = setting.name.substr(0, slash);
    const std::string interface = setting.name.substr(slash + 1);
    command.position = interface == "position";
    command.pushes = interface == "velocity" || interface == "effort";
    /* written this way, a value that is not a number is refused too, here and below */
    if (setting.rate && !(*setting.rate > 0.0)) {
      throw std::invalid_argument(setting.name + ": its rate must be above zero");
    }
    command.rate = setting.rate.value_or(0.0);

    if (command.position || command.pushes) {
      const auto found = joints.find(command.owner);
      if (
        found == joints.end() || !found->second.has_position_limits ||
        !found->second.has_velocity_limits || !found->second.has_effort_limits) {
        throw std::invalid_argument(
          command.owner + " needs position, velocity and effort limits in the URDF");
      }
      const auto & limits = found->second;
      if (command.position) {
        if (!(limits.max_velocity > 0.0)) {
          throw std::invalid_argument(
            command.owner +
            " needs a velocity limit above zero in the URDF, or its position jumps");
        }
        command.range = {limits.min_position, limits.max_position};
        command.rate = std::min(limits.max_velocity, setting.rate.value_or(limits.max_velocity));
      } else {
        const double most = interface == "velocity" ? limits.max_velocity : limits.max_effort;
        command.range = {-most, most};
      }
      /* the settings can only make the range of the device smaller */
      command.range.min = std::max(command.range.min, setting.min.value_or(command.range.min));
      command.range.max = std::min(command.range.max, setting.max.value_or(command.range.max));
    } else {
      if (!setting.min || !setting.max) {
        throw std::invalid_argument(setting.name + " needs min and max");
      }
      command.range = {*setting.min, *setting.max};
    }
    if (!(command.range.min <= command.range.max)) {
      throw std::invalid_argument(setting.name + ": min is above max");
    }
    command.on_stop = numberOf(setting, "on_stop", setting.on_stop, command.range);
    command.on_idle = setting.on_idle.empty()
                        ? command.on_stop
                        : numberOf(setting, "on_idle", setting.on_idle, command.range);
    command.back = command.position ? back * command.rate : command.rate;
    commands.push_back(std::move(command));
  }
  return commands;
}

}  // namespace horus_control
