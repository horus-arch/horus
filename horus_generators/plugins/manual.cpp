/**
 * @file manual.cpp
 * @brief The Manual generator.
 */

#include "horus_generators/plugins/manual.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "horus_generators/command_settings.hpp"
#include "horus_generators/manual_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_generators
{

namespace
{
constexpr double kPeak = 1.5; /**< how much faster the eased way is in its middle */
}  // namespace

double Manual::Input::value() const
{
  const double share = duration > 0.0 ? std::min(1.0, elapsed / duration) : 1.0;
  const double eased = share * share * (3.0 - 2.0 * share); /* no jerk at both ends */
  return from + eased * (to - from);
}

void Manual::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  const auto params = manual::ParamListener(node, name).get_params();
  names_ = params.commands;
  inputs_.clear();
  for (const auto & command : names_) {
    const auto parts = commandOf(command);
    Input input{parts.joint, parts.quantity};
    input.rate = params.commands_map.at(command).rate;
    if (std::isnan(input.rate)) {
      if (input.interface != kPosition) {
        throw std::invalid_argument(command + " needs a rate: how fast it may change");
      }
      input.rate = params.speed;
    }
    if (!(input.rate > 0.0) || !std::isfinite(input.rate)) {
      throw std::invalid_argument(command + ": its rate must be above zero");
    }
    inputs_.push_back(input);
  }
}

void Manual::start(const horus_generator_core::JointStates & now)
{
  for (auto & input : inputs_) {
    input = Input{input.name, input.interface, input.rate};
    if (input.interface != kPosition) {
      continue;
    }
    const auto joint = now.find(input.name);
    if (joint == now.end()) {
      throw std::invalid_argument("there is no joint " + input.name);
    }
    input.from = input.to = joint->second.position;
    input.sent = true;
  }
}

horus_generator_core::JointCommands Manual::update(
  const horus_generator_core::Measurements & /*now*/, double period)
{
  horus_generator_core::JointCommands commands;
  for (auto & input : inputs_) {
    input.elapsed += period;
    if (input.sent) {
      commands.push_back({input.name, input.interface, input.value()});
    }
  }
  return commands;
}

void Manual::set(const std::string & input, double value, double duration)
{
  const auto found = std::find(names_.begin(), names_.end(), input);
  if (found == names_.end()) {
    throw std::invalid_argument(input + " is not an input of this behavior");
  }
  if (!std::isfinite(value)) {
    throw std::invalid_argument(input + ": its value is not a number");
  }
  if (!std::isfinite(duration) || duration < 0.0) {
    throw std::invalid_argument("the duration cannot be negative");
  }
  auto & target = inputs_[static_cast<std::size_t>(found - names_.begin())];
  const double now = target.sent ? target.value() : 0.0;
  target.from = now;
  target.duration = std::max(duration, kPeak * std::abs(value - now) / target.rate);
  target.to = value;
  target.elapsed = 0.0;
  target.sent = true;
}

}  // namespace horus_generators

PLUGINLIB_EXPORT_CLASS(horus_generators::Manual, horus_generator_core::Generator)
