/**
 * @file pattern.cpp
 * @brief Implementation of the Pattern generator.
 */

#include "horus_generators/plugins/pattern.hpp"

#include <cmath>
#include <stdexcept>

#include "horus_generators/command_settings.hpp"
#include "horus_generators/pattern_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_generators
{

using horus_generator_core::Curve;
using horus_generator_core::JointCommands;
using horus_generator_core::JointStates;

void Pattern::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  refuseJoints(node, name);
  const auto params = pattern::ParamListener(node, name).get_params();
  cycle_.configure(params.period, params.start_duration);
  parts_.clear();
  for (const auto & given : params.commands) {
    const auto & settings = params.commands_map.at(given);
    if (settings.curve.empty() == std::isnan(settings.value)) {
      throw std::invalid_argument(given + " needs a curve or a value, and not both");
    }
    const auto command = commandOf(given);
    const bool joins = command.quantity == kPosition;
    if (settings.curve.empty()) {
      const Curve flat({0.0, 1.0}, {settings.value, settings.value});
      parts_.push_back({command, {flat, 0.0, 1.0}, joins, 0.0});
      continue;
    }
    const auto curve = params.curves_map.find(settings.curve);
    if (curve == params.curves_map.end()) {
      throw std::invalid_argument(given + " follows an unknown curve: '" + settings.curve + "'");
    }
    parts_.push_back(
      {command, {Curve::cycle(curve->second.values), settings.phase, settings.scale}, joins, 0.0});
  }
}

void Pattern::start(const JointStates & now)
{
  for (auto & part : parts_) {
    if (!part.joins) {
      continue;
    }
    const auto state = now.find(part.command.joint);
    if (state == now.end()) {
      throw std::invalid_argument("the position of " + part.command.joint + " is not known");
    }
    part.from = state->second.position;
  }
  cycle_.start();
}

JointCommands Pattern::update(const horus_generator_core::Measurements & /*now*/, double period)
{
  cycle_.update(period);
  JointCommands commands;
  commands.reserve(parts_.size());
  for (auto & part : parts_) {
    part.command.value =
      part.joins ? part.follows.value(cycle_, part.from) : part.follows.value(cycle_);
    commands.push_back(part.command);
  }
  return commands;
}

bool Pattern::finish()
{
  cycle_.finish();
  return true;
}

void Pattern::check(const std::string & input, double value) const
{
  if (input != "cycles") {
    throw std::invalid_argument(input + " is not an input of this behavior");
  }
  Cycle::check(value);
}

void Pattern::set(const std::string & input, double value, double /*duration*/)
{
  check(input, value);
  cycle_.setCycles(value);
}

}  // namespace horus_generators

PLUGINLIB_EXPORT_CLASS(horus_generators::Pattern, horus_generator_core::Generator)
