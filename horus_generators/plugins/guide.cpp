/**
 * @file guide.cpp
 * @brief Implementation of the Guide generator.
 */

#include "horus_generators/plugins/guide.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "horus_generators/guide_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_generators
{

void Guide::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  const auto params = guide::ParamListener(node, name).get_params();
  first_ = params.level;
  cycle_.configure(params.period, params.start_duration);
  pulls_.clear();
  for (const auto & joint : params.joints) {
    const auto & settings = params.joints_map.at(joint);
    const auto curve = params.curves_map.find(settings.curve);
    if (curve == params.curves_map.end()) {
      throw std::invalid_argument(joint + " follows an unknown curve: '" + settings.curve + "'");
    }
    pulls_.push_back(
      {joint,
       {horus_generator_core::Curve::cycle(curve->second.values), settings.phase, settings.scale},
       settings.stiffness,
       settings.damping,
       0.0});
  }
}

void Guide::start(const horus_generator_core::JointStates & now)
{
  for (auto & pull : pulls_) {
    const auto state = now.find(pull.joint);
    if (state == now.end()) {
      throw std::invalid_argument("the position of " + pull.joint + " is not known");
    }
    pull.from = state->second.position;
  }
  cycle_.start();
  level_ = to_ = first_;
  rate_ = 0.0;
}

horus_generator_core::JointCommands Guide::update(
  const horus_generator_core::Measurements & now, double period)
{
  const double step = rate_ > 0.0 ? rate_ * period : 1.0;
  level_ += std::clamp(to_ - level_, -step, step);
  cycle_.update(period);
  horus_generator_core::JointCommands commands;
  commands.reserve(pulls_.size());
  for (const auto & pull : pulls_) {
    const auto & joint = now.joint(pull.joint);
    const double away = pull.follows.value(cycle_, pull.from) - joint.position;
    commands.push_back(
      {pull.joint, "effort", level_ * (pull.stiffness * away - pull.damping * joint.velocity)});
  }
  return commands;
}

bool Guide::finish()
{
  cycle_.finish();
  return true;
}

void Guide::check(const std::string & input, double value) const
{
  if (input == "cycles") {
    Cycle::check(value);
    return;
  }
  if (input != "level") {
    throw std::invalid_argument(input + " is not an input of this behavior");
  }
  if (!(value >= 0.0 && value <= 1.0)) {
    throw std::invalid_argument("the level goes from 0 to 1");
  }
}

void Guide::set(const std::string & input, double value, double duration)
{
  check(input, value);
  if (!std::isfinite(duration) || duration < 0.0) {
    throw std::invalid_argument("the duration cannot be negative");
  }
  if (input == "cycles") {
    cycle_.setCycles(value);
    return;
  }
  to_ = value;
  rate_ = duration > 0.0 ? std::abs(value - level_) / duration : 0.0;
}

}  // namespace horus_generators

PLUGINLIB_EXPORT_CLASS(horus_generators::Guide, horus_generator_core::Generator)
