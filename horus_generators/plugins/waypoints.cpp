/**
 * @file waypoints.cpp
 * @brief Implementation of the Waypoints generator.
 */

#include "horus_generators/plugins/waypoints.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "horus_generators/command_settings.hpp"
#include "horus_generators/waypoints_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_generators
{

using horus_generator_core::JointCommands;
using horus_generator_core::JointPath;
using horus_generator_core::JointPoints;

void Waypoints::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  refuseJoints(node, name);
  const auto params = waypoints::ParamListener(node, name).get_params();
  duration_ = params.times.back();
  tolerance_ = params.arrive_tolerance;
  timeout_ = params.arrive_timeout;
  std::vector<double> times{0.0};
  times.insert(times.end(), params.times.begin(), params.times.end());
  std::vector<JointPoints> joints;
  parts_.clear();
  for (const auto & given : params.commands) {
    const auto & settings = params.commands_map.at(given);
    if (settings.points.empty() == std::isnan(settings.value)) {
      throw std::invalid_argument(given + " needs points or a value, and not both");
    }
    auto points = settings.points;
    if (points.empty()) {
      points.assign(params.times.size(), settings.value);
    }
    if (points.size() != params.times.size()) {
      throw std::invalid_argument(given + " needs one point per time");
    }
    const auto command = commandOf(given);
    if (command.quantity == kPosition) {
      joints.push_back({command.joint, points, {}});
      continue;
    }
    points.insert(points.begin(), points.front());
    parts_.push_back({command, horus_generator_core::Curve(times, points)});
  }
  path_ = joints.empty() ? JointPath() : JointPath(params.times, joints);
}

void Waypoints::start(const horus_generator_core::JointStates & now)
{
  path_.start(now);
  time_ = 0.0;
  finished_ = false;
}

JointCommands Waypoints::update(const horus_generator_core::Measurements & now, double period)
{
  time_ += period;
  auto commands = path_.update(period);
  if (time_ >= duration_ && !finished_) {
    const auto problem = tolerance_ > 0.0 ? missing(now, commands) : std::string();
    if (!problem.empty() && time_ - duration_ >= timeout_) {
      throw std::runtime_error(problem);
    }
    finished_ = problem.empty();
  }
  for (auto & part : parts_) {
    part.command.value = part.curve.value(time_);
    commands.push_back(part.command);
  }
  return commands;
}

double Waypoints::progress() const
{
  return std::min(1.0, time_ / duration_);
}

std::string Waypoints::missing(
  const horus_generator_core::Measurements & now, const JointCommands & wanted) const
{
  for (const auto & command : wanted) {
    const double position = now.joint(command.joint).position;
    if (std::abs(position - command.value) > tolerance_) {
      std::ostringstream text;
      text << std::fixed << std::setprecision(3) << command.joint << " did not arrive: it is at "
           << position << " rad and should be at " << command.value << " rad";
      return text.str();
    }
  }
  return "";
}

}  // namespace horus_generators

PLUGINLIB_EXPORT_CLASS(horus_generators::Waypoints, horus_generator_core::Generator)
