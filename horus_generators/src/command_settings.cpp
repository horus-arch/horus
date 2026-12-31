/**
 * @file command_settings.cpp
 * @brief Implementation of commandOf and refuseJoints.
 */

#include "horus_generators/command_settings.hpp"

#include <stdexcept>

namespace horus_generators
{

horus_generator_core::JointCommand commandOf(const std::string & name)
{
  const auto slash = name.rfind('/');
  if (slash == std::string::npos || slash == 0 || slash + 1 == name.size()) {
    throw std::invalid_argument(name + ": a command is <name>/<interface>");
  }
  return {name.substr(0, slash), name.substr(slash + 1), 0.0};
}

void refuseJoints(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & behavior)
{
  if (node->get_node_parameters_interface()->get_parameter_overrides().count(
        behavior + ".joints")) {
    throw std::invalid_argument(
      behavior + ".joints is no setting of this generator: it needs `commands`, such as " +
      "[right_knee_sagittal/position], and the settings of each under that name");
  }
}

}  // namespace horus_generators
