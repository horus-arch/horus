/**
 * @file command_output.cpp
 * @brief Implementation of CommandOutput.
 */

#include "horus_generator_server/command_output.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace horus_generator_server
{

namespace
{

constexpr char kPosition[] = "position"; /**< the quantity that can be kept after a movement */

/**
 * @brief The two parts of a command.
 * @param command  `<name>/<quantity>`.
 * @return Name and quantity.
 */
std::pair<std::string, std::string> parts(const std::string & command)
{
  const auto slash = command.rfind('/');
  return slash == std::string::npos
           ? std::make_pair(command, std::string())
           : std::make_pair(command.substr(0, slash), command.substr(slash + 1));
}

/**
 * @brief Whether a list has a name.
 * @param names  The list.
 * @param name   The name.
 * @return True when it does.
 */
bool has(const std::vector<std::string> & names, const std::string & name)
{
  return std::find(names.begin(), names.end(), name) != names.end();
}

}  // namespace

CommandOutput::CommandOutput(const std::string & controller, const std::vector<std::string> & taken)
: controller_(controller)
{
  if (taken.empty()) {
    throw std::runtime_error(
      "the controller " + controller + " takes no values from above, or is not loaded");
  }
  /* its order, the one that the stock pid_controller uses whatever the names of a message say */
  for (const auto & reference : taken) {
    const auto [dof, quantity] = parts(reference);
    if (!has(dofs_, dof)) {
      dofs_.push_back(dof);
    }
    if (!has(quantities_, quantity)) {
      quantities_.push_back(quantity);
    }
  }
  if (quantities_.size() > 2) {
    throw std::runtime_error(
      "the controller " + controller + " takes more than a value and its derivative");
  }
}

bool CommandOutput::takes(const std::string & name, const std::string & quantity) const
{
  return has(dofs_, name) && has(quantities_, quantity);
}

std::string CommandOutput::missing(const Values & sent) const
{
  for (const auto & dof : dofs_) {
    for (const auto & quantity : quantities_) {
      if (sent.count(dof + "/" + quantity) == 0) {
        return dof + "/" + quantity;
      }
    }
  }
  return "";
}

CommandOutput::Values CommandOutput::values(
  const horus_generator_core::JointCommands & kept,
  const horus_generator_core::JointCommands & commands)
{
  Values values;
  for (const auto * list : {&kept, &commands}) {
    for (const auto & command : *list) {
      values[command.joint + "/" + command.quantity] = command.value;
    }
  }
  return values;
}

horus_generator_core::JointCommands CommandOutput::stay(const Values & sent) const
{
  horus_generator_core::JointCommands commands;
  if (isDirect() || quantities_.front() != kPosition) {
    return commands;
  }
  for (const auto & dof : dofs_) {
    const auto position = sent.find(dof + "/" + kPosition);
    if (position == sent.end()) {
      return {};
    }
    commands.push_back({dof, kPosition, position->second});
    if (quantities_.size() > 1) {
      commands.push_back({dof, quantities_[1], 0.0});
    }
  }
  return commands;
}

control_msgs::msg::MultiDOFCommand CommandOutput::message(const Values & sent) const
{
  control_msgs::msg::MultiDOFCommand msg;
  for (const auto & dof : dofs_) {
    msg.dof_names.push_back(dof);
    msg.values.push_back(sent.at(dof + "/" + quantities_[0]));
    if (quantities_.size() > 1) {
      msg.values_dot.push_back(sent.at(dof + "/" + quantities_[1]));
    }
  }
  return msg;
}

}  // namespace horus_generator_server
