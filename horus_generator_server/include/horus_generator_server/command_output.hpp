/**
 * @file command_output.hpp
 * @brief Where the values of a movement go: to the safety controller, or to a controller on top of it.
 *
 * Only the rules: no node and no publisher, so each can be tested without a device.
 */

#ifndef HORUS_GENERATOR_SERVER__COMMAND_OUTPUT_HPP_
#define HORUS_GENERATOR_SERVER__COMMAND_OUTPUT_HPP_

#include <string>
#include <unordered_map>
#include <vector>

#include "control_msgs/msg/multi_dof_command.hpp"
#include "horus_generator_core/generator.hpp"

namespace horus_generator_server
{

/**
 * @brief The controller that takes the values of a movement, and which it takes.
 *
 * Without a controller every value goes to the safety controller. With one, such as a PID, it takes a value for each of
 * its joints, and maybe the derivative, and what it does not take still goes to the safety controller.
 */
class CommandOutput
{
public:
  using Values = std::unordered_map<std::string, double>; /**< by command, `<name>/<quantity>` */

  /** @brief The safety controller takes every value. */
  CommandOutput() = default;

  /**
   * @brief A controller above it.
   * @param controller  Its name.
   * @param taken       What it takes, `<name>/<quantity>`, in its own order.
   * @throws std::runtime_error when it takes nothing, or more than a value and its derivative.
   */
  CommandOutput(const std::string & controller, const std::vector<std::string> & taken);

  /**
   * @brief Whether every value goes to the safety controller.
   * @return True when no controller is above it.
   */
  [[nodiscard]] bool isDirect() const { return controller_.empty(); }

  /**
   * @brief The controller that takes the values.
   * @return Its name, empty for the safety controller.
   */
  [[nodiscard]] const std::string & controller() const { return controller_; }

  /**
   * @brief What the controller moves.
   * @return The names, in its order.
   */
  [[nodiscard]] const std::vector<std::string> & dofs() const { return dofs_; }

  /**
   * @brief Whether the controller takes a value.
   * @param name      Of the joint.
   * @param quantity  What is commanded.
   * @return False when it goes to the safety controller.
   */
  [[nodiscard]] bool takes(const std::string & name, const std::string & quantity) const;

  /**
   * @brief Find a value that the controller needs and that the movement does not give.
   * @param sent  The last values of the movement.
   * @return `<name>/<quantity>`, empty when it gives every one.
   */
  [[nodiscard]] std::string missing(const Values & sent) const;

  /**
   * @brief What a movement gives now, by command. A value of an earlier step that it does not give any more is gone.
   * @param kept      What stays from before for the joints that it does not name: stay() of the movement before.
   * @param commands  Of the movement.
   * @return Its values.
   */
  static Values values(
    const horus_generator_core::JointCommands & kept,
    const horus_generator_core::JointCommands & commands);

  /**
   * @brief The commands that keep the last pose of a movement.
   * @param sent  Its last values.
   * @return A position for each joint, with a derivative of zero if the controller takes one. Empty when the controller
   *         takes no positions, when the movement never gave one, or when the device keeps the pose by itself.
   */
  [[nodiscard]] horus_generator_core::JointCommands stay(const Values & sent) const;

  /**
   * @brief The message for the controller.
   * @param sent  The last values of the movement: none may be missing().
   * @return The values, in the order of the controller.
   */
  [[nodiscard]] control_msgs::msg::MultiDOFCommand message(const Values & sent) const;

private:
  std::string controller_;              /**< its name, empty: the safety controller */
  std::vector<std::string> dofs_;       /**< what it takes, in its order */
  std::vector<std::string> quantities_; /**< of each of them: the value, then its derivative */
};

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__COMMAND_OUTPUT_HPP_
