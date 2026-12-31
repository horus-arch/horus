/**
 * @file command_settings.hpp
 * @brief Reads the `commands` of a behavior.
 */

#ifndef HORUS_GENERATORS__COMMAND_SETTINGS_HPP_
#define HORUS_GENERATORS__COMMAND_SETTINGS_HPP_

#include <string>

#include "horus_generator_core/joint_types.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_generators
{

constexpr char kPosition[] = "position"; /**< the interface that says where a joint must be */

/**
 * @brief What a command is.
 * @param name  As the safety controller names it: `<name>/<interface>`.
 * @return Its joint, or other part of the device, and its interface. The value is zero.
 * @throws std::invalid_argument when it is not written like that.
 */
horus_generator_core::JointCommand commandOf(const std::string & name);

/**
 * @brief Refuse a behavior whose settings name `joints`: this generator would not read them.
 * @param node      The node with the parameters.
 * @param behavior  Its name.
 * @throws std::invalid_argument with what to write instead.
 */
void refuseJoints(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & behavior);

}  // namespace horus_generators

#endif  // HORUS_GENERATORS__COMMAND_SETTINGS_HPP_
