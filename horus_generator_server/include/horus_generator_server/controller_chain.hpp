/**
 * @file controller_chain.hpp
 * @brief Which active controllers write into a controller, directly or through other controllers.
 */

#ifndef HORUS_GENERATOR_SERVER__CONTROLLER_CHAIN_HPP_
#define HORUS_GENERATOR_SERVER__CONTROLLER_CHAIN_HPP_

#include <string>
#include <vector>

#include "controller_manager_msgs/msg/controller_state.hpp"

namespace horus_generator_server
{

/**
 * @brief The active controllers whose commands reach a controller.
 *
 * A controller writes into another when it needs one of its reference interfaces, named
 * `<controller>/<name>/<interface>`. A chain counts: a controller that writes into one that writes into the
 * bottom reaches the bottom too.
 *
 * @param controllers  As the controller manager lists them.
 * @param bottom       Name of the controller that the commands reach.
 * @return Their names, in the order of the list, without the bottom.
 */
std::vector<std::string> activeWriters(
  const std::vector<controller_manager_msgs::msg::ControllerState> & controllers,
  const std::string & bottom);

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__CONTROLLER_CHAIN_HPP_
