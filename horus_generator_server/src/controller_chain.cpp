/**
 * @file controller_chain.cpp
 * @brief Implementation of activeWriters.
 */

#include "horus_generator_server/controller_chain.hpp"

#include <algorithm>
#include <set>

namespace horus_generator_server
{

std::vector<std::string> activeWriters(
  const std::vector<controller_manager_msgs::msg::ControllerState> & controllers,
  const std::string & bottom)
{
  std::set<std::string> reach{bottom};
  const auto writes = [&reach](const std::string & interface) {
    const auto slash = interface.find('/');
    return slash != std::string::npos && reach.count(interface.substr(0, slash)) > 0;
  };
  /* each round adds the controllers one step further up, until none is added */
  for (bool grew = true; grew;) {
    grew = false;
    for (const auto & controller : controllers) {
      const auto & needed = controller.required_command_interfaces;
      if (reach.count(controller.name) == 0 && std::any_of(needed.begin(), needed.end(), writes)) {
        reach.insert(controller.name);
        grew = true;
      }
    }
  }
  std::vector<std::string> writers;
  for (const auto & controller : controllers) {
    if (controller.state == "active" && controller.name != bottom && reach.count(controller.name)) {
      writers.push_back(controller.name);
    }
  }
  return writers;
}

}  // namespace horus_generator_server
