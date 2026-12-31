/**
 * @file test_controller_chain.cpp
 * @brief The active controllers that write into the safety controller are found, also through a chain.
 */

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "horus_generator_server/controller_chain.hpp"

using controller_manager_msgs::msg::ControllerState;
using Names = std::vector<std::string>;

/**
 * @brief A controller as the controller manager lists it.
 * @param name    Its name.
 * @param state   active, inactive, ...
 * @param writes  The command interfaces that it needs.
 * @return The entry.
 */
ControllerState controller(
  const std::string & name, const std::string & state, const Names & writes)
{
  ControllerState entry;
  entry.name = name;
  entry.state = state;
  entry.required_command_interfaces = writes;
  return entry;
}

TEST(Writers, OnlyActiveOnesThatWriteIntoIt)
{
  const std::vector<ControllerState> list{
    controller("safety_controller", "active", {"right_knee_sagittal/position"}),
    controller("joint_state_broadcaster", "active", {}),
    controller("assist", "active", {"safety_controller/right_knee_sagittal/position"}),
    controller("spare", "inactive", {"safety_controller/right_knee_sagittal/position"}),
    controller("other_robot", "active", {"left_knee_sagittal/position"}),
  };
  EXPECT_EQ(Names{"assist"}, horus_generator_server::activeWriters(list, "safety_controller"));
}

TEST(Writers, ThroughAChain)
{
  /* the first in the list writes into the second, which writes into the safety controller */
  const std::vector<ControllerState> list{
    controller("top", "active", {"pid/right_knee_sagittal/position"}),
    controller("pid", "inactive", {"safety_controller/right_knee_sagittal/effort"}),
    controller("safety_controller", "active", {"right_knee_sagittal/effort"}),
  };
  EXPECT_EQ(Names{"top"}, horus_generator_server::activeWriters(list, "safety_controller"));
}

TEST(Writers, NoneWithoutTheBottom)
{
  const std::vector<ControllerState> list{
    controller("assist", "active", {"other/right_knee_sagittal/position"}),
  };
  EXPECT_TRUE(horus_generator_server::activeWriters(list, "safety_controller").empty());
}
