/**
 * @file test_rate.cpp
 * @brief The safety controller runs in every cycle of the control loop: it refuses a rate or a thread of its own.
 */

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "horus_control/safety_controller/safety_controller.hpp"

/**
 * @brief Start a safety controller as the controller manager does, with a loop of 500 Hz.
 * @param more  Settings next to its command.
 * @return Whether it starts.
 */
bool starts(const std::vector<rclcpp::Parameter> & more)
{
  std::vector<rclcpp::Parameter> given{
    rclcpp::Parameter("commands", std::vector<std::string>{"right_knee_sagittal/position"}),
    rclcpp::Parameter("right_knee_sagittal/position.on_stop", "keep")};
  given.insert(given.end(), more.begin(), more.end());
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "safety_controller";
  params.update_rate = 500;
  params.controller_manager_update_rate = 500;
  params.node_options = rclcpp::NodeOptions().parameter_overrides(given);
  horus_control::SafetyController controller;
  return controller.init(params) == controller_interface::return_type::OK;
}

TEST(Rate, ItHasTheRateOfTheLoop)
{
  EXPECT_TRUE(starts({}));
  EXPECT_TRUE(starts({rclcpp::Parameter("update_rate", 0)}));
  EXPECT_TRUE(starts({rclcpp::Parameter("is_async", false)}));
}

TEST(Rate, ARateOfItsOwnIsRefused)
{
  EXPECT_FALSE(starts({rclcpp::Parameter("update_rate", 250)}));
  EXPECT_FALSE(starts({rclcpp::Parameter("update_rate", 500)}));
}

TEST(Rate, AThreadOfItsOwnIsRefused)
{
  EXPECT_FALSE(starts({rclcpp::Parameter("is_async", true)}));
}

/**
 * @brief Run the tests with ROS.
 * @param argc  Count of arguments.
 * @param argv  Arguments.
 * @return 0 when all pass.
 */
int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
