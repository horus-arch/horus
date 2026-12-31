/**
 * @file test_errors.cpp
 * @brief A step that breaks off in the middle leaves nothing open, and the node can be configured again.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "horus_human/emg_node.hpp"
#include "horus_human/imu_node.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using lifecycle_msgs::msg::State;
using Names = std::vector<std::string>;

/** Wait for a change in the graph of ROS. @param done Whether it is there. @return False after 5 s without it. */
bool wait(const std::function<bool()> & done)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!done()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

/** Options of a node with calibrations. @param sources Its setting for what it hears. @return The options. */
rclcpp::NodeOptions hears(const rclcpp::Parameter & sources)
{
  return rclcpp::NodeOptions().parameter_overrides({sources, {"data_root", ::testing::TempDir()}});
}

TEST(ErrorTest, TheImuNodeHearsNothingAfterAnActivationThatBrokeOff)
{
  /* the first source is heard already when the second one, whose name is wrong, breaks the step off */
  const auto node =
    std::make_shared<horus_human::ImuNode>(hears({"sources", Names{"/first", "/not a name"}}));
  ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  const std::string service = std::string(node->get_name()) + "/list_calibrations";
  ASSERT_TRUE(wait([&]() { return node->count_services(service) == 1; }));
  EXPECT_EQ(node->activate().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(wait([&]() { return node->count_services(service) == 0; }));
  EXPECT_TRUE(wait([&]() { return node->count_subscribers("/first") == 0; }));
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST(ErrorTest, TheEmgNodeKeepsNoServiceAfterAConfigurationThatBrokeOff)
{
  const auto node = std::make_shared<horus_human::EmgNode>(hears({"source", "/not a name"}));
  const std::string service = std::string(node->get_name()) + "/list_calibrations";
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
  std::this_thread::sleep_for(std::chrono::milliseconds(500)); /* what is open is seen by then */
  EXPECT_EQ(node->count_services(service), 0U);
}

/** Start ROS for the nodes of the tests. @param argc Of main. @param argv Of main. @return 0 when all pass. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
