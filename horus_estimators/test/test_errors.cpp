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

#include "horus_estimators/body_pose_node.hpp"
#include "horus_estimators/joint_angles_node.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using lifecycle_msgs::msg::State;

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

TEST(ErrorTest, TheJointAnglesNodeGivesNothingAfterAnActivationThatBrokeOff)
{
  const auto node = std::make_shared<horus_estimators::JointAnglesNode>(
    rclcpp::NodeOptions().parameter_overrides({{"source", "/not a name"}}));
  ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(wait([&]() { return node->count_publishers("joint_states") == 1; }));
  EXPECT_EQ(node->activate().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(wait([&]() { return node->count_publishers("joint_states") == 0; }));
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST(ErrorTest, TheBodyPoseNodeGivesNothingAfterAConfigurationThatBrokeOff)
{
  const auto configured = [](const std::string & description) {
    const auto node =
      std::make_shared<horus_estimators::BodyPoseNode>(rclcpp::NodeOptions().parameter_overrides(
        {{"method.type", "horus_estimators/NoLevel"},
         {"method.parent_frame", "world"},
         {"description", description}}));
    node->configure();
    return node;
  };
  EXPECT_EQ(configured("/a_name")->get_current_state().id(), State::PRIMARY_STATE_INACTIVE);
  /* the description is the last thing that it connects to: the publishers are there already */
  const auto node = configured("/not a name");
  EXPECT_EQ(node->get_current_state().id(), State::PRIMARY_STATE_UNCONFIGURED);
  std::this_thread::sleep_for(std::chrono::milliseconds(500)); /* what is open is seen by then */
  EXPECT_EQ(node->count_publishers("/tf"), 0U);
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
