/**
 * @file test_supervisor_end.cpp
 * @brief The supervisor can be created and destroyed, also when its trees are wrong.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "horus_common/executor.hpp"
#include "horus_supervisor/supervisor_node.hpp"

using Names = std::vector<std::string>;

/**
 * Run a supervisor for a moment.
 * @param tree  Content of its tree.
 * @return What it says that it waits for.
 */
Names waitsFor(const std::string & tree)
{
  const auto file =
    std::filesystem::temp_directory_path() / ("tree_" + std::to_string(getpid()) + ".xml");
  std::ofstream(file) << R"(<root BTCPP_format="4"><BehaviorTree ID="T">)" << tree
                      << "</BehaviorTree></root>";
  auto node =
    std::make_shared<horus_supervisor::SupervisorNode>(rclcpp::NodeOptions().parameter_overrides(
      {{"devices", Names{"exo"}},
       {"tree_files", Names{file.string()}},
       {"protocols", Names{"T"}},
       {"heartbeat_timeout", 0.0}}));
  Names waiting;
  const auto listener = std::make_shared<rclcpp::Node>("listener");
  const auto states = listener->create_subscription<horus_msgs::msg::SupervisorState>(
    "/supervisor/state", 10,
    [&waiting](const horus_msgs::msg::SupervisorState & msg) { waiting = msg.waiting; });
  horus_common::Executor executor;
  executor.add_node(node);
  executor.add_node(listener);
  std::thread thread([&executor]() { executor.spin(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  executor.cancel();
  thread.join();
  executor.remove_node(node);

  const std::weak_ptr<horus_supervisor::SupervisorNode> left = node;
  node.reset();
  EXPECT_TRUE(left.expired()) << "something keeps the supervisor alive";
  std::filesystem::remove(file);
  return waiting;
}

TEST(SupervisorTest, WaitsForTheDeviceAndEnds)
{
  /* what its parts report counts only once the device has said that it is not switched off */
  const auto waiting = waitsFor(R"(<ExecuteBehavior behavior="home"/>)");
  ASSERT_EQ(waiting.size(), 1U);
  EXPECT_EQ(waiting.back(), "exo: its generator server has not spoken yet");
}

TEST(SupervisorTest, SaysThatTheTreesAreWrongAndEnds)
{
  const auto waiting = waitsFor("<Fly/>");
  ASSERT_EQ(waiting.size(), 2U);
  EXPECT_NE(waiting.back().find("the trees are wrong"), std::string::npos);
}

/** Start ROS. @param argc Of main. @param argv Of main. @return 0 when all pass. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
