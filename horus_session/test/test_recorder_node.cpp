/**
 * @file test_recorder_node.cpp
 * @brief The recorder writes every message of a recording, also when some waited before it could listen.
 */

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "horus_common/executor.hpp"
#include "horus_session/recorder_node.hpp"
#include <rosbag2_cpp/reader.hpp>

using namespace std::chrono_literals;
using std_msgs::msg::String;
using std_srvs::srv::Trigger;

/** @brief A recorder with somebody who sends on one topic and gives it its orders. */
class RecorderTest : public ::testing::Test
{
protected:
  /** @brief Start ROS. */
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  /** @brief End ROS. */
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  /** @brief End the program, and delete what it recorded. */
  void TearDown() override
  {
    executor_.cancel();
    if (thread_.joinable()) {
      thread_.join();
    }
    std::filesystem::remove_all(folder_);
  }

  /**
   * @brief Send some messages, 2 ms apart.
   * @param count  How many.
   */
  void send(int count)
  {
    for (int i = 0; i < count; ++i) {
      String msg;
      msg.data = std::to_string(sent_++);
      pub_->publish(msg);
      std::this_thread::sleep_for(2ms);
    }
  }

  /**
   * @brief Give the recorder an order.
   * @param name  Of its service.
   * @return Whether it did it.
   */
  bool ask(const std::string & name)
  {
    const auto client = sender_->create_client<Trigger>("/recorder/" + name);
    if (!client->wait_for_service(5s)) {
      return false;
    }
    auto answer = client->async_send_request(std::make_shared<Trigger::Request>());
    return answer.wait_for(5s) == std::future_status::ready && answer.get()->success;
  }

  std::filesystem::path folder_{
    std::filesystem::temp_directory_path() / ("recorder_" + std::to_string(getpid()))};
  rclcpp::Node::SharedPtr sender_{std::make_shared<rclcpp::Node>("sender")};
  rclcpp::Publisher<String>::SharedPtr pub_{sender_->create_publisher<String>("/numbers", 1000)};
  horus_common::Executor executor_;
  std::thread thread_;
  int sent_{0}; /**< messages; also the text of the next one */
};

TEST_F(RecorderTest, MessagesThatWaitedDoNotHoldBackTheOthers)
{
  std::promise<std::string> closed;
  const auto closed_sub = sender_->create_subscription<String>(
    "/recorder/closed", 10, [&closed](const String & msg) { closed.set_value(msg.data); });
  const auto recorder =
    std::make_shared<horus_session::RecorderNode>(rclcpp::NodeOptions().parameter_overrides(
      {{"folder", folder_.string()}, {"topics", std::vector<std::string>{"^/numbers$"}}}));
  std::this_thread::sleep_for(200ms);
  send(10); /* they wait: no executor knows the recorder yet */
  executor_.add_node(recorder);
  executor_.add_node(sender_);
  thread_ = std::thread([this]() { executor_.spin(); });

  ASSERT_TRUE(ask("start"));
  send(50);
  ASSERT_TRUE(ask("stop"));
  auto file = closed.get_future();
  ASSERT_EQ(file.wait_for(5s), std::future_status::ready);

  rosbag2_cpp::Reader reader;
  reader.open(file.get());
  int expected = 10;
  while (reader.has_next()) {
    const auto message = reader.read_next();
    String msg;
    const rclcpp::SerializedMessage content(*message->serialized_data);
    rclcpp::Serialization<String>().deserialize_message(&content, &msg);
    EXPECT_EQ(msg.data, std::to_string(expected++));
    EXPECT_LT(message->recv_timestamp - message->send_timestamp, 15'000'000) << "[ns], late";
  }
  EXPECT_EQ(expected, 60) << "the last ones are not in the recording";
}
