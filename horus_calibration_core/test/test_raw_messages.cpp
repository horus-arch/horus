/**
 * @file test_raw_messages.cpp
 * @brief The raw messages of a calibration: what is written is read again, and a file is complete or not there.
 */

#include <gtest/gtest.h>
#include <sys/resource.h>

#include <algorithm>
#include <csignal>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "horus_calibration_core/raw_messages.hpp"
#include "horus_msgs/msg/session_state.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/reader.hpp"

using horus_calibration_core::RawMessages;
using horus_msgs::msg::SessionState;

/** @brief A folder that is removed after the test. */
class RawMessagesTest : public ::testing::Test
{
protected:
  /** @brief Make an empty folder. */
  void SetUp() override
  {
    folder_ = std::filesystem::temp_directory_path() /
              ("horus_raw_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
               ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::remove_all(folder_);
    std::filesystem::create_directories(folder_);
  }

  /** @brief Remove the folder. */
  void TearDown() override { std::filesystem::remove_all(folder_); }

  /**
   * @brief Serialize a message.
   * @param text  Its content.
   * @return The message.
   */
  static std::shared_ptr<rclcpp::SerializedMessage> serialized(const std::string & text)
  {
    SessionState msg;
    msg.subject = text;
    auto message = std::make_shared<rclcpp::SerializedMessage>();
    rclcpp::Serialization<SessionState>().serialize_message(&msg, message.get());
    return message;
  }

  /**
   * @brief Keep some messages, one per millisecond, on two topics.
   * @param raw    Where.
   * @param count  How many on each topic.
   */
  static void fill(RawMessages & raw, int count)
  {
    for (int i = 0; i < count; ++i) {
      for (const auto * topic : {"/a", "/b"}) {
        raw.add(
          topic, "horus_msgs/msg/SessionState", serialized(topic + std::to_string(i)),
          rclcpp::Time(100, static_cast<uint32_t>(i) * 1000000U, RCL_ROS_TIME));
      }
    }
  }

  /** @brief One message that was read. */
  struct Got
  {
    std::string topic; /**< where it came from */
    std::string text;  /**< its content */
    int64_t time;      /**< when it arrived [ns] */
  };

  /**
   * @brief Read a file.
   * @param file  Its path.
   * @return Every message in it.
   */
  static std::vector<Got> read(const std::filesystem::path & file)
  {
    std::vector<Got> got;
    rosbag2_cpp::Reader reader;
    reader.open(file.string());
    while (reader.has_next()) {
      const auto one = reader.read_next();
      const rclcpp::SerializedMessage data(*one->serialized_data);
      SessionState msg;
      rclcpp::Serialization<SessionState>().deserialize_message(&data, &msg);
      got.push_back({one->topic_name, msg.subject, one->recv_timestamp});
    }
    return got;
  }

  /**
   * @brief What is in the folder.
   * @return The names of its entries, sorted.
   */
  std::vector<std::string> left() const
  {
    std::vector<std::string> names;
    for (const auto & entry : std::filesystem::directory_iterator(folder_)) {
      names.push_back(entry.path().filename().string());
    }
    std::sort(names.begin(), names.end());
    return names;
  }

  std::filesystem::path folder_; /**< where the files are */
};

TEST_F(RawMessagesTest, EveryFileHasEveryMessageWithItsTopicAndItsTime)
{
  RawMessages raw;
  fill(raw, 50);
  raw.write({folder_ / "knee.mcap", folder_ / "ankle.mcap"});

  /* only the files themselves: nothing of the writing stays */
  EXPECT_EQ(left(), (std::vector<std::string>{"ankle.mcap", "knee.mcap"}));
  for (const auto * name : {"knee.mcap", "ankle.mcap"}) {
    const auto got = read(folder_ / name);
    ASSERT_EQ(got.size(), 100U) << name;
    EXPECT_EQ(got.front().topic, "/a");
    EXPECT_EQ(got.front().text, "/a0");
    EXPECT_EQ(got.front().time, 100000000000);
    EXPECT_EQ(got.back().topic, "/b");
    EXPECT_EQ(got.back().text, "/b49");
    EXPECT_EQ(got.back().time, 100049000000);
  }
}

TEST_F(RawMessagesTest, WithoutAMessageOrAPlaceNothingIsWritten)
{
  RawMessages raw;
  raw.write({folder_ / "knee.mcap"}); /* typed values: no message */
  EXPECT_TRUE(left().empty());
  fill(raw, 1);
  raw.write({}); /* no subject: no place */
  EXPECT_TRUE(left().empty());
}

TEST_F(RawMessagesTest, WithAFullDiskItSaysSoAndLeavesNothing)
{
  RawMessages raw;
  fill(raw, 2000);

  /* As a disk that gets full in the middle: a file can be made and begun. */
  const auto before = std::signal(SIGXFSZ, SIG_IGN);
  rlimit limit{};
  getrlimit(RLIMIT_FSIZE, &limit);
  const rlimit full{50000, limit.rlim_max};
  setrlimit(RLIMIT_FSIZE, &full);
  bool written = true;
  try {
    raw.write({folder_ / "knee.mcap", folder_ / "ankle.mcap"});
  } catch (const std::exception &) {
    written = false;
  }
  setrlimit(RLIMIT_FSIZE, &limit); /* before anything is printed */
  std::signal(SIGXFSZ, before);

  EXPECT_FALSE(written);
  EXPECT_TRUE(left().empty());
}

TEST_F(RawMessagesTest, TooMuchForTheMemoryIsNotKeptAndItSaysSo)
{
  RawMessages raw;
  const auto large =
    serialized(std::string(100U * 1024U * 1024U, 'x')); /* the same one each time */
  for (int i = 0; i < 4; ++i) {
    raw.add("/a", "horus_msgs/msg/SessionState", large, rclcpp::Time(100, 0, RCL_ROS_TIME));
  }
  EXPECT_EQ(large.use_count(), 1); /* let go */
  EXPECT_THROW(raw.write({folder_ / "knee.mcap"}), std::runtime_error);
  EXPECT_TRUE(left().empty());
}
