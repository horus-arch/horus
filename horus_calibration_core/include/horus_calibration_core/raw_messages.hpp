/**
 * @file raw_messages.hpp
 * @brief The raw messages that a calibration used, for a file next to its result.
 *
 * A result can be checked, or calculated again, only from what the sensor gave. The messages are kept in memory
 * while the calibration collects, so that nothing waits for the disk, and written when it is over.
 */

#ifndef HORUS_CALIBRATION_CORE__RAW_MESSAGES_HPP_
#define HORUS_CALIBRATION_CORE__RAW_MESSAGES_HPP_

#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/serialized_message.hpp"
#include "rclcpp/time.hpp"

namespace horus_calibration_core
{

/** @brief Keeps messages of any type as they arrive, and writes them into an MCAP file that rosbag2 reads. */
class RawMessages
{
public:
  /**
   * @brief Keep one message. When all of them are too large for the memory, every one is dropped.
   * @param topic    Its topic.
   * @param type     Its type, e.g. human_msgs/msg/EmgArray.
   * @param message  The message, serialized.
   * @param time     When it arrived.
   */
  void add(
    const std::string & topic, const std::string & type,
    std::shared_ptr<rclcpp::SerializedMessage> message, const rclcpp::Time & time);

  /**
   * @brief Write every message into each of some files. A file is written beside its place and then renamed, so that
   *        it is complete or not there.
   * @param files  Their paths, which end in .mcap and are in folders that exist. Without one, or without a
   *               message, nothing is written.
   * @throws std::exception with the reason when a file cannot be written, or the messages were too large to keep.
   */
  void write(const std::vector<std::filesystem::path> & files) const;

private:
  /** @brief One message. */
  struct Raw
  {
    std::string topic;                                  /**< where it came from */
    std::string type;                                   /**< of the message */
    std::shared_ptr<rclcpp::SerializedMessage> message; /**< its content */
    rclcpp::Time time;                                  /**< when it arrived */
  };

  std::vector<Raw> messages_; /**< in the order of their arrival */
  std::size_t bytes_{0};      /**< of all of them, also of those that were dropped */
};

}  // namespace horus_calibration_core

#endif  // HORUS_CALIBRATION_CORE__RAW_MESSAGES_HPP_
