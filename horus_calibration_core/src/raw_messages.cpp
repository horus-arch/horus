/**
 * @file raw_messages.cpp
 * @brief Implementation of RawMessages.
 */

#include "horus_calibration_core/raw_messages.hpp"

#include <fstream>
#include <stdexcept>
#include <utility>

#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/storage_options.hpp"

namespace horus_calibration_core
{

namespace
{

constexpr std::size_t kMost{
  256U * 1024U * 1024U}; /**< more is not kept in memory [bytes]: a calibration that nobody ends */
const std::string kEnd{"\x89MCAP0\r\n"}; /**< the last bytes of a complete MCAP file */

/**
 * @brief Whether a file has everything that was written into it. The writer does not say when the disk is full.
 * @param file   An MCAP file that was closed.
 * @param bytes  Of the messages in it.
 * @return True when it is as large as its messages, at least, and has its end.
 */
bool complete(const std::filesystem::path & file, std::size_t bytes)
{
  std::ifstream in(file, std::ios::binary);
  std::string end(kEnd.size(), ' ');
  in.seekg(-static_cast<std::streamoff>(kEnd.size()), std::ios::end);
  in.read(end.data(), static_cast<std::streamsize>(end.size()));
  return in && end == kEnd && std::filesystem::file_size(file) >= bytes;
}

/**
 * @brief The path beside a file at which it is written before it is renamed.
 * @param file  The file.
 * @return The path. No reader takes it for a recording.
 */
std::filesystem::path beside(const std::filesystem::path & file)
{
  return file.string() + ".new";
}

}  // namespace

void RawMessages::add(
  const std::string & topic, const std::string & type,
  std::shared_ptr<rclcpp::SerializedMessage> message, const rclcpp::Time & time)
{
  if (bytes_ <= kMost) {
    bytes_ += message->size();
    messages_.push_back({topic, type, std::move(message), time});
  }
  if (bytes_ > kMost) {
    messages_ = {};
  }
}

void RawMessages::write(const std::vector<std::filesystem::path> & files) const
{
  if (files.empty() || bytes_ == 0) {
    return;
  }
  if (bytes_ > kMost) {
    throw std::runtime_error(
      "more than " + std::to_string(kMost / (1024U * 1024U)) + " MB arrived, too much to keep");
  }
  try {
    /* The writer makes a folder with one file in it. The others are copies of that file. */
    const auto folder = beside(files.front());
    std::filesystem::remove_all(folder);
    rosbag2_storage::StorageOptions options;
    options.uri = folder.string();
    options.storage_id = "mcap";
    {
      rosbag2_cpp::Writer writer;
      writer.open(options);
      for (const auto & raw : messages_) {
        writer.write(raw.message, raw.topic, raw.type, raw.time);
      }
      writer.close();
    }
    const auto written = folder / (folder.filename().string() + "_0.mcap");
    if (!complete(written, bytes_)) {
      throw std::runtime_error("cannot write " + files.front().string() + ": is the disk full?");
    }
    std::filesystem::rename(written, files.front());
    std::filesystem::remove_all(folder);
    for (auto file = files.begin() + 1; file != files.end(); ++file) {
      std::filesystem::copy_file(files.front(), beside(*file));
      std::filesystem::rename(beside(*file), *file);
    }
  } catch (const std::exception &) {
    std::error_code ignored;
    for (const auto & file : files) {
      std::filesystem::remove_all(beside(file), ignored);
    }
    throw;
  }
}

}  // namespace horus_calibration_core
