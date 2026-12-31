/**
 * @file recorder_node.cpp
 * @brief Writes every message of the trials into recordings, with the writer of rosbag2.
 */
#include "horus_session/recorder_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <utility>

#include "horus_session/recorder_node_parameters.hpp"
#include "rclcpp/typesupport_helpers.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rosbag2_storage/qos.hpp"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

namespace horus_session
{

namespace
{

constexpr std::chrono::milliseconds kLook{200};     /**< between two looks for new topics */
constexpr std::chrono::milliseconds kFinish{20};    /**< between two looks after a stop */
constexpr int kQuiet = 2;                           /**< quiet looks after which it is over */
constexpr std::uint64_t kCache = 100 * 1024 * 1024; /**< waits for the disk, as in rosbag2 [B] */
constexpr std::size_t kHead = 4;                    /**< bytes before the first field */
constexpr char kIntrospection[] = "rosidl_typesupport_introspection_cpp"; /**< the fields */

/**
 * @brief Read expressions that choose topics.
 * @param given  The expressions; empty ones do not count.
 * @return Each, ready to use.
 */
std::vector<std::regex> expressions(const std::vector<std::string> & given)
{
  std::vector<std::regex> all;
  for (const auto & one : given) {
    if (!one.empty()) {
      all.emplace_back(one);
    }
  }
  return all;
}

/**
 * @brief Whether one of some expressions is in a name.
 * @param all   The expressions.
 * @param name  The name.
 * @return Whether one is.
 */
bool any(const std::vector<std::regex> & all, const std::string & name)
{
  return std::any_of(all.begin(), all.end(), [&name](const std::regex & one) {
    return std::regex_search(name, one);
  });
}

/**
 * @brief Whether the messages of a type begin with a header, and so with the time of the measurement.
 * @param type  The type, e.g. sensor_msgs/msg/JointState.
 * @return Whether they do.
 */
bool beginsWithHeader(const std::string & type)
{
  using rosidl_typesupport_introspection_cpp::MessageMembers;
  const auto library = rclcpp::get_typesupport_library(type, kIntrospection);
  const auto * handle = rclcpp::get_message_typesupport_handle(type, kIntrospection, *library);
  const auto * fields = static_cast<const MessageMembers *>(handle->data);
  if (fields->member_count_ == 0 || fields->members_[0].members_ == nullptr) {
    return false;
  }
  const auto * first = static_cast<const MessageMembers *>(fields->members_[0].members_->data);
  return !fields->members_[0].is_array_ && std::string(first->message_name_) == "Header" &&
         std::string(first->message_namespace_) == "std_msgs::msg";
}

/**
 * @brief Read the time in the header with which a message begins.
 * @param message  The message, as it was sent.
 * @return The time [s], or 0.0 when it is not filled in.
 */
double stampOf(const rcl_serialized_message_t & message)
{
  std::int32_t seconds = 0;
  std::uint32_t nanoseconds = 0;
  if (message.buffer_length >= kHead + sizeof(seconds) + sizeof(nanoseconds)) {
    std::memcpy(&seconds, message.buffer + kHead, sizeof(seconds));
    std::memcpy(&nanoseconds, message.buffer + kHead + sizeof(seconds), sizeof(nanoseconds));
  }
  return seconds + nanoseconds * 1e-9;
}

/**
 * @brief Give the hash of the fields that a message of a topic has: a reader sees that they changed.
 * @param senders  Who sends on the topic.
 * @return The hash as text, empty when nobody gives it.
 */
std::string hashOf(const std::vector<rclcpp::TopicEndpointInfo> & senders)
{
  std::string text;
  char * hash = nullptr;
  const auto allocator = rcutils_get_default_allocator();
  if (
    rosidl_stringify_type_hash(&senders.front().topic_type_hash(), allocator, &hash) ==
    RCUTILS_RET_OK) {
    text = hash;
    allocator.deallocate(hash, allocator.state);
  }
  return text;
}

}  // namespace

RecorderNode::RecorderNode(const rclcpp::NodeOptions & options)
: Node("recorder", options), begin_(0, 0, RCL_SYSTEM_TIME), end_(0, 0, RCL_SYSTEM_TIME)
{
  const auto params = recorder_node::ParamListener(get_node_parameters_interface()).get_params();
  topics_ = expressions(params.topics);
  not_recorded_ = expressions(params.not_recorded);

  rosbag2_storage::StorageOptions storage;
  storage.uri = params.folder;
  storage.storage_id = "mcap";
  storage.max_cache_size = kCache;
  storage.storage_preset_profile = "zstd_fast"; /* compressed block by block, while it records */
  writer_.open(storage);
  rosbag2_cpp::bag_events::WriterEventCallbacks events;
  events.write_split_callback = [this](rosbag2_cpp::bag_events::BagSplitInfo & split) {
    closed_ = split.closed_file;
  };
  writer_.add_event_callbacks(events);

  closed_pub_ = create_publisher<std_msgs::msg::String>("~/closed", 10);
  start_srv_ = create_service<Trigger>(
    "~/start",
    [this](const Trigger::Request::SharedPtr, const Trigger::Response::SharedPtr response) {
      response->success = !recording_ && !stopping_;
      if (!response->success) {
        response->message = "it still has a recording";
        return;
      }
      begin_ = rclcpp::Clock(RCL_SYSTEM_TIME).now();
      for (auto & [name, topic] : known_) {
        topic.watch.begin(begin_.seconds());
      }
      recording_ = true;
    });
  stop_srv_ = create_service<Trigger>(
    "~/stop",
    [this](const Trigger::Request::SharedPtr, const Trigger::Response::SharedPtr response) {
      response->success = recording_;
      if (!response->success) {
        response->message = "it does not record";
        return;
      }
      end_ = rclcpp::Clock(RCL_SYSTEM_TIME).now();
      recording_ = false;
      stopping_ = true;
      quiet_ = 0;
      finish_timer_->reset();
    });
  look_timer_ = create_wall_timer(kLook, [this] { look(); });
  finish_timer_ = create_wall_timer(kFinish, [this] { finish(); });
  finish_timer_->cancel();
  look();
}

bool RecorderNode::wanted(const std::string & name) const
{
  const bool own = name.rfind(std::string(get_fully_qualified_name()) + "/", 0) == 0;
  const bool hidden = name.find("/_") != std::string::npos;
  return !own && !hidden && (topics_.empty() || any(topics_, name)) && !any(not_recorded_, name);
}

void RecorderNode::look()
{
  for (const auto & [name, types] : get_topic_names_and_types()) {
    if (refused_.count(name) > 0 || !wanted(name)) {
      continue;
    }
    const auto senders = get_publishers_info_by_topic(name);
    if (senders.empty()) {
      continue;
    }
    rclcpp::QoS qos = rosbag2_storage::Rosbag2QoS::adapt_request_to_offers(name, senders);
    qos.keep_all(); /* the queue would be as short as the one of the sender */
    const auto known = known_.find(name);
    if (
      known == known_.end() || known->second.qos.reliability() != qos.reliability() ||
      known->second.qos.durability() != qos.durability()) {
      listen(name, types.front(), senders, qos);
    }
  }
}

void RecorderNode::listen(
  const std::string & name, const std::string & type,
  const std::vector<rclcpp::TopicEndpointInfo> & senders, const rclcpp::QoS & qos)
{
  try {
    auto & topic = known_[name];
    if (topic.about.name.empty()) {
      topic.stamped = beginsWithHeader(type);
      topic.about.name = name;
      topic.about.type = type;
      topic.about.serialization_format = rmw_get_serialization_format();
      topic.about.type_description_hash = hashOf(senders);
      for (const auto & one : senders) {
        topic.about.offered_qos_profiles.push_back(one.qos_profile());
      }
      writer_.create_topic(topic.about);
      topic.watch.begin(begin_.seconds()); /* it may appear during a recording */
    }
    topic.qos = qos;
    topic.subscription = create_generic_subscription(
      name, topic.about.type, qos,
      [this, &topic](const Message message, const rclcpp::MessageInfo & info) {
        take(topic, message, info);
        takeTheRest(topic);
      });
  } catch (const std::exception & problem) {
    known_.erase(name);
    refused_.insert(name);
    RCLCPP_WARN(get_logger(), "%s is not recorded: %s", name.c_str(), problem.what());
  }
}

void RecorderNode::take(Topic & topic, const Message & message, const rclcpp::MessageInfo & info)
{
  const auto & times = info.get_rmw_message_info();
  const auto now = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
  const auto received = times.received_timestamp > 0 ? times.received_timestamp : now;
  const auto sent = times.source_timestamp > 0 ? times.source_timestamp : received;
  const bool wrote = (recording_ || stopping_) && sent >= begin_.nanoseconds() &&
                     (recording_ || sent <= end_.nanoseconds());
  const auto & content = message->get_rcl_serialized_message();
  const double stamp = topic.stamped ? stampOf(content) : 0.0;
  topic.watch.take(stamp > 0.0 ? stamp : sent * 1e-9, sent * 1e-9, wrote);
  if (!wrote) {
    return;
  }
  quiet_ = 0;
  auto entry = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  /* the bytes stay in the message, which lives as long as the entry */
  entry->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
    const_cast<rcutils_uint8_array_t *>(&content), [message](rcutils_uint8_array_t *) {});
  entry->topic_name = topic.about.name;
  entry->recv_timestamp = received;
  entry->send_timestamp = sent;
  writer_.write(std::move(entry));
}

void RecorderNode::takeTheRest(Topic & topic)
{
  for (;;) {
    const auto message = std::make_shared<rclcpp::SerializedMessage>();
    rclcpp::MessageInfo info;
    if (!topic.subscription->take_serialized(*message, info)) {
      return;
    }
    take(topic, message, info);
  }
}

void RecorderNode::finish()
{
  if (++quiet_ > kQuiet) {
    finish_timer_->cancel();
    handOver();
  }
}

void RecorderNode::handOver()
{
  for (auto & [name, topic] : known_) {
    topic.watch.end(end_.seconds());
  }
  writer_.split_bagfile();
  report(closed_);
  stopping_ = false;
  std_msgs::msg::String msg;
  msg.data = closed_;
  closed_pub_->publish(msg);
}

void RecorderNode::report(const std::string & file) const
{
  std::ofstream text(std::filesystem::path(file).replace_extension(".yaml"));
  text << std::fixed << std::setprecision(4) << "start: " << begin_.seconds()
       << "\nduration: " << (end_ - begin_).seconds()
       << "\ntopics:" << (known_.empty() ? " {}" : "") << "\n";
  for (const auto & [name, topic] : known_) {
    const auto & watch = topic.watch;
    text << "  " << name << ": {type: " << topic.about.type << ", messages: " << watch.messages()
         << ", period: " << watch.period() << ", gap: " << watch.gap().length
         << ", gap_at: " << watch.gap().at << "}\n";
  }
}

}  // namespace horus_session

RCLCPP_COMPONENTS_REGISTER_NODE(horus_session::RecorderNode)
