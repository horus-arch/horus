/**
 * @file recorder_node.hpp
 * @brief Writes every message of the trials into recordings, with the writer of rosbag2.
 *
 * It listens to every topic from the start of the session, and writes only between `~/start` and
 * `~/stop`. What was sent between the two is written, also when it is handled later. At a stop it closes
 * the file, opens the next one, and says on `~/closed` which file it closed.
 *
 * Why not `ros2 bag record`: it gives each topic a queue as short as the one of its sender, mostly
 * 10 messages. That is 20 ms at 500 Hz: on a busy computer it loses messages, and says nothing. Here
 * no queue has a limit, and a file next to each recording says what is in it: how many messages of
 * each topic, and the longest time without one.
 */
#pragma once

#include <map>
#include <memory>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include "horus_session/topic_monitor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosbag2_cpp/writer.hpp"
#include "rosbag2_storage/topic_metadata.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace horus_session
{

/** @brief The recorder of a session: one file for each trial. */
class RecorderNode : public rclcpp::Node
{
public:
  /**
   * @brief Open the first file, and start to listen.
   * @param options  Options of the node.
   */
  explicit RecorderNode(const rclcpp::NodeOptions & options);

private:
  using Trigger = std_srvs::srv::Trigger;                           /**< start and stop */
  using Message = std::shared_ptr<const rclcpp::SerializedMessage>; /**< as it was sent */

  /** @brief A topic that is recorded. */
  struct Topic
  {
    rosbag2_storage::TopicMetadata about;                /**< its name, its type and who sends */
    bool stamped{false};                                 /**< a message begins with its time */
    rclcpp::QoS qos{rclcpp::KeepAll()};                  /**< how it is listened to */
    TopicMonitor watch;                                  /**< whether messages are missing */
    rclcpp::GenericSubscription::SharedPtr subscription; /**< of this topic */
  };

  /** @brief Find the topics that appeared, and those that somebody sends in another way now. */
  void look();

  /**
   * @brief Whether a topic is recorded.
   * @param name  Its name.
   * @return Whether the settings choose it, and do not leave it out.
   */
  bool wanted(const std::string & name) const;

  /**
   * @brief Listen to a topic. One that cannot be recorded is said once.
   * @param name     Its name.
   * @param type     The type of its messages.
   * @param senders  Who sends on it.
   * @param qos      How to listen, so that every sender is heard.
   */
  void listen(
    const std::string & name, const std::string & type,
    const std::vector<rclcpp::TopicEndpointInfo> & senders, const rclcpp::QoS & qos);

  /**
   * @brief Take a message, and write it when it was sent during a recording.
   * @param topic    Its topic.
   * @param message  The message.
   * @param info     When it was sent and received.
   */
  void take(Topic & topic, const Message & message, const rclcpp::MessageInfo & info);

  /**
   * @brief Take every message of a topic that still waits. The executor calls once for each message that
   *        comes from now on: those that waited before it knew the topic would stay, and hold back all others.
   * @param topic  The topic.
   */
  void takeTheRest(Topic & topic);

  /** @brief After a stop: hand the file over as soon as nothing of its time comes any more. */
  void finish();

  /** @brief Close the file, open the next one, and say which one it was and what is in it. */
  void handOver();

  /**
   * @brief Write next to a recording what is in it.
   * @param file  The recording.
   */
  void report(const std::string & file) const;

  std::vector<std::regex> topics_;       /**< the only topics that are recorded; none: all */
  std::vector<std::regex> not_recorded_; /**< topics that are always left out */
  std::map<std::string, Topic> known_;   /**< the topics that are recorded, by name */
  std::set<std::string> refused_;        /**< topics that cannot be recorded */

  bool recording_{false};      /**< between a start and a stop */
  bool stopping_{false};       /**< after a stop, until the file is handed over */
  rclcpp::Time begin_;         /**< start of the recording: what was sent before is not written */
  rclcpp::Time end_;           /**< its end, when it is stopping */
  int quiet_{0};               /**< looks in a row in which nothing of the recording came */
  std::string closed_;         /**< the file that the writer closed last */
  rosbag2_cpp::Writer writer_; /**< writes the files, in a thread of its own */

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr closed_pub_; /**< the file that was closed */
  rclcpp::Service<Trigger>::SharedPtr start_srv_;                  /**< record from now on */
  rclcpp::Service<Trigger>::SharedPtr stop_srv_;                   /**< end the recording */
  rclcpp::TimerBase::SharedPtr look_timer_;                        /**< for new topics */
  rclcpp::TimerBase::SharedPtr finish_timer_;                      /**< runs after a stop */
};

}  // namespace horus_session
