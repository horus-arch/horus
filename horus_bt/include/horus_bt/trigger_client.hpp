/**
 * @file trigger_client.hpp
 * @brief Asks a driver for one pulse on its sync output, for a step of a protocol.
 *
 * There is one client for each receiver for the whole life of the supervisor, shared by all trees: a new client would
 * first have to find its service. Nothing here blocks. The answers arrive in a callback group of their own, on the
 * executor of the node.
 */

#ifndef HORUS_BT__TRIGGER_CLIENT_HPP_
#define HORUS_BT__TRIGGER_CLIENT_HPP_

#include <future>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace horus_bt
{

/** @brief One receiver of the trigger: a service of a driver, e.g. /sensors/imus/send_trigger. */
class TriggerClient
{
public:
  /**
   * @brief Connect.
   * @param node  The node to use. Its executor must run callback groups in parallel.
   * @param name  Full name of the service, a std_srvs/Trigger.
   * @throws std::exception when it is no name of a service.
   */
  TriggerClient(const rclcpp::Node::SharedPtr & node, const std::string & name);

  /** @brief Wait for a shutdown that has begun, before the client goes (see horus_common/shutdown.hpp). */
  ~TriggerClient();

  TriggerClient(const TriggerClient &) = delete;             /**< it owns its client */
  TriggerClient & operator=(const TriggerClient &) = delete; /**< it owns its client */

  /**
   * @brief The receiver.
   * @return Full name of its service.
   */
  [[nodiscard]] const std::string & name() const { return name_; }

  /**
   * @brief Ask for the pulse.
   * @return Why there was none, once the driver answers; empty when it is out. Without the service: at once.
   */
  std::future<std::string> send();

private:
  rclcpp::Context::SharedPtr context_;                       /**< of the node */
  rclcpp::CallbackGroup::SharedPtr group_;                   /**< for the answers */
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_; /**< of the service */
  std::string name_;                                         /**< of the service */
};

}  // namespace horus_bt

#endif  // HORUS_BT__TRIGGER_CLIENT_HPP_
