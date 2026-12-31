/**
 * @file trigger_client.cpp
 * @brief Implementation of TriggerClient.
 */

#include "horus_bt/trigger_client.hpp"

#include <memory>

#include "horus_common/shutdown.hpp"

namespace horus_bt
{

TriggerClient::TriggerClient(const rclcpp::Node::SharedPtr & node, const std::string & name)
: context_(node->get_node_base_interface()->get_context()),
  group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
  client_(node->create_client<std_srvs::srv::Trigger>(name, rclcpp::ServicesQoS(), group_)),
  name_(name)
{
}

TriggerClient::~TriggerClient()
{
  horus_common::awaitShutdown(context_);
}

std::future<std::string> TriggerClient::send()
{
  const auto answer = std::make_shared<std::promise<std::string>>();
  if (client_->service_is_ready()) {
    client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [answer](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        const auto & said = *future.get();
        const std::string why = said.message.empty() ? "it does not say why" : said.message;
        answer->set_value(said.success ? "" : why);
      });
  } else {
    answer->set_value("there is no such service");
  }
  return answer->get_future();
}

}  // namespace horus_bt
