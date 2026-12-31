/**
 * @file device_client.cpp
 * @brief Implementation of DeviceClient.
 */

#include "horus_bt/device_client.hpp"

#include <cmath>
#include <limits>
#include <memory>

#include "horus_common/shutdown.hpp"

namespace horus_bt
{

/* -- DeviceClient ------------------------------------------------------------------------------ */

DeviceClient::DeviceClient(
  const rclcpp::Node::SharedPtr & node, const std::string & device, double position_timeout)
: context_(node->get_node_base_interface()->get_context()),
  group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
  node_(node),
  device_(device),
  position_timeout_(position_timeout)
{
  const std::string server = "/devices/" + device + "/generator_server/";
  behaviors_ = rclcpp_action::create_client<horus_msgs::action::ExecuteBehavior>(
    node, server + "execute_behavior", group_);
  trajectories_ =
    rclcpp_action::create_client<Trajectory>(node, server + "follow_joint_trajectory", group_);
  finish_ =
    node->create_client<std_srvs::srv::Trigger>(server + "finish", rclcpp::ServicesQoS(), group_);
}

DeviceClient::~DeviceClient()
{
  horus_common::awaitShutdown(context_);
}

bool DeviceClient::ready() const
{
  return behaviors_->action_server_is_ready();
}

std::shared_ptr<BehaviorRun> DeviceClient::run(
  const std::string & behavior, double speed, const std::map<std::string, double> & inputs)
{
  horus_msgs::action::ExecuteBehavior::Goal goal;
  goal.behavior = behavior;
  goal.speed = speed;
  for (const auto & [input, value] : inputs) {
    goal.inputs.push_back(input);
    goal.values.push_back(value);
  }
  return BehaviorRun::send(behaviors_, goal, "the generator server refused " + behavior);
}

std::future<bool> DeviceClient::finish()
{
  const auto answer = std::make_shared<std::promise<bool>>();
  if (finish_->service_is_ready()) {
    finish_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [answer](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        answer->set_value(future.get()->success);
      });
  } else {
    answer->set_value(false);
  }
  return answer->get_future();
}

void DeviceClient::cancelBefore(const rclcpp::Time & time)
{
  /* The server also cancels a goal of exactly the given time. In a simulation the clock moves in steps, and a new
   * goal can have the time of the stop. */
  const auto before = time - rclcpp::Duration::from_nanoseconds(1);
  if (behaviors_->action_server_is_ready()) {
    behaviors_->async_cancel_goals_before(before);
  }
  if (trajectories_->action_server_is_ready()) {
    trajectories_->async_cancel_goals_before(before);
  }
}

void DeviceClient::watch()
{
  std::lock_guard<std::mutex> once(
    watching_); /* trees are built by the thread of the trees and by commands */
  const auto node = node_.lock();
  if (joints_ || !node) {
    return;
  }
  rclcpp::SubscriptionOptions options;
  options.callback_group =
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  joints_ = node->create_subscription<sensor_msgs::msg::JointState>(
    "/devices/" + device_ + "/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState & msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      heard_at_ = std::chrono::steady_clock::now();
      for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
        const auto & joint = msg.name[i];
        const auto known = known_at_.find(joint);
        if (std::isfinite(msg.position[i])) {
          known_at_[joint] = heard_at_;
        } else if (known != known_at_.end() && heard_at_ - known->second <= position_timeout_) {
          continue; /* its driver could not read it in this cycle: it is where it was */
        }
        positions_[joint] = msg.position[i];
      }
      heard_ = true;
    },
    options);
}

std::map<std::string, double> DeviceClient::positions(double & age) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  age = heard_ ? std::chrono::duration<double>(std::chrono::steady_clock::now() - heard_at_).count()
               : std::numeric_limits<double>::infinity();
  return positions_;
}

}  // namespace horus_bt
