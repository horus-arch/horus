/**
 * @file device_link.cpp
 * @brief Implementation of DeviceLink.
 */

#include "horus_supervisor/device_link.hpp"

#include <algorithm>
#include <chrono>
#include <memory>

namespace horus_supervisor
{

namespace
{
constexpr std::chrono::milliseconds kSilent{500}; /**< its state comes at 10 Hz */
}  // namespace

DeviceLink::DeviceLink(rclcpp::Node & node, const std::string & device)
{
  const std::string server = "/devices/" + device + "/generator_server/";
  state_sub_ =
    node.create_subscription<State>(server + "state", rclcpp::QoS(1), [this](const State & msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = msg;
      heard_ = true;
      heard_at_ = std::chrono::steady_clock::now();
    });
  client_ = node.create_client<Switch>(server + "switch_device");
}

DeviceLink::Known DeviceLink::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!heard_) {
    return {"its generator server has not spoken yet", ""};
  }
  if (std::chrono::steady_clock::now() - heard_at_ > kSilent) {
    return {
      "its generator server is silent",
      ""}; /* nobody starts; for how long is a matter of /diagnostics */
  }
  switch (state_.state) {
    case State::STATE_STARTING:
      return {state_.reason, ""};
    case State::STATE_FAILED:
      return {"", state_.reason};
    default:
      return {};
  }
}

bool DeviceLink::heard() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return heard_;
}

bool DeviceLink::lacks(const std::string & behavior) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto & names = state_.behaviors;
  return heard_ && std::find(names.begin(), names.end(), behavior) == names.end();
}

DeviceSwitch::Said DeviceLink::said() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!heard_) {
    return DeviceSwitch::Said::NOTHING;
  }
  switch (state_.state) {
    case State::STATE_READY:
    case State::STATE_MOVING:
    case State::STATE_STOPPED:
      return DeviceSwitch::Said::WORKS;
    case State::STATE_ACTUATORS_OFF:
      return DeviceSwitch::Said::ACTUATORS_OFF;
    case State::STATE_OFF:
      return DeviceSwitch::Said::OFF;
    case State::STATE_FAILED:
      return DeviceSwitch::Said::FAILED;
    default:
      return DeviceSwitch::Said::NOTHING; /* it starts */
  }
}

void DeviceLink::ask(std::uint8_t command)
{
  std::uint64_t asked = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    asked = ++asked_;
    changed_ = false;
    busy_ = client_->service_is_ready();
    problem_ = busy_ ? "" : "its generator server does not answer";
    if (!busy_) {
      return;
    }
  }
  auto request = std::make_shared<Switch::Request>();
  request->command = command;
  client_->async_send_request(
    request, [this, asked, command](rclcpp::Client<Switch>::SharedFuture future) {
      const auto & answer = *future.get();
      std::lock_guard<std::mutex> lock(mutex_);
      if (asked != asked_) {
        return;
      }
      busy_ = false;
      changed_ = answer.changed;
      problem_ = answer.message;
      if (answer.success) {
        /* the state that says so may still be on its way */
        state_.state = command == Switch::Request::COMMAND_OFF ? State::STATE_OFF
                       : command == Switch::Request::COMMAND_ACTUATORS_OFF
                         ? State::STATE_ACTUATORS_OFF
                         : State::STATE_STARTING;
        state_.reason = "it has just been started";
      }
    });
}

void DeviceLink::forget()
{
  std::lock_guard<std::mutex> lock(mutex_);
  ++asked_;
  busy_ = false;
}

bool DeviceLink::busy() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return busy_;
}

bool DeviceLink::changed() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return changed_;
}

std::string DeviceLink::problem() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return problem_;
}

}  // namespace horus_supervisor
