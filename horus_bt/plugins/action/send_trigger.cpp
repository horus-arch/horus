/**
 * @file send_trigger.cpp
 * @brief The leaf SendTrigger.
 */

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "horus_bt/context.hpp"
#include "leaf_settings.hpp"
#include "register_leaves.hpp"

namespace horus_bt
{

/**
 * @brief Sends a trigger to every receiver that the setup names, all at the same moment, and waits until each pulse is
 *        out. It lines up the trial with the recordings of other systems, so it waits first until the trial is recorded.
 *        A pulse that fails is a warning, which the trial keeps too: the protocol goes on.
 *
 * `<SendTrigger/>`
 */
class SendTrigger : public BT::StatefulActionNode
{
public:
  /**
   * @brief Find the receivers now, so that they are known when the protocol runs.
   * @param name    Of the leaf.
   * @param config  Of the leaf.
   */
  SendTrigger(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config), context_(context(config))
  {
    context_->receivers();
  }

  /**
   * @brief The settings.
   * @return None.
   */
  static BT::PortsList providedPorts() { return {}; }

  /**
   * @brief Begin.
   * @return RUNNING, or SUCCESS when nobody gets it.
   */
  BT::NodeStatus onStart() override
  {
    answers_.clear();
    sent_ = false;
    asked_ = steady_.now();
    if (context_->receivers().empty()) {
      warn("nobody gets it: `triggers` of the supervisor is empty");
      return BT::NodeStatus::SUCCESS;
    }
    return onRunning();
  }

  /**
   * @brief Send it once the trial is recorded, and wait for the answers.
   * @return SUCCESS when all answered, or took too long.
   */
  BT::NodeStatus onRunning() override
  {
    if (!sent_) {
      if (!context_->recording && !waited(kAnswer)) {
        return BT::NodeStatus::RUNNING;
      }
      if (!context_->recording) {
        warn("no trial is recorded: it is sent all the same");
      }
      for (const auto & receiver : context_->receivers()) {
        answers_.emplace(receiver->name(), receiver->send());
      }
      sent_ = true;
      asked_ = steady_.now();
    }
    for (auto it = answers_.begin(); it != answers_.end();) {
      if (it->second.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        ++it;
        continue;
      }
      if (const auto why = it->second.get(); !why.empty()) {
        warn("none from " + it->first + ": " + why);
      }
      it = answers_.erase(it);
    }
    if (!answers_.empty() && !waited(context_->timeouts.trigger)) {
      return BT::NodeStatus::RUNNING;
    }
    for (const auto & [receiver, answer] : answers_) {
      warn("none from " + receiver + ": it does not answer");
    }
    answers_.clear();
    return BT::NodeStatus::SUCCESS;
  }

  /** @brief Wait for nobody any more. A pulse that was asked for still goes out. */
  void onHalted() override { answers_.clear(); }

private:
  /**
   * @brief Whether it takes too long.
   * @param longest  The longest wait [s].
   * @return True after it. It uses the real clock: a simulation may stand still.
   */
  bool waited(double longest) { return (steady_.now() - asked_).seconds() > longest; }

  /**
   * @brief Say what went wrong.
   * @param what  For the operator, and for the trial.
   */
  void warn(const std::string & what)
  {
    context_->warn("trigger: " + what);
    RCLCPP_WARN(context_->node()->get_logger(), "trigger: %s", what.c_str());
  }

  std::shared_ptr<Context> context_;                        /**< the receivers */
  std::map<std::string, std::future<std::string>> answers_; /**< that did not come yet */
  bool sent_{false};                                        /**< it was sent */
  rclcpp::Clock steady_{RCL_STEADY_TIME};                   /**< for the waits */
  rclcpp::Time asked_{0, 0, RCL_STEADY_TIME};               /**< since when it waits */
};

void registerSendTrigger(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<SendTrigger>("SendTrigger");
}

}  // namespace horus_bt
