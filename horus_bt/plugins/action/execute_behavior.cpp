/**
 * @file execute_behavior.cpp
 * @brief The leaf ExecuteBehavior.
 */

#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "horus_bt/context.hpp"
#include "leaf_settings.hpp"
#include "register_leaves.hpp"

namespace horus_bt
{

namespace
{
constexpr double kFinish = 1.0; /**< the same, when it is asked to finish a behavior [s] */
constexpr char kInputs[] = "inputs=\"<input>=<value> ...\""; /**< a setting of ExecuteBehavior */
}  // namespace

/**
 * @brief Runs a behavior of a device until it ends, or for a time. After that time it asks the behavior to finish, and
 *        waits for its end: a walk completes its stride. One that cannot be asked is cancelled.
 *
 * `<ExecuteBehavior behavior="walk" duration="10" speed="0.6"/>`
 */
class ExecuteBehavior : public BT::StatefulActionNode
{
public:
  /**
   * @brief Check the settings, so that a wrong one is found when the tree is loaded.
   * @param name    Of the leaf.
   * @param config  Of the leaf.
   */
  ExecuteBehavior(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    context_(context(config)),
    clock_(context_->node()->get_clock())
  {
    if (config.input_ports.count("behavior") == 0) {
      throw std::invalid_argument("ExecuteBehavior needs behavior=\"...\"");
    }
    const auto device = config.input_ports.find("device");
    if (device == config.input_ports.end() || !isBlackboardPointer(device->second)) {
      static_cast<void>(client());
    }
    const auto duration = config.input_ports.find("duration");
    if (duration != config.input_ports.end() && !isBlackboardPointer(duration->second)) {
      readDuration();
    }
    const auto written = [&config](const char * port) {
      const auto found = config.input_ports.find(port);
      return found != config.input_ports.end() && !isBlackboardPointer(found->second);
    };
    readValues(written("speed"), written("inputs"));
  }

  /**
   * @brief The settings.
   * @return The ports.
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("behavior", "name, from the generator server of the device"),
      BT::InputPort<double>(
        "duration", "after this time [s] it ends when it is ready; without it, when it ends"),
      BT::InputPort<double>("speed", "a share of its own speed: 0.5 is half as fast"),
      BT::InputPort<std::string>(
        "inputs", "<input>=<value>, separated by spaces: what it starts with, such as a level"),
      BT::InputPort<std::string>("device", "name; not needed when there is only one")};
  }

  /**
   * @brief Ask for the behavior.
   * @return RUNNING. A setting that is wrong is an error, which ends the whole tree.
   */
  BT::NodeStatus onStart() override
  {
    run_.reset();
    moving_since_.reset();
    behavior_ = getInput<std::string>("behavior").value();
    readDuration();
    readValues(true, true);
    device_ = client();
    asked_ = steady_.now();
    return onRunning();
  }

  /**
   * @brief Follow the behavior.
   * @return SUCCESS when it is done, also after its time, FAILURE when it failed.
   */
  BT::NodeStatus onRunning() override
  {
    using State = BehaviorRun::State;
    if (!run_) {
      if (!device_->ready()) {
        return waited() ? fail("there is no generator server") : BT::NodeStatus::RUNNING;
      }
      run_ = device_->run(behavior_, speed_, inputs_);
    }
    const auto now = clock_->now();
    switch (run_->state()) {
      case State::SENT:
        return waited() ? fail("no answer from the generator server") : BT::NodeStatus::RUNNING;
      case State::RUNNING:
        if (!moving_since_) {
          moving_since_ = now;
        }
        if (canceled_) {
          return waited() ? fail("it does not end") : BT::NodeStatus::RUNNING;
        }
        if (duration_ && (now - *moving_since_).seconds() >= *duration_) {
          finish();
        }
        return BT::NodeStatus::RUNNING;
      case State::SUCCEEDED:
        return end(BT::NodeStatus::SUCCESS);
      case State::CANCELED:
        return canceled_ ? end(BT::NodeStatus::SUCCESS) : fail("somebody cancelled it");
      case State::FAILED:
        break;
    }
    return fail(run_->message());
  }

  /** @brief Cancel the behavior. */
  void onHalted() override
  {
    if (run_) {
      run_->cancel();
    }
    end(BT::NodeStatus::IDLE);
  }

private:
  /**
   * @brief Its time is over: ask it to finish, once. When it is refused, or nobody answers, cancel it. In both cases
   *        the leaf waits for its end, so that the next one starts from a device that no behavior moves.
   */
  void finish()
  {
    if (!finishing_) {
      finishing_ = true;
      asked_ = steady_.now();
      answer_ = device_->finish();
    }
    if (!answer_.valid()) {
      return; /* it was agreed: how long that takes is a matter of the behavior */
    }
    const bool answered = answer_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    if (answered && answer_.get()) {
      return;
    }
    if (answered || (steady_.now() - asked_).seconds() > kFinish) {
      canceled_ = true;
      asked_ = steady_.now();
      run_->cancel();
    }
  }

  /**
   * @brief Read how long the behavior runs.
   * @throws std::exception when it is not a positive number.
   */
  void readDuration()
  {
    duration_.reset();
    if (config().input_ports.count("duration") > 0) {
      duration_ = getInput<double>("duration").value();
      if (!(*duration_ > 0.0)) {
        throw std::invalid_argument("the duration of a behavior must be positive");
      }
    }
  }

  /**
   * @brief Read the speed and the values that the behavior starts with.
   * @param speed   Whether to read the speed.
   * @param inputs  Whether to read the values.
   * @throws std::exception when one is wrong.
   */
  void readValues(bool speed, bool inputs)
  {
    speed_ = 0.0;
    inputs_.clear();
    if (speed && config().input_ports.count("speed") > 0) {
      speed_ = getInput<double>("speed").value();
      if (!(speed_ > 0.0) || !std::isfinite(speed_)) {
        throw std::invalid_argument("the speed of a behavior must be positive");
      }
    }
    if (inputs && config().input_ports.count("inputs") > 0) {
      inputs_ = readNumbers(getInput<std::string>("inputs").value(), "ExecuteBehavior", kInputs);
    }
  }

  /**
   * @brief The device of the leaf.
   * @return Its client.
   * @throws std::invalid_argument when it is not clear which one.
   */
  [[nodiscard]] std::shared_ptr<DeviceClient> client() const
  {
    return deviceOf(*context_, getInput<std::string>("device"), "ExecuteBehavior");
  }

  /**
   * @brief Whether the server takes too long.
   * @return True after kAnswer. It uses the real clock: a simulation may stand still.
   */
  bool waited() { return (steady_.now() - asked_).seconds() > kAnswer; }

  /**
   * @brief Forget the run.
   * @param status  To return.
   * @return The same.
   */
  BT::NodeStatus end(BT::NodeStatus status)
  {
    run_.reset();
    finishing_ = false;
    canceled_ = false;
    return status;
  }

  /**
   * @brief Fail, and say why.
   * @param why  For the operator.
   * @return FAILURE.
   */
  BT::NodeStatus fail(const std::string & why)
  {
    context_->problem = behavior_ + ": " + why;
    if (run_) {
      run_->cancel();
    }
    return end(BT::NodeStatus::FAILURE);
  }

  std::shared_ptr<Context> context_;          /**< node and devices */
  rclcpp::Clock::SharedPtr clock_;            /**< of the node, also in a simulation */
  std::shared_ptr<DeviceClient> device_;      /**< that moves */
  std::shared_ptr<BehaviorRun> run_;          /**< what it does now */
  std::string behavior_;                      /**< name */
  double speed_{0.0};                         /**< a share of its own speed; 0: its own */
  std::map<std::string, double> inputs_;      /**< what it starts with */
  std::optional<double> duration_;            /**< [s] */
  std::optional<rclcpp::Time> moving_since_;  /**< when the server accepted it */
  bool finishing_{false};                     /**< its time is over: it was asked to finish */
  std::future<bool> answer_;                  /**< to that; valid until it has been read */
  bool canceled_{false};                      /**< it did not finish: the leaf cancelled it */
  rclcpp::Clock steady_{RCL_STEADY_TIME};     /**< for the answers */
  rclcpp::Time asked_{0, 0, RCL_STEADY_TIME}; /**< the server, the last time */
};

void registerExecuteBehavior(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<ExecuteBehavior>("ExecuteBehavior");
}

}  // namespace horus_bt
