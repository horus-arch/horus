/**
 * @file calibrate.cpp
 * @brief The leaf Calibrate.
 */

#include <memory>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "horus_bt/context.hpp"
#include "leaf_settings.hpp"
#include "register_leaves.hpp"

namespace horus_bt
{

/**
 * @brief Runs a calibration of a node until it ends. While it runs, the supervisor lists it, and the node allows
 *        it although a protocol runs.
 *
 * `<Calibrate node="/human/emg" calibration="mvc" unit="right_rectus_femoris"/>`
 */
class Calibrate : public BT::StatefulActionNode
{
public:
  /**
   * @brief Check the settings, so that a wrong one is found when the tree is loaded.
   * @param name    Of the leaf.
   * @param config  Of the leaf.
   */
  Calibrate(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config), context_(context(config))
  {
    for (const char * port : {"node", "calibration"}) {
      if (config.input_ports.count(port) == 0) {
        throw std::invalid_argument(std::string("Calibrate needs ") + port + "=\"...\"");
      }
    }
    const auto node = config.input_ports.find("node");
    if (!isBlackboardPointer(node->second)) {
      client_ = context_->calibrations(
        node->second); /* now: its server is found before the protocol runs */
    }
  }

  /**
   * @brief The settings.
   * @return The ports.
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("node", "fully qualified name of the node, e.g. /human/emg"),
      BT::InputPort<std::string>("calibration", "name, from the settings of the node"),
      BT::InputPort<std::string>("unit", "one unit; without it, all of them")};
  }

  /**
   * @brief Say that the calibration runs, and ask for it.
   * @return RUNNING.
   */
  BT::NodeStatus onStart() override
  {
    run_.reset();
    node_ = getInput<std::string>("node").value();
    calibration_ = getInput<std::string>("calibration").value();
    unit_ = getInput<std::string>("unit").value_or("");
    client_ = context_->calibrations(node_);
    context_->calibrating(node_ + "/" + calibration_, true);
    asked_ = steady_.now();
    return onRunning();
  }

  /**
   * @brief Follow the calibration.
   * @return SUCCESS when it has a result, FAILURE when it has none.
   */
  BT::NodeStatus onRunning() override
  {
    using State = CalibrationRun::State;
    if (!run_) {
      if (!client_->ready()) {
        return waited() ? fail("there is no node " + node_) : BT::NodeStatus::RUNNING;
      }
      run_ = client_->run(calibration_, unit_);
    }
    switch (run_->state()) {
      case State::SENT:
        return waited() ? fail("no answer from " + node_) : BT::NodeStatus::RUNNING;
      case State::RUNNING:
        return BT::NodeStatus::RUNNING;
      case State::SUCCEEDED:
        return end(BT::NodeStatus::SUCCESS);
      case State::CANCELED:
        return fail("somebody cancelled it");
      case State::FAILED:
        break;
    }
    return fail(run_->message());
  }

  /** @brief Cancel the calibration: it ends without a result. */
  void onHalted() override
  {
    if (run_) {
      run_->cancel();
    }
    end(BT::NodeStatus::IDLE);
  }

private:
  /**
   * @brief Whether the node takes too long to answer.
   * @return True after kAnswer.
   */
  bool waited() { return (steady_.now() - asked_).seconds() > kAnswer; }

  /**
   * @brief Say that the calibration no longer runs, and forget it.
   * @param status  To return.
   * @return The same.
   */
  BT::NodeStatus end(BT::NodeStatus status)
  {
    context_->calibrating(node_ + "/" + calibration_, false);
    run_.reset();
    return status;
  }

  /**
   * @brief Fail, and say why.
   * @param why  For the operator.
   * @return FAILURE.
   */
  BT::NodeStatus fail(const std::string & why)
  {
    context_->problem = node_ + " " + calibration_ + ": " + why;
    if (run_) {
      run_->cancel();
    }
    return end(BT::NodeStatus::FAILURE);
  }

  std::shared_ptr<Context> context_;          /**< node and clients */
  std::shared_ptr<CalibrationClient> client_; /**< of the node */
  std::shared_ptr<CalibrationRun> run_;       /**< what it does now */
  std::string node_;                          /**< with the calibration */
  std::string calibration_;                   /**< name */
  std::string unit_;                          /**< empty for all */
  rclcpp::Clock steady_{RCL_STEADY_TIME};     /**< for the answers */
  rclcpp::Time asked_{0, 0, RCL_STEADY_TIME}; /**< the node, the last time */
};

void registerCalibrate(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<Calibrate>("Calibrate");
}

}  // namespace horus_bt
