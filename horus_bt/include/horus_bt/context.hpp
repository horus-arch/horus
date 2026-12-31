/**
 * @file context.hpp
 * @brief What a leaf of a tree can use: the ROS node, the devices, the nodes with calibrations, who gets a trigger, and
 *        a place to say why it failed or what went wrong.
 */

#ifndef HORUS_BT__CONTEXT_HPP_
#define HORUS_BT__CONTEXT_HPP_

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "behaviortree_cpp/tree_node.h"
#include "horus_bt/calibration_client.hpp"
#include "horus_bt/device_client.hpp"
#include "horus_bt/trigger_client.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_bt
{

/** @brief How long the leaves wait for a device or a driver, from the settings of the supervisor. */
struct Timeouts
{
  double position{0.05};    /**< a position that is not a number counts as the one before [s] */
  double joint_states{0.5}; /**< positions that came longer ago are not used [s] */
  double trigger{4.0};      /**< for a driver to answer that it gave the pulse [s] */
};

/**
 * @brief Shared by all leaves. Only the thread of the trees uses it, but for `recording`, calibrating() and the
 *        warnings.
 */
class Context
{
public:
  /**
   * @brief A context without devices.
   * @param node  The node that runs the trees. It owns the context, so the context does not keep it alive.
   */
  explicit Context(const rclcpp::Node::SharedPtr & node) : node_(node) {}

  /**
   * @brief The ROS node, to subscribe and to call.
   * @return The node. Do not store it in a leaf.
   */
  rclcpp::Node::SharedPtr node() const { return node_.lock(); }

  std::map<std::string, std::shared_ptr<DeviceClient>> devices; /**< by name */
  Timeouts timeouts;   /**< set before the trees are loaded */
  std::string problem; /**< why a leaf failed, for the operator; the last one counts */
  std::vector<std::string> triggers;  /**< full names of the services that give a trigger */
  std::atomic<bool> recording{false}; /**< the recorder writes a trial now */

  /**
   * @brief The client of the calibrations of a node, made the first time that a step names that node, and kept.
   * @param name  Fully qualified name of the node, e.g. /human/emg.
   * @return The client.
   */
  std::shared_ptr<CalibrationClient> calibrations(const std::string & name)
  {
    auto & client = calibrations_[name];
    if (!client) {
      client = std::make_shared<CalibrationClient>(node(), name);
    }
    return client;
  }

  /**
   * @brief The clients of `triggers`, made the first time that a step needs them, and kept.
   * @return One for each.
   */
  const std::vector<std::shared_ptr<TriggerClient>> & receivers()
  {
    while (receivers_.size() < triggers.size()) {
      receivers_.push_back(std::make_shared<TriggerClient>(node(), triggers[receivers_.size()]));
    }
    return receivers_;
  }

  /**
   * @brief Say that something went wrong for which the protocol does not stop. Any thread.
   * @param what  For the operator, and for the trial.
   */
  void warn(const std::string & what)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    warnings_.push_back(what);
  }

  /**
   * @brief What went wrong since the last forgetWarnings(). Any thread.
   * @return The warnings, in their order.
   */
  std::vector<std::string> warnings() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return warnings_;
  }

  /** @brief Another protocol starts: what went wrong before is over. Any thread. */
  void forgetWarnings()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    warnings_.clear();
  }

  /**
   * @brief Say that a step runs a calibration, or no longer does. The supervisor lists it, and that node allows it
   *        while the protocol runs.
   * @param name  `<node>/<calibration>`, e.g. /human/emg/mvc.
   * @param runs  Whether it runs.
   */
  void calibrating(const std::string & name, bool runs)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (runs) {
      calibrating_.insert(name);
    } else {
      calibrating_.erase(name);
    }
  }

  /**
   * @brief The calibrations that steps run now. Any thread.
   * @return Each as `<node>/<calibration>`, sorted.
   */
  std::vector<std::string> calibrating() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {calibrating_.begin(), calibrating_.end()};
  }

private:
  rclcpp::Node::WeakPtr node_; /**< runs the trees */
  std::map<std::string, std::shared_ptr<CalibrationClient>>
    calibrations_; /**< by fully qualified name of the node */
  std::vector<std::shared_ptr<TriggerClient>> receivers_; /**< in the order of `triggers` */
  mutable std::mutex mutex_;                              /**< for what follows */
  std::set<std::string> calibrating_;                     /**< what the steps calibrate now */
  std::vector<std::string> warnings_; /**< of the protocol that runs, or ran last */
};

/**
 * @brief The context, for a leaf.
 * @param config  Configuration of the leaf.
 * @return The context. It is the same in every subtree.
 */
inline std::shared_ptr<Context> context(const BT::NodeConfig & config)
{
  return config.blackboard->get<std::shared_ptr<Context>>("@context");
}

}  // namespace horus_bt

#endif  // HORUS_BT__CONTEXT_HPP_
