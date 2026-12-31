/**
 * @file calibration_client.hpp
 * @brief Asks a node with calibrations to run one, for a step of a protocol.
 *
 * There is one client per node for the whole life of the supervisor, shared by all trees: a new client would first
 * have to find its server. Nothing here blocks. The answers arrive in a callback group of their own, on the
 * executor of the node.
 */

#ifndef HORUS_BT__CALIBRATION_CLIENT_HPP_
#define HORUS_BT__CALIBRATION_CLIENT_HPP_

#include <memory>
#include <string>

#include "horus_bt/action_run.hpp"
#include "horus_msgs/action/calibrate.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_bt
{

/** @brief One calibration that was asked for. */
using CalibrationRun = ActionRun<horus_msgs::action::Calibrate>;

/** @brief The calibrations of one node, e.g. /human/emg. */
class CalibrationClient
{
public:
  /**
   * @brief Connect.
   * @param node  The node to use. Its executor must run callback groups in parallel.
   * @param name  Fully qualified name of the node with calibrations: its action is `<name>/calibrate`.
   */
  CalibrationClient(const rclcpp::Node::SharedPtr & node, const std::string & name);

  /** @brief Wait for a shutdown that has begun, before the client goes (see horus_common/shutdown.hpp). */
  ~CalibrationClient();

  CalibrationClient(const CalibrationClient &) = delete;             /**< it owns its client */
  CalibrationClient & operator=(const CalibrationClient &) = delete; /**< it owns its client */

  /**
   * @brief Whether the node is there.
   * @return True when it can take a calibration.
   */
  [[nodiscard]] bool ready() const;

  /**
   * @brief Ask for a calibration.
   * @param calibration  Its name, from the settings of the node.
   * @param unit         One unit, or empty for all of them.
   * @return The run, to follow and to cancel.
   */
  std::shared_ptr<CalibrationRun> run(const std::string & calibration, const std::string & unit);

private:
  rclcpp::Context::SharedPtr context_;       /**< of the node */
  rclcpp::CallbackGroup::SharedPtr group_;   /**< for the answers */
  CalibrationRun::Client::SharedPtr client_; /**< the action */
  std::string name_;                         /**< of the node with calibrations */
};

}  // namespace horus_bt

#endif  // HORUS_BT__CALIBRATION_CLIENT_HPP_
