/**
 * @file supervisor_node.hpp
 * @brief The node that holds the operating mode: who may move the devices now.
 *
 * It turns what arrives into events of ModeMachine, runs the tree of the mode, and tells everybody the mode and
 * which devices may move in it: those that the tree names. It never commands a joint, and the devices do not
 * depend on it to stop: when it goes silent, the safety controllers stop them.
 *
 * It switches no device itself: Devices asks the generator server of each, for example to start a device that failed
 * again, when the operator resets.
 *
 * Before something starts it also asks what only the start needs: that each device has the limits of the subject
 * (CalibrationMonitor), and that the session is ready to record a trial.
 *
 * Its callbacks and the end of a tree come from different threads, so one mutex guards the state. Nothing that runs
 * under it waits: requests to the trees and to the devices are only left behind.
 */

#ifndef HORUS_SUPERVISOR__SUPERVISOR_NODE_HPP_
#define HORUS_SUPERVISOR__SUPERVISOR_NODE_HPP_

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_bt/tree_runner.hpp"
#include "horus_msgs/msg/calibration_state.hpp"
#include "horus_msgs/msg/emergency_stop.hpp"
#include "horus_msgs/msg/session_state.hpp"
#include "horus_msgs/msg/stopped_nodes.hpp"
#include "horus_msgs/msg/supervisor_state.hpp"
#include "horus_msgs/srv/supervisor_command.hpp"
#include "horus_supervisor/calibration_monitor.hpp"
#include "horus_supervisor/devices.hpp"
#include "horus_supervisor/mode_machine.hpp"
#include "horus_supervisor/source_monitor.hpp"
#include "horus_supervisor/supervisor_node_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace horus_supervisor
{

/** @brief The supervisor of all devices. See the README for its modes. */
class SupervisorNode : public rclcpp::Node
{
public:
  /**
   * @brief Read the parameters and start to listen.
   * @param options  Options of the node.
   */
  explicit SupervisorNode(const rclcpp::NodeOptions & options);

private:
  using Command = horus_msgs::srv::SupervisorCommand; /**< request of the operator */

  /** @brief Load the trees. What is wrong keeps the supervisor in INIT. */
  void load();

  /** @brief Look at the sources and at the operator, and publish the state. */
  void check();

  /**
   * @brief Answer the operator.
   * @param request   What is wanted.
   * @param response  Whether it was done.
   * @return False when the answer comes later: a reset that first starts the devices again.
   */
  bool command(const Command::Request & request, Command::Response & response);

  /**
   * @brief End a reset that had to start the devices again, and answer the operator.
   * @param problem  Why it failed, empty when the devices work again.
   * @param tried    False when there was nothing to start again: then the reason of the stop is kept.
   */
  void endReset(const std::string & problem, bool tried = true);

  /**
   * @brief The problems of the sources and of the hardware of the devices.
   * @return The problems now.
   */
  Problems sources() const;

  /** @brief After a fault: put what a device says about itself, if it failed, in the reason of the stop. */
  void explain();

  /**
   * @brief Continue a reset that first has to start the devices again.
   * @param sources  The problems of the sources now.
   */
  void finishReset(const Problems & sources);

  /**
   * @brief Why a request cannot be done, apart from the mode.
   * @param request  What is wanted.
   * @return Text for the operator, empty when nothing is against it.
   */
  std::string objection(const Command::Request & request) const;

  /**
   * @brief Why a protocol cannot start: it, or its recovery, uses a name that does not exist.
   * @param protocol  Its name.
   * @return Text for the operator, empty when nothing is wrong that is known now.
   */
  std::string wrong(const std::string & protocol) const;

  /**
   * @brief Why a protocol cannot start now, apart from the mode.
   * @param request  COMMAND_START.
   * @return Text for the operator, empty when nothing is against it.
   */
  std::string againstProtocol(const Command::Request & request) const;

  /**
   * @brief Why a device cannot be moved now: it has no power, or not the limits of the subject.
   * @param device  Its name.
   * @return Text for the operator, empty when nothing is against it.
   */
  std::string againstDevice(const std::string & device) const;

  /**
   * @brief Why a trial that starts now would not be recorded.
   * @return Text for the operator, empty when the session is ready, or when nothing can start in this mode.
   */
  std::string againstRecording() const;

  /**
   * @brief Why a program cannot move devices now, apart from the mode.
   * @param request  COMMAND_PROGRAM.
   * @return Text for whoever asks, empty when nothing is against it.
   */
  std::string againstProgram(const Command::Request & request) const;

  /**
   * @brief What nobody may move the devices without, besides the critical sources.
   * @return What is missing, as text.
   */
  std::vector<std::string> missing() const;

  /**
   * @brief Handle an event: change the mode, and what runs in it.
   * @param event   What happened.
   * @param reason  Why, for people.
   * @param tree    For START: the protocol.
   * @return False when the mode does not allow it.
   */
  bool handle(Event event, const std::string & reason, const std::string & tree = "");

  /**
   * @brief Run a tree for this mode.
   * @param tree  Its name.
   */
  void run(const std::string & tree);

  /** @brief Publish the state. */
  void publish();

  /**
   * @brief The devices that may move now.
   * @return Those of the tree that runs, none in a mode without motion.
   */
  std::vector<std::string> mayMove() const;

  /**
   * @brief Switch a device or its actuators off or on, for the operator.
   * @param request  COMMAND_SWITCH_OFF, _SWITCH_ON, _ACTUATORS_OFF or _ACTUATORS_ON, with the device.
   * @return Why it is refused, empty when it is done or under way.
   */
  std::string switchDevice(const Command::Request & request);

  /**
   * @brief Whether an operator is there, or none is needed. While a protocol runs, the one who started it counts:
   *        a page that somebody forgot elsewhere does not.
   * @return True when the devices may move.
   */
  bool operatorConnected() const;

  /**
   * @brief Whether an operator has been there without a gap for long enough to start something. What was sent over
   *        a link that stood still arrives all at once when it comes back: an old start must not count then.
   * @param name  In its heartbeat; empty: any.
   * @return Why not, empty when it has.
   */
  std::string steady(const std::string & name) const;

  /**
   * @brief An emergency stop that is still pressed.
   * @return Its source, empty when none is.
   */
  std::string pressed() const;

  /** @brief An emergency stop said whether it is pressed. @param msg What it said. */
  void onButton(const horus_msgs::msg::EmergencyStop & msg);

  /**
   * @brief Time for the timeouts. It goes on when a simulation stands still.
   * @return [s].
   */
  double seconds() const;

  std::shared_ptr<supervisor_node::ParamListener> listener_; /**< reads the parameters */
  builtin_interfaces::msg::Time
    started_; /**< when it started: a device that stopped knows a new one by it */
  supervisor_node::Params params_; /**< parameters */

  std::mutex mutex_;                                     /**< guards what follows */
  ModeMachine machine_;                                  /**< the mode */
  SourceMonitor monitor_;                                /**< how the sources are */
  CalibrationMonitor calibrations_;                      /**< which calibrations have a result */
  std::optional<horus_msgs::msg::SessionState> session_; /**< what the session said last */
  double session_at_{0.0};                               /**< when that was [s] */
  Problems problems_;                                    /**< at the last check */
  std::string reason_;                                   /**< of the mode */
  std::uint8_t cause_{0}; /**< of the mode: one of SupervisorState::CAUSE_* */
  std::string tree_;      /**< that runs */
  std::map<std::string, horus_bt::Uses>
    uses_; /**< the names in each protocol and recovery, by the name of the tree */
  std::map<std::string, std::string>
    broken_;                 /**< why a tree cannot be built, by the name of the protocol */
  std::string load_problem_; /**< what still prevents the trees */
  /** @brief The heartbeat of one operator. */
  struct Heartbeat
  {
    double since{0.0}; /**< when it began, without a gap [s] */
    double last{0.0};  /**< the last one [s] */
  };

  /** @brief What one emergency stop said last. */
  struct Button
  {
    bool pressed{false}; /**< it stops the devices */
    double at{0.0};      /**< when it said so [s] */
  };

  std::map<std::string, Heartbeat> heartbeats_; /**< of each operator, by the name that it gives */
  std::string operator_;                        /**< who started the protocol that runs */
  std::vector<std::string>
    program_; /**< the devices that the program that runs moves; none: a protocol runs */
  std::map<std::string, Button> buttons_; /**< every emergency stop that spoke, by its source */
  double explain_until_{
    -1.0}; /**< a device may still say why it stopped until then, negative: not [s] */
  double reset_until_{
    -1.0}; /**< the devices must have answered by then, negative: no reset waits [s] */
  double settle_until_{-1.0}; /**< the sources must work again by then, negative: not started [s] */
  std::vector<std::shared_ptr<rmw_request_id_t>> resets_; /**< requests that wait for that reset */
  std::uint64_t run_{0}; /**< number of the tree, to ignore the end of an old one */

  rclcpp::Publisher<horus_msgs::msg::SupervisorState>::SharedPtr state_pub_; /**< the mode */
  rclcpp::Service<Command>::SharedPtr command_srv_;                          /**< the operator */
  rclcpp::Subscription<horus_msgs::msg::EmergencyStop>::SharedPtr
    estop_sub_;                                                          /**< the emergency stops */
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr heartbeat_sub_; /**< the operators */
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_sub_; /**< the sources */
  rclcpp::Subscription<horus_msgs::msg::StoppedNodes>::SharedPtr
    stopped_sub_; /**< the nodes that the operator stopped */
  rclcpp::Subscription<horus_msgs::msg::CalibrationState>::SharedPtr
    calibrations_sub_; /**< the calibrations of every node */
  rclcpp::Subscription<horus_msgs::msg::SessionState>::SharedPtr
    session_sub_;                            /**< the subject, and whether a trial is recorded */
  rclcpp::TimerBase::SharedPtr load_timer_;  /**< loads the trees, once */
  rclcpp::TimerBase::SharedPtr check_timer_; /**< checks and publishes */

  Devices devices_; /**< off, on, their actuators, and after a failure; guarded by mutex_ */

  std::shared_ptr<horus_bt::Context> context_;   /**< for the leaves, with the devices */
  std::unique_ptr<horus_bt::TreeRunner> runner_; /**< last, so that its thread ends first */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__SUPERVISOR_NODE_HPP_
