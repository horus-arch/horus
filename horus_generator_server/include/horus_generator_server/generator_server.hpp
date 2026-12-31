/**
 * @file generator_server.hpp
 * @brief The node that runs the behaviors of one device, and the only one that switches that device.
 *
 * One movement at a time. It comes from a behavior of the settings (ExecuteBehavior) or from a trajectory that
 * another program made (FollowJointTrajectory). A timer asks its generator for the commands at a fixed rate and
 * sends them by name to the safety controller. Without a movement nothing is sent.
 *
 * A new movement replaces the one that runs, and goes on from its last command without an end. Each reference says all
 * that the movement gives, so a command that only the old one gave, such as a stimulation, goes to its `on_idle` with
 * the first step of the new one.
 *
 * A movement can need controllers above the safety controller (BehaviorControllers). A movement whose values go to
 * the top of a cascade, such as a PID above a joint in torque, leaves a rest behind: the server goes on sending the
 * last positions, so the controllers keep the pose until the next movement, or until the device may not move any
 * more. Then each command goes to its `on_idle`, and the controllers are switched off. In a cascade a movement that
 * names some of the joints leaves the others at their last position, because the controller on top needs all. A value
 * that is no position, such as a torque, is never kept.
 *
 * The server also switches the hardware of the device and its actuators, and starts it again after a failure
 * (DeviceHardware), when the supervisor asks. The actuators go off by themselves when the device has been stopped for
 * long (StopTimer). So one node knows what the device does, and says it on ~/state.
 *
 * Every callback of this node runs in its default callback group, one after the other, so nothing is locked.
 */

#ifndef HORUS_GENERATOR_SERVER__GENERATOR_SERVER_HPP_
#define HORUS_GENERATOR_SERVER__GENERATOR_SERVER_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "control_msgs/msg/multi_dof_command.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_generator_core/generator.hpp"
#include "horus_generator_server/behavior_controllers.hpp"
#include "horus_generator_server/command_output.hpp"
#include "horus_generator_server/device_hardware.hpp"
#include "horus_generator_server/generator_server_parameters.hpp"
#include "horus_generator_server/switching_rules.hpp"
#include "horus_msgs/action/execute_behavior.hpp"
#include "horus_msgs/msg/behavior_inputs.hpp"
#include "horus_msgs/msg/device_state.hpp"
#include "horus_msgs/msg/emergency_stop.hpp"
#include "horus_msgs/msg/safety_state.hpp"
#include "horus_msgs/msg/supervisor_state.hpp"
#include "horus_msgs/srv/set_inputs.hpp"
#include "horus_msgs/srv/switch_device.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace horus_generator_server
{

/** @brief Runs the behaviors of one device, one at a time. */
class GeneratorServer : public rclcpp_lifecycle::LifecycleNode
{
public:
  /** @brief Result of a lifecycle transition. */
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Declare the parameters.
   * @param options  Options of the node.
   */
  explicit GeneratorServer(const rclcpp::NodeOptions & options);

  /** @brief Wait for a shutdown that has begun, before the action servers go (see horus_common/shutdown.hpp). */
  ~GeneratorServer() override;

  /**
   * @brief Load the generator of every behavior, so that a wrong setting is found before anything moves.
   * @param previous_state  Not used.
   * @return SUCCESS, or FAILURE when a setting is wrong.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Accept goals.
   * @param previous_state  Not used.
   * @return SUCCESS.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief End the movement and refuse new ones.
   * @param previous_state  Not used.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Forget the behaviors.
   * @param previous_state  Not used.
   * @return SUCCESS.
   */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief End the movement and close everything after a step that broke off in the middle.
   * @param previous_state  Passed on.
   * @return SUCCESS: the node is unconfigured, and can be configured again.
   */
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

private:
  using ExecuteBehavior = horus_msgs::action::ExecuteBehavior;                   /**< by name */
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;     /**< by points */
  using BehaviorGoal = rclcpp_action::ServerGoalHandle<ExecuteBehavior>;         /**< its goal */
  using TrajectoryGoal = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>; /**< its goal */
  using GeneratorPtr = std::shared_ptr<horus_generator_core::Generator>;         /**< a generator */
  using BehaviorInputs = horus_msgs::msg::BehaviorInputs; /**< what may be set */
  using SafetyState = horus_msgs::msg::SafetyState;   /**< whether a reference reaches the device */
  using SetInputs = horus_msgs::srv::SetInputs;       /**< to set it */
  using DeviceState = horus_msgs::msg::DeviceState;   /**< what the device does */
  using SwitchDevice = horus_msgs::srv::SwitchDevice; /**< its link and its actuators */
  using Trigger = std_srvs::srv::Trigger;             /**< to end a behavior well */
  using EmergencyStop = horus_msgs::msg::EmergencyStop;     /**< the button */
  using SupervisorState = horus_msgs::msg::SupervisorState; /**< who may move now */

  /** @brief The controllers above the safety controller that a movement needs. */
  struct Cascade
  {
    std::vector<std::string> controllers; /**< active while it runs */
    std::string output; /**< the one of them that takes its values; empty: the safety controller */
  };

  /** @brief How a movement ended. */
  enum class Outcome
  {
    SUCCEEDED, /**< it came to its end, or was asked to finish */
    CANCELED,  /**< somebody cancelled it */
    ABORTED    /**< it could not start or go on, or another one replaced it */
  };

  /** @brief The movement that runs, whichever action asked for it. */
  struct Movement
  {
    std::string name;                                         /**< for people */
    GeneratorPtr generator;                                   /**< makes it */
    std::function<bool()> canceling;                          /**< somebody asked to cancel it */
    std::function<void(double)> feedback;                     /**< tells the progress */
    std::function<void(Outcome, const std::string &)> finish; /**< tells the result */
    bool rest{false};    /**< it only keeps the pose where the movement `name` ended */
    bool allowed{false}; /**< the supervisor let it move at some time */
    std::optional<std::chrono::steady_clock::time_point>
      passed_at;          /**< when it reached the device last, or when it began to send */
    Cascade cascade;      /**< the controllers that it needs */
    CommandOutput output; /**< takes its values */
    horus_generator_core::JointCommands
      kept; /**< what the controller on top keeps for the joints that it does not name */
    std::uint64_t switching{0}; /**< the request for its controllers; 0 once they are switched */
    std::uint64_t checked_from{std::numeric_limits<
      std::uint64_t>::max()};            /**< first list of controllers asked after its switch */
    std::vector<std::string> inputs;     /**< what may be set while it runs, from its generator */
    std::vector<double> targets;         /**< where each input goes; NaN until it is set */
    double speed{1.0};                   /**< how fast, as a share of its own speed */
    std::map<std::string, double> given; /**< the inputs that it starts with */
  };

  /**
   * @brief Read which controllers the behaviors need, and connect to those that take values.
   * @return False when a setting is wrong; the reason is logged.
   */
  bool readControllers();

  /**
   * @brief The controllers of a behavior: its own, or else those of the device.
   * @param behavior  Its name.
   * @return The controllers, and the one that takes its values.
   */
  Cascade cascadeOf(const std::string & behavior) const;

  /**
   * @brief Run a behavior.
   * @param goal  Accepted goal.
   */
  void startBehavior(const std::shared_ptr<BehaviorGoal> & goal);

  /**
   * @brief Run a trajectory.
   * @param goal  Accepted goal.
   */
  void startTrajectory(const std::shared_ptr<TrajectoryGoal> & goal);

  /**
   * @brief Start a movement from where the joints are, in place of the one that runs.
   * @param movement  The new one.
   */
  void start(std::unique_ptr<Movement> movement);

  /** @brief One step of the movement. */
  void step();

  /**
   * @brief Take from the supervisor whether the device may move. A movement that may not any more ends at once: the
   *        safety controller lets nothing through until that end, not even the movement that replaces it.
   * @param msg  The mode, and the devices that may move in it.
   */
  void onSupervisor(const SupervisorState & msg);

  /**
   * @brief End the movement and tell the safety controller that it ended, or leave a rest behind.
   * @param outcome  How.
   * @param message  Why, for people.
   */
  void end(Outcome outcome, const std::string & message);

  /**
   * @brief Go on with the last positions of a movement that ended well, when a cascade takes them.
   * @param last  The movement.
   * @return False when there is nothing to keep, or the device keeps it by itself.
   */
  bool rest(const Movement & last);

  /** @brief Switch off the controllers of the behaviors: nothing runs. */
  void releaseControllers();

  /**
   * @brief Set inputs of the movement that runs: all, or none.
   * @param request   The inputs and their values.
   * @param response  Whether they were set, or why not.
   */
  void setInputs(const SetInputs::Request & request, SetInputs::Response & response);

  /**
   * @brief Ask the behavior that runs to end. It ends by itself, such as at the end of a stride, or now.
   * @param response  Whether it does, or why not.
   */
  void finish(Trigger::Response & response);

  /** @brief Say what the movement that runs takes, or that nothing does. */
  void publishInputs();

  /**
   * @brief Switch the hardware of the device, as the supervisor asks. What runs ends. The answer comes later.
   * @param header   Of the request, for the answer.
   * @param request  One of SwitchDevice::Request::COMMAND_*.
   */
  void switchDevice(
    const std::shared_ptr<rmw_request_id_t> & header, const SwitchDevice::Request & request);

  /** @brief Switch the actuators off when the safety controller has stopped the device for `off_after_stop`. */
  void switchOffAfterStop();

  /** @brief End the movement that runs when a controller that it does not name became active. */
  void checkWriters();

  /**
   * @brief Whether the safety controller has not let the movement reach the device for too long.
   * @return Text with what the safety controller does instead, empty when the movement reaches the device.
   */
  std::string refused();

  /**
   * @brief Refuse a speed above `max_speed_scale`.
   * @param speed  As a share of the speed of the settings.
   * @return Why not; empty when it is allowed.
   */
  std::string tooFast(double speed) const;

  /**
   * @brief Whether the safety controller says what it does.
   * @return False when nothing came lately.
   */
  bool safetySpeaks() const;

  /**
   * @brief Whether joint_states stopped: they came, and nothing came lately.
   * @return True when the joints are not known any more.
   */
  bool jointsStopped() const;

  /**
   * @brief Where the joints are: the measured state, and the last command for joints that move.
   * @return Position and velocity by name. Empty for a device without joints.
   * @throws std::runtime_error when joint_states never came, or stopped.
   */
  horus_generator_core::JointStates jointsNow() const;

  /**
   * @brief What the device does now.
   * @return The state, and why.
   */
  DeviceState state() const;

  /**
   * @brief Say on ~/state what the device does, and on /diagnostics whether that is an error. When something of the
   *        device went silent, ask why.
   */
  void report();

  /** @brief Tell the safety controller that the movement ended: a reference without names. */
  void sendEnd();

  /**
   * @brief Send commands to the safety controller, and those that the output of the movement takes to it. When
   *        the output takes them all, the safety controller hears the joints without values: the behavior lives.
   * @param commands  By joint. Empty while a behavior waits for its first input: then it only says that it lives.
   */
  void send(const horus_generator_core::JointCommands & commands);

  /* -- Settings -------------------------------- */
  std::shared_ptr<generator_server::ParamListener> listener_; /**< reads them */
  OnSetParametersCallbackHandle::SharedPtr
    speed_check_;                   /**< refuses a speed_scale that is too high */
  generator_server::Params params_; /**< the values */
  pluginlib::ClassLoader<horus_generator_core::Generator> loader_; /**< loads generators */
  std::unordered_map<std::string, GeneratorPtr> behaviors_;        /**< by name */
  std::unordered_map<std::string, rclcpp::Publisher<control_msgs::msg::MultiDOFCommand>::SharedPtr>
    outputs_; /**< by controller, for the behaviors that name one as output */

  /* -- State ----------------------------------- */
  std::unique_ptr<Movement> movement_;          /**< that runs, if any */
  horus_generator_core::JointStates commanded_; /**< last command of the movement */
  horus_generator_core::Measurements measured_; /**< what the device measured last */
  std::unordered_map<std::string, std::chrono::steady_clock::time_point>
    position_at_; /**< when the position of each joint was a number the last time */
  std::unordered_map<std::string, double> sent_; /**< last value of each command of the movement */
  bool allowed_{false};                          /**< the supervisor lets the device move now */
  bool emergency_stop_{false};                   /**< the supervisor keeps everything stopped */
  int wait_{0}; /**< steps left without a command, so that the safety controller sees the end */
  std::optional<std::chrono::steady_clock::time_point>
    joints_at_;                                 /**< last joint_states, if any came */
  rclcpp::Time stepped_at_{0, 0, RCL_ROS_TIME}; /**< time of the last step */
  std::uint64_t switches_{0};                   /**< requests to switch controllers so far */

  /* -- The device ------------------------------ */
  std::unique_ptr<BehaviorControllers> controllers_; /**< above the safety controller */
  std::unique_ptr<DeviceHardware> hardware_;         /**< its link and its actuators */
  StopTimer stop_timer_;                             /**< when a stop switches the actuators off */
  std::string actuators_off_; /**< why they went off by themselves, for people */

  /* -- ROS ------------------------------------- */
  rclcpp::Publisher<control_msgs::msg::DynamicJointState>::SharedPtr
    reference_pub_; /**< commands */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_; /**< health */
  rclcpp::TimerBase::SharedPtr
    report_timer_; /**< reports at a fixed rate, also when a simulation waits */
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_; /**< robot */
  rclcpp::Subscription<SafetyState>::SharedPtr safety_sub_; /**< the safety controller */
  SafetyState safety_;                                      /**< what it said last */
  std::optional<std::chrono::steady_clock::time_point>
    safety_at_; /**< when; none: it has not spoken yet */
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr
    values_sub_; /**< every value that the device reports */
  rclcpp::Publisher<BehaviorInputs>::SharedPtr inputs_pub_; /**< what may be set; latched */
  rclcpp::Service<SetInputs>::SharedPtr inputs_server_;     /**< to set it */
  rclcpp::Service<Trigger>::SharedPtr finish_server_;       /**< to end it well */
  rclcpp_action::Server<ExecuteBehavior>::SharedPtr behavior_server_;         /**< by name */
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr trajectory_server_; /**< by points */
  rclcpp::TimerBase::SharedPtr timer_;                                        /**< the steps */
  rclcpp::Publisher<DeviceState>::SharedPtr state_pub_;                       /**< ~/state */
  rclcpp::Service<SwitchDevice>::SharedPtr switch_server_;          /**< link and actuators */
  rclcpp::Subscription<EmergencyStop>::SharedPtr estop_sub_;        /**< every button */
  rclcpp::Subscription<SupervisorState>::SharedPtr supervisor_sub_; /**< the mode */
};

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__GENERATOR_SERVER_HPP_
