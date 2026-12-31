/**
 * @file safety_controller.hpp
 * @brief The last controller before the hardware: idle, following the reference, or stopped.
 *
 * It is the only controller that claims the command interfaces of the device. SafetyState decides what to
 * do; this class brings it what arrived and writes the result to the device. It treats every command in the
 * same way, a joint or not: see device_command.hpp. It has no control of its own: what makes a joint stiff or soft is
 * in the device, in a behavior, or in a controller above.
 *
 * The callbacks run in the node's thread and only leave data behind (a box, atomics). The control loop
 * picks it up without waiting, so a slow or dead node never delays it.
 */

#ifndef HORUS_CONTROL__SAFETY_CONTROLLER__SAFETY_CONTROLLER_HPP_
#define HORUS_CONTROL__SAFETY_CONTROLLER__SAFETY_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_control/safety_controller/device_command.hpp"
#include "horus_control/safety_controller/joint_monitor.hpp"
#include "horus_control/safety_controller/reference_interfaces.hpp"
#include "horus_control/safety_controller/safety_state.hpp"
#include "horus_control/safety_controller/subject_limits.hpp"
#include "horus_control/safety_controller_parameters.hpp"
#include "horus_msgs/msg/emergency_stop.hpp"
#include "horus_msgs/msg/safety_state.hpp"
#include "horus_msgs/msg/supervisor_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"

namespace horus_control
{

/** @brief ros2_control controller that keeps a device safe. See the README for its rules. */
class SafetyController : public controller_interface::ChainableControllerInterface
{
public:
  /**
   * @brief Declare the parameters.
   * @return SUCCESS, or ERROR if a parameter is not valid, or when the settings give the controller a rate or a
   *         thread of its own: it runs in every cycle of the control loop.
   */
  controller_interface::CallbackReturn on_init() override;

  /**
   * @brief The command interfaces to claim.
   * @return The commands of the settings.
   */
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  /**
   * @brief The state interfaces to read.
   * @return The position of every joint that is commanded in position, and the position and the torque of every
   *         commanded joint whose description gives them, to watch it. Empty before the controller is configured.
   */
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  /**
   * @brief Read the parameters and subscribe to the reference, the supervisor and the emergency stop.
   * @param previous_state  Not used.
   * @return SUCCESS, or ERROR if the settings of a command are refused.
   */
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Leave the device at rest: a joint in position keeps its pose, and every other command does its `on_stop`.
   *        A velocity or a torque that keeps its value becomes zero, because from now on nobody watches the joint.
   * @param previous_state  Not used.
   * @return SUCCESS.
   */
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Begin with the joints where they are, and every other command as its settings say. A stop that was not
   *        reset stays. When a controller above is switched, this one is off for less than a cycle: then every command
   *        that keeps its value has the one from before. If the device moved with that controller, it stops.
   * @param previous_state  Not used.
   * @return SUCCESS, or FAILURE if the position of a joint is not known.
   */
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  /**
   * @brief Nothing to prepare: the reference arrives in on_configure's subscription.
   * @param time    Not used.
   * @param period  Not used.
   * @return OK.
   */
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * @brief One control cycle: decide, then write every command.
   * @param time    Of this cycle.
   * @param period  Time since the last cycle.
   * @return OK.
   */
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  /**
   * @brief Offer an interface per command, for a controller that computes the command itself.
   * @return `<name>/<interface>` for every command.
   */
  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list()
    override;

  /**
   * @brief Another controller starts or stops writing the command.
   * @param chained_mode  True when it starts.
   * @return True: allowed at any time, because the safety state does not depend on it.
   */
  bool on_set_chained_mode(bool chained_mode) override;

private:
  /** @brief The last message of the generation layer. */
  struct ReferenceData
  {
    std::vector<double> values; /**< one per command, NaN when the message did not name it */
    bool end{false};            /**< the behavior ended */
    std::uint64_t count{0};     /**< messages received, to see that a new one arrived */
    std::uint64_t ends{0}; /**< ends received, so that a value right after one cannot hide it */
  };

  /** @brief What the description of the device and the settings say about the commands. */
  struct Described
  {
    std::vector<DeviceCommand> commands; /**< in the order of the settings */
    JointLimits limits;                  /**< of the joints, by name */
    std::set<std::string> measured; /**< `<joint>/<interface>` that the description gives to read */
  };

  /**
   * @brief Read the settings and the description of the device.
   * @return The commands, and what they were made from.
   * @throws std::exception with the reason when a command is refused.
   */
  Described describe();

  /**
   * @brief Make the commands from the settings and from the limits of the joints in the URDF.
   * @return False if a command is refused; the reason is logged.
   */
  bool readCommands();

  /**
   * @brief What a sensor says.
   * @param place  In states_.
   * @return The value, NaN when it is not known.
   */
  double read(std::size_t place) const;

  /**
   * @brief Check a reference and leave it for the control loop. A wrong one is ignored.
   * @param msg  Values by name and interface; without names it means that the behavior ended.
   */
  void onReference(const control_msgs::msg::DynamicJointState & msg);

  /**
   * @brief Collect what arrived since the last cycle.
   * @param period  Time since the last cycle [s].
   * @return The inputs of SafetyState.
   */
  SafetyInputs readInputs(double period);

  /**
   * @brief The state of the device changed: a position goes on from where its joint is, if that is elsewhere, and a
   *        movement that begins is watched from here on.
   * @param state  The new one.
   */
  void begin(SafetyState::State state);

  /** @brief Read the joints that are watched, and give the watch their ranges with the limits of the subject. */
  void look();

  /**
   * @brief Look at one cycle of a movement.
   * @param period  Time since the last cycle [s].
   * @return The rule that was broken, or none.
   */
  Reason watch(double period);

  /**
   * @brief Publish what was written to the device, 100 times per second.
   * @param time    Of this cycle.
   * @param period  Time since the last cycle [s].
   */
  void publishCommands(const rclcpp::Time & time, double period);

  /** @brief Publish the state on /diagnostics and on ~/state. */
  void publishDiagnostics();

  /** @brief A joint whose position or torque is watched. */
  struct Watched
  {
    std::size_t command{0}; /**< one of its commands, for its name */
    std::size_t state{0};   /**< where the value is read, in states_ */
    std::size_t subject{0}; /**< position: where the limits of the subject are, in subject_ */
    Range range{};          /**< position: from the description [rad]; none: infinite */
  };

  safety_controller::Params params_;                           /**< parameters */
  std::shared_ptr<safety_controller::ParamListener> listener_; /**< reads them */

  std::vector<DeviceCommand> commands_;                /**< in the order of the settings */
  std::unordered_map<std::string, std::size_t> index_; /**< of each command, by its name */
  std::vector<std::string> states_; /**< the state interfaces that are read, each once */
  std::vector<std::size_t>
    position_; /**< of each command that is a position: where it is read, in states_ */
  JointMonitor joint_monitor_;          /**< where the joints go while the device moves */
  std::vector<Watched> positions_;      /**< the joints that it watches */
  std::vector<double> measured_;        /**< their positions in this cycle; NaN: not known */
  EffortMonitor effort_monitor_;        /**< how hard the joints push while the device moves */
  std::vector<Watched> efforts_;        /**< the joints that it watches */
  std::vector<double> torques_;         /**< their torques in this cycle; NaN: not known */
  SafetyState safety_;                  /**< takes the decision */
  std::vector<double> command_;         /**< last value of each command */
  std::optional<rclcpp::Time> left_at_; /**< when the controller was switched off */
  std::vector<double> values_;          /**< reference of each command in the control loop */
  ReferenceInterfaces references_;      /**< what the controllers above give */
  std::uint64_t count_{0};              /**< last reference seen by the control loop */
  std::uint64_t ends_{0};               /**< last end seen by the control loop */

  realtime_tools::RealtimeThreadSafeBox<ReferenceData>
    reference_;                    /**< node thread to control loop */
  std::uint64_t received_{0};      /**< references received */
  std::uint64_t ends_received_{0}; /**< ends among them */
  std::string device_;             /**< name of the device, from the namespace */
  std::atomic<Supervisor> supervisor_{Supervisor::NONE}; /**< news of the supervisor */
  std::atomic<bool> new_supervisor_{false}; /**< another took over; written before supervisor_ */
  builtin_interfaces::msg::Time started_;   /**< when the supervisor that speaks now started */
  std::atomic<bool> emergency_stop_{false}; /**< the button was pressed */
  std::atomic<bool> stop_shown_{false};     /**< the supervisor showed it after the last press */

  std::atomic<SafetyState::State> shown_state_{SafetyState::State::IDLE}; /**< for diagnostics */
  std::atomic<Reason> shown_reason_{Reason::NONE};                        /**< for diagnostics */
  std::atomic<bool> shown_acknowledged_{false};                           /**< for diagnostics */
  std::atomic<std::size_t> shown_joint_{0}; /**< the command of the joint that broke a rule */

  SubjectLimits
    subject_; /**< of each command, in their order, then of each position that is only watched */
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    check_limits_; /**< before the limits of the subject are set */
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
    take_limits_; /**< after they were set */

  std::atomic<std::uint64_t> cycles_{0};           /**< control cycles done */
  std::uint64_t shown_cycles_{0};                  /**< the same, at the last diagnostics */
  std::chrono::steady_clock::time_point shown_at_; /**< when those were */

  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr
    reference_sub_; /**< ~/reference */
  rclcpp::Subscription<horus_msgs::msg::SupervisorState>::SharedPtr
    supervisor_sub_; /**< the mode */
  rclcpp::Subscription<horus_msgs::msg::EmergencyStop>::SharedPtr
    emergency_stop_sub_; /**< every button */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_; /**< the state, for the supervisor and for people */
  rclcpp::Publisher<horus_msgs::msg::SafetyState>::SharedPtr
    state_pub_;                                    /**< ~/state, for programs */
  rclcpp::TimerBase::SharedPtr diagnostics_timer_; /**< publishes it at a fixed rate */

  std::unique_ptr<realtime_tools::RealtimePublisher<control_msgs::msg::DynamicJointState>>
    written_pub_;   /**< ~/commands */
  double due_{0.0}; /**< until it is published again [s] */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__SAFETY_CONTROLLER__SAFETY_CONTROLLER_HPP_
