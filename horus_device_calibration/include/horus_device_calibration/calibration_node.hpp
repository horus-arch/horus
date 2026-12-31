/**
 * @file calibration_node.hpp
 * @brief The node that calibrates what a device measures: any value that its driver gives, by its name.
 */

#ifndef HORUS_DEVICE_CALIBRATION__CALIBRATION_NODE_HPP_
#define HORUS_DEVICE_CALIBRATION__CALIBRATION_NODE_HPP_

#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_calibration_core/calibration_host.hpp"
#include "horus_device_calibration/calibration_node_parameters.hpp"
#include "horus_device_calibration/controller_settings.hpp"
#include "horus_device_calibration/subject_limits_writer.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_device_calibration
{

/**
 * @brief Calibrates the values of one device, whatever they are.
 *
 * In ros2_control every value that a driver gives has a name of the same form, `<name>/<interface>`: the torque of
 * a joint is `right_knee_sagittal/effort`, and the torque of a sensor that is tied to no joint is
 * `right_thigh_interaction/torque`. The joint state broadcaster publishes all of them by name on one topic, and
 * this node reads that topic. So a new sensor of a device needs no code: it is a line in the description of the
 * device, and a name in the settings of this node.
 *
 * Each calibration of the settings handles one interface, of the names that it lists or of every name that has
 * it. A name is a unit of that calibration. A result is applied in one of two places, never in both:
 *
 * - Without `controller`, this node corrects the values and publishes them. For values that are only shown,
 *   recorded or used by an estimator.
 * - With `controller`, this node writes the numbers of the result into the settings of that controller, which
 *   corrects the values inside the control loop, for the controllers that use them. This node then publishes no
 *   values.
 *
 * A calibration with a limit gives its result to the safety controller of the device, and corrects nothing: the
 * number of its result named by `limit_max` becomes the parameter `<name>/<interface>.subject_max` there, the most
 * that the subject takes, and the one named by `limit_min` becomes `subject_min`, the least. Without a result they
 * are not a number: no limit of the subject. The typed values of `horus_calibration_core/Typed` can be such a
 * result, and so can the range that `Range` collects. With `body`, the safety controller also gets how far the joints
 * of the body of the subject go (subject_limits_writer.hpp).
 *
 * A result changes what a device measures, so nothing is calibrated and no older result is taken while a protocol
 * runs, and a calibration that collects ends when a protocol starts (the calibration host does it), but for one
 * that the protocol runs itself as a step. In standby it is allowed: the operator brings the device to rest with a
 * protocol, and then calibrates.
 *
 * With a controller, the node first reads which values that controller filters and which numbers it holds. A
 * number that no result of the node asks for goes back to zero: after the node started again, the controller
 * must not go on with a result that the node does not know.
 *
 * Twice per second the node reads back what it wrote, in both controllers, and writes again what differs, for
 * example after a controller started again (controller_settings.hpp). While a protocol runs it writes to the filter
 * controller only what a calibration of that protocol asks for: the data of a trial must not change in its middle.
 * The limits of the subject are always written at once, both limits of a value together.
 *
 * A calibration is done only when the controller answered that it took the numbers; when it refuses them, the
 * calibration says why. Until the filter controller holds the numbers of a result, that unit counts as not calibrated.
 * Until the safety controller holds the limit of the subject, or holds none when there is no result, the unit counts as
 * not applied, and /diagnostics says why.
 */
class CalibrationNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  /** @brief What a lifecycle step returns. */
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  /**
   * @brief Create the node. It does nothing until it is configured.
   * @param options  From the launch file or the container.
   */
  explicit CalibrationNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * @brief Read the settings and load the calibrations.
   * @param state  Not used.
   * @return FAILURE when a calibration cannot be loaded, or does not say which interface it handles.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Begin to listen to the device.
   * @param state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Stop listening, and end a calibration that collects. No limit counts as applied until the node is active
   *        again: nobody looks whether the controller still has it.
   * @param state  Passed on.
   * @return SUCCESS.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Forget everything that was configured.
   * @param state  Not used.
   * @return SUCCESS.
   */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Stop and close everything after a step that broke off in the middle, so that nothing goes on.
   * @param state  Passed on.
   * @return SUCCESS: the node is unconfigured, and can be configured again.
   */
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  using Host = horus_calibration_core::CalibrationHost<double>; /**< runs the calibrations */
  using Values = control_msgs::msg::DynamicJointState;          /**< values by name */
  using GetParameters = rcl_interfaces::srv::GetParameters;     /**< how settings are read */
  using ListParameters = rcl_interfaces::srv::ListParameters;   /**< how settings are found */
  using Number = ControllerSettings::Number; /**< a value, and the name of a number of it */

  /** @brief How far the node is with reading the filter controller. */
  enum class Read
  {
    NOTHING,
    ASKED,
    DONE
  };

  /** @brief Which values one calibration handles. */
  struct Kind
  {
    std::string calibration; /**< its name in the settings */
    std::string interface;   /**< the interface that it handles, e.g. effort */
    std::set<std::string>
      names;           /**< the names that it handles; empty: every name with that interface */
    bool typed{false}; /**< its values are typed by the operator: it corrects nothing */
    std::string
      limit_max; /**< the number of a result that is the most that the subject takes; empty: none */
    std::string
      limit_min; /**< the number of a result that is the least that the subject takes; empty: none */

    /**
     * @brief Whether its result is a limit of the subject.
     * @return True with one of the two limits.
     */
    [[nodiscard]] bool limits() const { return !limit_max.empty() || !limit_min.empty(); }
  };

  /**
   * @brief Read which values each calibration handles, and make the named units of typed values and limits known.
   * @throws std::invalid_argument with the reason when a setting is wrong.
   */
  void readKinds();

  /** @brief Make the part that writes to each controller that the settings ask for. */
  void makeControllers();

  /**
   * @brief Take the values of the device: collect, and without a controller correct and publish.
   * @param msg  The values. One that is not a number is left out.
   */
  void onValues(const Values & msg);

  /**
   * @brief Give the results that changed to the controllers that apply them.
   * @param changes  Every result that changed together.
   */
  void apply(const std::vector<Host::Change> & changes);

  /**
   * @brief Say which numbers a controller must hold for a result.
   * @param change  The result. Without one, its numbers go back to zero in the filter controller, and the safety
   *                controller has no limit.
   */
  void want(const Host::Change & change);

  /**
   * @brief The controllers that this node writes to.
   * @return Those that the settings ask for.
   */
  std::vector<ControllerSettings *> controllers() const;

  /** @brief Say what the safety controller must hold now, and tell the calibration host what the controllers do not
   *         hold. */
  void tell();

  /**
   * @brief Begin to read the filter controller: the values that it filters, and then the names of its settings.
   *        A read that got no answer begins again.
   */
  void read();

  /** @brief Forget what was read of the filter controller, and let go of what was asked. */
  void forgetRead();

  /**
   * @brief Read the numbers that the filter controller holds. A number of a value that this node calibrates, and
   *        that no result asks for, is set back to zero.
   * @param names  Of its settings.
   */
  void readNumbers(const std::vector<std::string> & names);

  /**
   * @brief Give the name of a setting of the filter controller.
   * @param number  The value, and the name of the number.
   * @return The parameter of the first filter of that value, as chained_filter_controller names it.
   */
  std::string parameter(const Number & number) const;

  /**
   * @brief Whether a calibration of this node handles a value.
   * @param value  Its name, `<name>/<interface>`.
   * @return True when the settings give it to a calibration.
   */
  bool handles(const std::string & value) const;

  /** @brief Say on /diagnostics how many values are calibrated, or what is missing. */
  void report();

  /* -- Settings -------------------------------- */
  std::shared_ptr<calibration_node::ParamListener> listener_; /**< reads the parameters */
  calibration_node::Params params_; /**< as they were when it was configured */
  std::vector<Kind> kinds_;         /**< in the order of the settings */

  /* -- State ----------------------------------- */
  std::unique_ptr<Host> host_; /**< the calibrations, their files and the action */
  std::chrono::steady_clock::time_point heard_at_; /**< when the device spoke last */
  std::unique_ptr<ControllerSettings> filter_;     /**< the filter controller, with `controller` */
  std::unique_ptr<SubjectLimitsWriter>
    limits_;                 /**< the safety controller, with a body or a measured limit */
  std::string unkept_;       /**< why the limits of the body are not in the safety controller */
  Read read_{Read::NOTHING}; /**< how far the filter controller was read */
  std::chrono::steady_clock::time_point asked_at_; /**< when its reading began */
  std::set<std::string> filtered_;                 /**< the values that it filters */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<Values>::SharedPtr values_sub_; /**< the values of the device */
  rclcpp::Publisher<Values>::SharedPtr values_pub_;    /**< the corrected values */
  rclcpp::Client<GetParameters>::SharedPtr getter_;    /**< reads the filter controller */
  rclcpp::Client<ListParameters>::SharedPtr lister_;   /**< finds its settings */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                         /**< the reports */
  rclcpp::TimerBase::SharedPtr report_timer_; /**< reports, and looks at the controllers */
};

}  // namespace horus_device_calibration

#endif  // HORUS_DEVICE_CALIBRATION__CALIBRATION_NODE_HPP_
