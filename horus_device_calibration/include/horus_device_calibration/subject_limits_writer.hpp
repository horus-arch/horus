/**
 * @file subject_limits_writer.hpp
 * @brief The limits of the subject that the safety controller of a device must keep, and where each comes from.
 *
 * A limit comes from a calibration of the device, which measured it, or from the body of the subject
 * (horus_msgs/BodyState), which has how far a joint goes: as it was typed for the subject, or else as a person normally
 * does. For each side of a joint:
 *
 * | Measured | Typed for the subject | What counts |
 * |---|---|---|
 * | yes | no | the measured one |
 * | yes | yes | the narrower one |
 * | no | yes | the typed one |
 * | no | no | the normal one |
 *
 * One of the body that lies outside the range of the device limits nothing there, and is left out. Without a body only
 * what was measured counts.
 */

#ifndef HORUS_DEVICE_CALIBRATION__SUBJECT_LIMITS_WRITER_HPP_
#define HORUS_DEVICE_CALIBRATION__SUBJECT_LIMITS_WRITER_HPP_

#include <chrono>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "horus_device_calibration/controller_settings.hpp"
#include "horus_msgs/msg/body_state.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"

namespace horus_device_calibration
{

constexpr char kSubjectMax[] = "subject_max"; /**< the most that the subject takes: a setting */
constexpr char kSubjectMin[] = "subject_min"; /**< the least that the subject takes: a setting */

/** @brief How far a value goes. A side that is not a number has no limit. */
struct Range
{
  double min{std::numeric_limits<double>::quiet_NaN()}; /**< the least */
  double max{std::numeric_limits<double>::quiet_NaN()}; /**< the most */
};

/**
 * @brief Say how far a joint may go for the subject: the table of this file.
 * @param measured  By a calibration of the device.
 * @param body      Of the body of the subject.
 * @param device    How far the device goes.
 * @return What the safety controller must keep.
 */
Range joined(
  const Range & measured, const horus_msgs::msg::JointLimits & body, const Range & device);

/** @brief Writes the limits of the subject into the safety controller of a device, and keeps them there. */
class SubjectLimitsWriter : public ControllerSettings
{
public:
  /**
   * @brief Nothing is written yet.
   * @param node        The node that owns this.
   * @param controller  Name of the safety controller, relative to the namespace of the node.
   * @param timeout     Longest wait for its answer to a request [s].
   * @param body        Topic of the body of the subject; empty: there is none.
   * @param changed     Called when what follow() returns, or missing(), may be another one now.
   */
  SubjectLimitsWriter(
    rclcpp_lifecycle::LifecycleNode & node, const std::string & controller, double timeout,
    const std::string & body, const std::function<void()> & changed);

  /**
   * @brief Say that a calibration measures a limit. What the safety controller holds stays until follow().
   * @param number  The value, and kSubjectMin or kSubjectMax.
   * @param unit    The calibration and its unit.
   */
  void measures(const Number & number, const Unit & unit);

  /**
   * @brief Take a limit that a calibration measured, or has no more. follow() makes it count.
   * @param number  One of measures(). Others are left alone.
   * @param limit   Not a number: none.
   */
  void measured(const Number & number, double limit);

  /**
   * @brief Say what the safety controller must hold for a subject. write() sends it.
   *
   * As long as the body of this subject is not known, only what was measured counts, and what the safety controller
   * holds of the others stays: nothing becomes wider before it is known.
   * @param subject  Whose results are in use, empty for nobody.
   * @return Why it does not have the limits of the body yet, for people. Empty when it has them, or without a body.
   */
  std::string follow(const std::string & subject);

  /**
   * @brief The joints of the device that are kept within a limit of a normal person, because nobody measured theirs.
   * @return Their names, for people; empty when there are none.
   */
  [[nodiscard]] const std::string & normal() const { return normal_; }

private:
  using ListParameters = rcl_interfaces::srv::ListParameters; /**< how the ranges are found */
  using GetParameters = rcl_interfaces::srv::GetParameters;   /**< how they are read */
  using BodyState = horus_msgs::msg::BodyState;               /**< the body of the subject */

  /** @brief What a calibration measures. */
  struct Measured
  {
    Unit unit;                                              /**< the calibration and its unit */
    double limit{std::numeric_limits<double>::quiet_NaN()}; /**< not a number: none */
  };

  /**
   * @brief Say what is still to come before the limits of the body can be used.
   * @param subject  Whose they must be.
   * @return For people; empty when they can be used.
   */
  [[nodiscard]] std::string waiting(const std::string & subject) const;

  /** @brief Ask the safety controller how far each joint of the device goes, unless an answer is still to come. */
  void readRanges();

  /* -- Settings -------------------------------- */
  std::string controller_;                /**< the safety controller */
  std::chrono::duration<double> timeout_; /**< see the constructor */
  std::function<void()> changed_;         /**< see the constructor */

  /* -- State ----------------------------------- */
  std::map<Number, Measured> measured_;                /**< of the calibrations */
  std::map<Number, double> wanted_;                    /**< what follow() asked for last */
  std::string normal_;                                 /**< see normal() */
  std::optional<BodyState> body_;                      /**< as it was said last */
  std::optional<std::map<std::string, Range>> ranges_; /**< of the device, by `<joint>/position` */
  std::optional<std::chrono::steady_clock::time_point> asked_at_; /**< for the ranges */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<BodyState>::SharedPtr body_sub_; /**< the body; none without a topic */
  rclcpp::Client<ListParameters>::SharedPtr lister_;    /**< finds the ranges */
  rclcpp::Client<GetParameters>::SharedPtr reader_;     /**< reads them */
};

}  // namespace horus_device_calibration

#endif  // HORUS_DEVICE_CALIBRATION__SUBJECT_LIMITS_WRITER_HPP_
