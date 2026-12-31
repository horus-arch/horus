/**
 * @file calibration_monitor.hpp
 * @brief Which calibrations have a result now, for the protocols that need them, and whether each device keeps the
 *        limits of the subject.
 *
 * Every node with calibrations says on /horus/calibrations, once per second and when it changes, which unit of
 * each of its calibrations has a result. A protocol can name in its settings what it needs, as
 * `<node>/<calibration>`; it then starts only when every unit of each has a result.
 *
 * Some results are limits of the subject, which the safety controller of a device keeps. The node that calibrates the
 * device, `/devices/<device>/calibration`, says whether it does. No ROS and no clock here: the time is given.
 */

#ifndef HORUS_SUPERVISOR__CALIBRATION_MONITOR_HPP_
#define HORUS_SUPERVISOR__CALIBRATION_MONITOR_HPP_

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace horus_supervisor
{

/** @brief One calibration of one unit, as its node says it. */
struct CalibrationUnit
{
  std::string calibration; /**< name, from the settings of the node */
  std::string unit;        /**< e.g. a muscle */
  bool calibrated{false};  /**< the node uses a result for it now */
  bool limits{false};      /**< its result is a limit of the subject */
  bool applied{true};      /**< for a limit: the safety controller has what this says */
};

/** @brief Remembers what every node with calibrations said last. */
class CalibrationMonitor
{
public:
  /**
   * @brief A node said its calibrations.
   * @param node     Its name, e.g. /human/emg.
   * @param names    Every calibration of the node, also one without units yet.
   * @param units    Every calibration and unit of the node.
   * @param now      Time of arrival [s].
   * @param subject  Whose results it uses, empty for nobody.
   * @param unkept   Why the safety controller does not have the limits of the body of the subject; empty: it has them.
   */
  void report(
    const std::string & node, const std::vector<std::string> & names,
    const std::vector<CalibrationUnit> & units, double now, const std::string & subject = "",
    const std::string & unkept = "");

  /**
   * @brief Say why a calibration cannot run: its node is not there, or has none of that name.
   * @param name  As `<node>/<calibration>`.
   * @param now   The time [s].
   * @return Text for the operator, empty when the node has it.
   */
  [[nodiscard]] std::string unknown(const std::string & name, double now) const;

  /**
   * @brief Say what is missing.
   * @param needs  What a protocol needs, each as `<node>/<calibration>`.
   * @param now    The time [s].
   * @return Text for the operator, empty when every unit of every need has a result.
   */
  [[nodiscard]] std::string missing(const std::vector<std::string> & needs, double now) const;

  /**
   * @brief Say why a device may not move for this subject: its safety controller may not have the right limits.
   * @param device   Its name, e.g. exo for /devices/exo.
   * @param subject  The selected subject, empty for nobody; nothing when it is not known.
   * @param now      The time [s].
   * @return Text for the operator, empty when nothing is against it. Every device has a calibration node: one that
   *         never spoke is against it.
   */
  [[nodiscard]] std::string againstLimits(
    const std::string & device, const std::optional<std::string> & subject, double now) const;

  /**
   * @brief The limits of the subject that a device could keep, and that have no result. One that has a result which
   *        the safety controller did not take is in againstLimits().
   * @param device  Its name.
   * @return A line for the operator for each.
   */
  [[nodiscard]] std::vector<std::string> withoutLimit(const std::string & device) const;

  /**
   * @brief Whether a need is written as `<node>/<calibration>`.
   * @param need  As in the settings.
   * @return Why it is not, empty when it is.
   */
  static std::string wrong(const std::string & need);

private:
  /** @brief What a node said last. */
  struct Report
  {
    std::vector<std::string> names;     /**< its calibrations */
    std::vector<CalibrationUnit> units; /**< and their units */
    double time{0.0};                   /**< when [s] */
    std::string subject;                /**< whose results it uses */
    std::string unkept;                 /**< why the limits of the body are not kept */
  };

  std::map<std::string, Report> reports_; /**< by the name of the node */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__CALIBRATION_MONITOR_HPP_
