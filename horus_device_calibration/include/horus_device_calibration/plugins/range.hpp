/**
 * @file range.hpp
 * @brief The range of a value that the subject reaches, such as how far a knee bends, for the limits of the subject.
 */

#ifndef HORUS_DEVICE_CALIBRATION__PLUGINS__RANGE_HPP_
#define HORUS_DEVICE_CALIBRATION__PLUGINS__RANGE_HPP_

#include <map>
#include <string>
#include <vector>

#include "horus_calibration_core/calibration.hpp"

namespace horus_device_calibration
{

/**
 * @brief The lowest and the highest value that the subject reaches, such as the position of a joint while somebody
 *        moves it through all that the subject takes.
 *
 * It corrects nothing: the node gives the result to the safety controller of the device, as the limits of the
 * subject (`limit_min`, `limit_max` of the node). A value that moved less than `smallest` did not move, and gives no
 * result: a range that small would hold the joint still.
 */
class Range : public horus_calibration_core::ScalarCalibration
{
public:
  /**
   * @brief Read the settings.
   * @param node  The node that hosts it.
   * @param name  Name of the calibration: its settings are the parameters `<name>.*`.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Start to collect a value.
   * @param unit  What it belongs to, e.g. a joint.
   */
  void begin(const std::string & unit) override;

  /**
   * @brief Take the value at one moment.
   * @param unit    What it belongs to.
   * @param sample  The value. One that is not a number is left out.
   */
  void add(const std::string & unit, const double & sample) override;

  /**
   * @brief Give the lowest and the highest value that were collected.
   * @param unit  What it belongs to.
   * @return `lowest` and `highest`, or why there are none: no data, or a value that did not move.
   */
  horus_calibration_core::Result finish(const std::string & unit) override;

  /**
   * @brief Use a range from now on.
   * @param unit  What it belongs to.
   * @param data  With `lowest` and `highest`, numbers, the lowest not above the highest.
   * @return False when the data has no such numbers.
   */
  bool load(const std::string & unit, const YAML::Node & data) override;

  /**
   * @brief The numbers of a result.
   * @return `lowest` and `highest`.
   */
  [[nodiscard]] std::vector<std::string> numbers() const override { return {"lowest", "highest"}; }

  /**
   * @brief Change nothing: the range is a limit, not a correction.
   * @param unit    What the value belongs to.
   * @param sample  Not changed.
   * @return False when the unit has no range.
   */
  bool apply(const std::string & unit, double & sample) const override;

private:
  /** @brief The lowest and the highest value of one unit. */
  struct Span
  {
    double lowest{0.0};  /**< [the unit of the value] */
    double highest{0.0}; /**< [the unit of the value] */
  };

  double smallest_{0.05}; /**< the least that the value must move [the unit of the value] */
  std::map<std::string, Span> collected_; /**< by unit, while it collects */
  std::map<std::string, Span> range_;     /**< by unit: the range in use */
};

}  // namespace horus_device_calibration

#endif  // HORUS_DEVICE_CALIBRATION__PLUGINS__RANGE_HPP_
