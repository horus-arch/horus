/**
 * @file zero.hpp
 * @brief The zero of a value: what it reads while it should read nothing is subtracted from then on.
 */

#ifndef HORUS_DEVICE_CALIBRATION__PLUGINS__ZERO_HPP_
#define HORUS_DEVICE_CALIBRATION__PLUGINS__ZERO_HPP_

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "horus_calibration_core/calibration.hpp"

namespace horus_device_calibration
{

/**
 * @brief Zero of one value, such as the torque of a joint without load.
 *
 * It collects the value while nothing acts on it, and keeps its mean as the offset. The value must be at
 * rest: when it changed more than `tolerance` while it was collected, there is no result.
 */
class Zero : public horus_calibration_core::ScalarCalibration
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
   * @brief Give the mean of what was collected.
   * @param unit  What it belongs to.
   * @return `offset`, or why there is none: no data, or a value that was not at rest.
   */
  horus_calibration_core::Result finish(const std::string & unit) override;

  /**
   * @brief The number of a result.
   * @return `offset`.
   */
  [[nodiscard]] std::vector<std::string> numbers() const override { return {"offset"}; }

  /**
   * @brief Use an offset from now on.
   * @param unit  What it belongs to.
   * @param data  With `offset`, a number.
   * @return False when the data has no such number.
   */
  bool load(const std::string & unit, const YAML::Node & data) override;

  /**
   * @brief Subtract the offset.
   * @param unit    What the value belongs to.
   * @param sample  The value: raw in, corrected out.
   * @return False when the unit has no offset.
   */
  bool apply(const std::string & unit, double & sample) const override;

private:
  /** @brief What is collected of one unit. */
  struct Collected
  {
    double sum{0.0};      /**< of the samples */
    std::size_t count{0}; /**< how many */
    double lowest{0.0};   /**< the smallest sample */
    double highest{0.0};  /**< the largest sample */
  };

  double tolerance_{0.5}; /**< most that the value may change while collected */
  std::map<std::string, Collected> collected_; /**< by unit, while it collects */
  std::map<std::string, double> offset_;       /**< by unit: what is subtracted */
};

}  // namespace horus_device_calibration

#endif  // HORUS_DEVICE_CALIBRATION__PLUGINS__ZERO_HPP_
