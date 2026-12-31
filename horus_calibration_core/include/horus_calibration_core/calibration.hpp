/**
 * @file calibration.hpp
 * @brief The interface of a calibration: it turns collected samples into a result, and corrects samples with it.
 *
 * A calibration only calculates. The node that hosts it gives it the samples, keeps the result in a file of the
 * subject, and loads it again. It is loaded as a plugin, so a new one needs no change in the node.
 *
 * One unit is one sensor of the node, such as a muscle, a segment or a foot. Every function gets its name, and
 * the units do not depend on each other.
 *
 * A calibration can also take values that the operator types, such as the stimulation at which a muscle first
 * contracts, found by hand. It then names those values in fields(), collects nothing, and makes its result in
 * type().
 */

#ifndef HORUS_CALIBRATION_CORE__CALIBRATION_HPP_
#define HORUS_CALIBRATION_CORE__CALIBRATION_HPP_

#include <string>
#include <vector>

#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "yaml-cpp/yaml.h"

namespace horus_calibration_core
{

/** @brief What a calibration found in the samples of one unit. */
struct Result
{
  bool ok{false};  /**< the samples could be used */
  YAML::Node data; /**< the result: this is what is saved, and what load() gets */
  std::string
    summary; /**< the result in a few words for people, or why the samples cannot be used */
};

/** @brief The part of a calibration that does not depend on the kind of sample. */
class CalibrationBase
{
public:
  virtual ~CalibrationBase() = default;

  /**
   * @brief Read the settings.
   * @param node  The node that hosts it.
   * @param name  Name of the calibration: its settings are the parameters `<name>.*`.
   * @throws std::exception with the reason when a setting is wrong.
   */
  virtual void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) = 0;

  /**
   * @brief Start to collect for a unit, and forget what was collected before. The result in use stays.
   * @param unit  The unit.
   */
  virtual void begin(const std::string & unit) = 0;

  /**
   * @brief Calculate the result from what was collected. It is not used before load() gets it.
   * @param unit  The unit.
   * @return The result, or why the samples cannot be used.
   */
  virtual Result finish(const std::string & unit) = 0;

  /**
   * @brief Use a result from now on.
   * @param unit  The unit.
   * @param data  What finish() returned, also when it comes from a file.
   * @return False when it is not a result of this calibration. The result in use then stays.
   */
  virtual bool load(const std::string & unit, const YAML::Node & data) = 0;

  /**
   * @brief Whether a result counts only until its sensor starts again, such as a heading that the sensor chooses anew
   *        each time. The host then takes it out of use, and never loads it for a later start of the sensor.
   * @param data  What finish() returned, also when it comes from a file.
   * @return False for a result that stays true, such as the maximum of a muscle.
   */
  [[nodiscard]] virtual bool untilRestart(const YAML::Node & data) const
  {
    (void)data;
    return false;
  }

  /**
   * @brief What the operator types for a unit, for a calibration that takes typed values instead of samples.
   * @return The names of the values, in their order; empty for a calibration that collects samples.
   */
  [[nodiscard]] virtual std::vector<std::string> fields() const { return {}; }

  /**
   * @brief The numbers of a result, for a node that passes one on, such as a limit to a controller.
   * @return Their names in the data of a result: the fields of a calibration that takes typed values; for one
   *         that collects, what it says.
   */
  [[nodiscard]] virtual std::vector<std::string> numbers() const { return fields(); }

  /**
   * @brief Make a result of values that the operator typed, in place of begin() and finish(). It is not used
   *        before load() gets it.
   * @param unit    The unit.
   * @param values  One per field, in the order of fields().
   * @return The result, or why the values cannot be used.
   */
  virtual Result type(const std::string & unit, const std::vector<double> & values)
  {
    (void)unit;
    (void)values;
    return {false, YAML::Node(), "it collects data: it takes no typed values"};
  }

  /**
   * @brief The typed values that a unit uses.
   * @param unit  The unit.
   * @return One per field; empty when the unit has none, or the calibration takes no typed values.
   */
  [[nodiscard]] virtual std::vector<double> typed(const std::string & unit) const
  {
    (void)unit;
    return {};
  }
};

/**
 * @brief Base of every calibration of one kind of sample.
 * @tparam SampleT  What the node gives it: a number, or a message.
 */
template <class SampleT>
class Calibration : public CalibrationBase
{
public:
  /**
   * @brief Take one sample while collecting.
   * @param unit    The unit.
   * @param sample  As the sensor gave it, after the processing of the node.
   */
  virtual void add(const std::string & unit, const SampleT & sample) = 0;

  /**
   * @brief Correct one sample with the result in use.
   * @param unit    The unit.
   * @param sample  Changed in place.
   * @return False when the unit has no result: the sample is then not changed.
   */
  virtual bool apply(const std::string & unit, SampleT & sample) const = 0;
};

/** @brief A calibration of one number, such as a voltage or a force. */
using ScalarCalibration = Calibration<double>;

/** name of ScalarCalibration for pluginlib */
constexpr char kScalarCalibration[] = "horus_calibration_core::ScalarCalibration";

}  // namespace horus_calibration_core

#endif  // HORUS_CALIBRATION_CORE__CALIBRATION_HPP_
