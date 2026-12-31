/**
 * @file typed.hpp
 * @brief A calibration whose values the operator types, such as the stimulation at which a muscle first contracts.
 *
 * Some values are found by hand and not measured by the node: the operator sets a stimulation with a protocol
 * that takes values while it runs, watches the muscle, stops the protocol, and types what was found. This calibration collects nothing and corrects nothing. It keeps
 * the typed values of each unit, the host saves them for the subject like any other result, and loads them again
 * with the subject. Its settings name the values: `<name>.fields`.
 */

#ifndef HORUS_CALIBRATION_CORE__PLUGINS__TYPED_HPP_
#define HORUS_CALIBRATION_CORE__PLUGINS__TYPED_HPP_

#include <map>
#include <string>
#include <vector>

#include "horus_calibration_core/calibration.hpp"

namespace horus_calibration_core
{

/** @brief Values that the operator types, one set per unit, for a node of numbers. */
class Typed : public ScalarCalibration
{
public:
  /**
   * @brief Read which values are typed.
   * @param node  The node that hosts it.
   * @param name  Name of the calibration: its settings are `<name>.fields`.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /** @brief Nothing is collected. @param unit The unit. */
  void begin(const std::string & unit) override;

  /** @brief Nothing is collected. @param unit The unit. @param sample Not used. */
  void add(const std::string & unit, const double & sample) override;

  /**
   * @brief There is nothing to calculate: the values are typed.
   * @param unit  The unit.
   * @return Never a result.
   */
  Result finish(const std::string & unit) override;

  /**
   * @brief Use typed values.
   * @param unit  The unit.
   * @param data  A map of every field to its value.
   * @return False when a field is missing or is no number.
   */
  bool load(const std::string & unit, const YAML::Node & data) override;

  /**
   * @brief A sample is not changed.
   * @param unit    The unit.
   * @param sample  Left as it is.
   * @return Whether the unit has typed values.
   */
  bool apply(const std::string & unit, double & sample) const override;

  /**
   * @brief The names of the typed values.
   * @return As the settings give them.
   */
  [[nodiscard]] std::vector<std::string> fields() const override { return fields_; }

  /**
   * @brief Make a result of typed values.
   * @param unit    The unit.
   * @param values  One per field.
   * @return The result: the values by field.
   */
  Result type(const std::string & unit, const std::vector<double> & values) override;

  /**
   * @brief The typed values that a unit uses.
   * @param unit  The unit.
   * @return One per field, or nothing.
   */
  [[nodiscard]] std::vector<double> typed(const std::string & unit) const override;

private:
  std::vector<std::string> fields_;                   /**< what is typed, in this order */
  std::map<std::string, std::vector<double>> values_; /**< in use, by unit */
};

}  // namespace horus_calibration_core

#endif  // HORUS_CALIBRATION_CORE__PLUGINS__TYPED_HPP_
