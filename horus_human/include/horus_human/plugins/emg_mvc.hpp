/**
 * @file emg_mvc.hpp
 * @brief Calibration of a muscle by its maximum voluntary contraction (MVC).
 *
 * While it collects, the person contracts the muscle as strongly as possible. The result is the highest value of
 * the envelope [V]. From then on the envelope is divided by it: 0 is rest and 1 is that contraction.
 */

#ifndef HORUS_HUMAN__PLUGINS__EMG_MVC_HPP_
#define HORUS_HUMAN__PLUGINS__EMG_MVC_HPP_

#include <map>
#include <string>

#include "horus_calibration_core/calibration.hpp"

namespace horus_human
{

/** @brief Divides the envelope of a muscle by the highest value that it had during the calibration. */
class EmgMvc : public horus_calibration_core::ScalarCalibration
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
   * @brief Start to look for the highest value of a muscle.
   * @param unit  The muscle.
   */
  void begin(const std::string & unit) override;

  /**
   * @brief Take one value of the envelope.
   * @param unit    The muscle.
   * @param sample  The envelope [V].
   */
  void add(const std::string & unit, const double & sample) override;

  /**
   * @brief Give the highest value that was seen.
   * @param unit  The muscle.
   * @return `maximum` [V], or why there is none: the signal was too weak to be a contraction.
   */
  horus_calibration_core::Result finish(const std::string & unit) override;

  /**
   * @brief Use a maximum from now on.
   * @param unit  The muscle.
   * @param data  With `maximum` [V], above zero.
   * @return False when it has no such value.
   */
  bool load(const std::string & unit, const YAML::Node & data) override;

  /**
   * @brief Divide a value of the envelope by the maximum of the muscle.
   * @param unit    The muscle.
   * @param sample  In: the envelope [V]. Out: the activation, 1 at the maximum.
   * @return False when the muscle has no maximum.
   */
  bool apply(const std::string & unit, double & sample) const override;

private:
  double minimum_{1.0e-5};                /**< smallest maximum that counts as a contraction [V] */
  std::map<std::string, double> highest_; /**< seen while collecting, by muscle [V] */
  std::map<std::string, double> maximum_; /**< in use, by muscle [V] */
};

}  // namespace horus_human

#endif  // HORUS_HUMAN__PLUGINS__EMG_MVC_HPP_
