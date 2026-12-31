/**
 * @file calibration_types.hpp
 * @brief The kinds of calibration that the sensing nodes of this package load, by the sample that they correct.
 */

#ifndef HORUS_HUMAN__CALIBRATION_TYPES_HPP_
#define HORUS_HUMAN__CALIBRATION_TYPES_HPP_

#include "horus_calibration_core/calibration.hpp"
#include "human_msgs/msg/inertial_sensor.hpp"

namespace horus_human
{

/** @brief A calibration of one inertial sensor: it corrects the orientation and the vectors of its message. */
using InertialCalibration = horus_calibration_core::Calibration<human_msgs::msg::InertialSensor>;

constexpr char kInertialCalibration[] =
  "horus_human::InertialCalibration"; /**< its name for pluginlib */

}  // namespace horus_human

#endif  // HORUS_HUMAN__CALIBRATION_TYPES_HPP_
