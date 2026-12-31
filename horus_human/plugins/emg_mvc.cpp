/**
 * @file emg_mvc.cpp
 * @brief Implementation of EmgMvc.
 */

#include "horus_human/plugins/emg_mvc.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "horus_human/emg_mvc_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_human
{

void EmgMvc::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  minimum_ = emg_mvc::ParamListener(node, name).get_params().minimum;
}

void EmgMvc::begin(const std::string & unit)
{
  highest_[unit] = 0.0;
}

void EmgMvc::add(const std::string & unit, const double & sample)
{
  auto & highest = highest_[unit];
  highest = std::max(highest, sample);
}

horus_calibration_core::Result EmgMvc::finish(const std::string & unit)
{
  horus_calibration_core::Result result;
  const auto found = highest_.find(unit);
  const double highest = found == highest_.end() ? 0.0 : found->second;
  std::ostringstream text;
  text << std::fixed << std::setprecision(3) << highest * 1e3 << " mV";
  if (!std::isfinite(highest) || highest < minimum_) {
    result.summary = "the signal is too weak: its highest value was " + text.str();
    return result;
  }
  result.ok = true;
  result.data["maximum"] = highest;
  result.summary = text.str();
  return result;
}

bool EmgMvc::load(const std::string & unit, const YAML::Node & data)
{
  double maximum = 0.0;
  try {
    maximum = data["maximum"].as<double>();
  } catch (const YAML::Exception &) {
    return false;
  }
  if (!std::isfinite(maximum) || maximum <= 0.0) {
    return false;
  }
  maximum_[unit] = maximum;
  return true;
}

bool EmgMvc::apply(const std::string & unit, double & sample) const
{
  const auto maximum = maximum_.find(unit);
  if (maximum == maximum_.end()) {
    return false;
  }
  sample /= maximum->second;
  return true;
}

}  // namespace horus_human

PLUGINLIB_EXPORT_CLASS(horus_human::EmgMvc, horus_calibration_core::ScalarCalibration)
