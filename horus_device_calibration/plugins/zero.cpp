/**
 * @file zero.cpp
 * @brief Implementation of Zero.
 */

#include "horus_device_calibration/plugins/zero.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "horus_device_calibration/zero_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_device_calibration
{

namespace
{

/**
 * @brief Write a number for people.
 * @param value  The number.
 * @return It with three decimals.
 */
std::string text(double value)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << value;
  return out.str();
}

}  // namespace

void Zero::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  tolerance_ = zero::ParamListener(node, name).get_params().tolerance;
}

void Zero::begin(const std::string & unit)
{
  collected_[unit] = Collected{};
}

void Zero::add(const std::string & unit, const double & sample)
{
  if (!std::isfinite(sample)) {
    return;
  }
  auto & collected = collected_[unit];
  collected.lowest = collected.count == 0 ? sample : std::min(collected.lowest, sample);
  collected.highest = collected.count == 0 ? sample : std::max(collected.highest, sample);
  collected.sum += sample;
  ++collected.count;
}

horus_calibration_core::Result Zero::finish(const std::string & unit)
{
  horus_calibration_core::Result result;
  const auto found = collected_.find(unit);
  if (found == collected_.end() || found->second.count == 0) {
    result.summary = "no value that is a number arrived";
    return result;
  }
  const auto & collected = found->second;
  const double change = collected.highest - collected.lowest;
  if (change > tolerance_) {
    result.summary = "it was not at rest: the value changed by " + text(change) +
                     " while it was collected, and " + text(tolerance_) + " is allowed";
    return result;
  }
  const double offset = collected.sum / static_cast<double>(collected.count);
  result.ok = true;
  result.data["offset"] = offset;
  result.summary = "offset " + text(offset);
  return result;
}

bool Zero::load(const std::string & unit, const YAML::Node & data)
{
  double offset = 0.0;
  try {
    offset = data["offset"].as<double>();
  } catch (const YAML::Exception &) {
    return false;
  }
  if (!std::isfinite(offset)) {
    return false;
  }
  offset_[unit] = offset;
  return true;
}

bool Zero::apply(const std::string & unit, double & sample) const
{
  const auto offset = offset_.find(unit);
  if (offset == offset_.end()) {
    return false;
  }
  sample -= offset->second;
  return true;
}

}  // namespace horus_device_calibration

PLUGINLIB_EXPORT_CLASS(horus_device_calibration::Zero, horus_calibration_core::ScalarCalibration)
