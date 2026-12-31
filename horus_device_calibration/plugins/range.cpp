/**
 * @file range.cpp
 * @brief Implementation of Range.
 */

#include "horus_device_calibration/plugins/range.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "horus_device_calibration/range_parameters.hpp"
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

void Range::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  smallest_ = range::ParamListener(node, name).get_params().smallest;
}

void Range::begin(const std::string & unit)
{
  collected_.erase(unit);
}

void Range::add(const std::string & unit, const double & sample)
{
  if (!std::isfinite(sample)) {
    return;
  }
  const auto found = collected_.find(unit);
  if (found == collected_.end()) {
    collected_[unit] = Span{sample, sample};
    return;
  }
  found->second.lowest = std::min(found->second.lowest, sample);
  found->second.highest = std::max(found->second.highest, sample);
}

horus_calibration_core::Result Range::finish(const std::string & unit)
{
  horus_calibration_core::Result result;
  const auto found = collected_.find(unit);
  if (found == collected_.end()) {
    result.summary = "no value that is a number arrived";
    return result;
  }
  const auto & span = found->second;
  if (span.highest - span.lowest < smallest_) {
    result.summary = "it did not move: it changed by " + text(span.highest - span.lowest) +
                     ", and " + text(smallest_) + " is the least";
    return result;
  }
  result.ok = true;
  result.data["lowest"] = span.lowest;
  result.data["highest"] = span.highest;
  result.summary = text(span.lowest) + " to " + text(span.highest);
  return result;
}

bool Range::load(const std::string & unit, const YAML::Node & data)
{
  Span span;
  try {
    span = Span{data["lowest"].as<double>(), data["highest"].as<double>()};
  } catch (const YAML::Exception &) {
    return false;
  }
  if (!std::isfinite(span.lowest) || !std::isfinite(span.highest) || span.lowest > span.highest) {
    return false;
  }
  range_[unit] = span;
  return true;
}

bool Range::apply(const std::string & unit, double & /*sample*/) const
{
  return range_.count(unit) > 0;
}

}  // namespace horus_device_calibration

PLUGINLIB_EXPORT_CLASS(horus_device_calibration::Range, horus_calibration_core::ScalarCalibration)
