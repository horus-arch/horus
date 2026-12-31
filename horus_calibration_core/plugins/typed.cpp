/**
 * @file typed.cpp
 * @brief Implementation of Typed.
 */

#include "horus_calibration_core/plugins/typed.hpp"

#include <cmath>
#include <sstream>

#include "horus_calibration_core/typed_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_calibration_core
{

void Typed::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  fields_ = typed::ParamListener(node, name).get_params().fields;
}

void Typed::begin(const std::string & /*unit*/)
{
}

void Typed::add(const std::string & /*unit*/, const double & /*sample*/)
{
}

Result Typed::finish(const std::string & /*unit*/)
{
  return {false, YAML::Node(), "its values are typed by the operator, not collected"};
}

Result Typed::type(const std::string & /*unit*/, const std::vector<double> & values)
{
  if (values.size() != fields_.size()) {
    return {false, YAML::Node(), "it needs one value for each field"};
  }
  Result result;
  result.ok = true;
  std::ostringstream summary;
  for (std::size_t i = 0; i < fields_.size(); ++i) {
    result.data[fields_[i]] = values[i];
    summary << (i > 0 ? ", " : "") << fields_[i] << " " << values[i];
  }
  result.summary = summary.str();
  return result;
}

bool Typed::load(const std::string & unit, const YAML::Node & data)
{
  if (!data.IsMap()) {
    return false;
  }
  std::vector<double> values;
  try {
    for (const auto & field : fields_) {
      const auto value = data[field];
      if (!value) {
        return false;
      }
      values.push_back(value.as<double>());
      if (!std::isfinite(values.back())) {
        return false;
      }
    }
  } catch (const YAML::Exception &) {
    return false;
  }
  values_[unit] = std::move(values);
  return true;
}

bool Typed::apply(const std::string & unit, double & /*sample*/) const
{
  return values_.count(unit) > 0;
}

std::vector<double> Typed::typed(const std::string & unit) const
{
  const auto found = values_.find(unit);
  return found == values_.end() ? std::vector<double>{} : found->second;
}

}  // namespace horus_calibration_core

PLUGINLIB_EXPORT_CLASS(horus_calibration_core::Typed, horus_calibration_core::ScalarCalibration)
