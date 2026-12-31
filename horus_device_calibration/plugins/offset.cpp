/**
 * @file offset.cpp
 * @brief Implementation of Offset.
 */

#include "horus_device_calibration/plugins/offset.hpp"

#include <cmath>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace horus_device_calibration
{

bool Offset::configure()
{
  double offset = 0.0;
  if (!getParam("offset", offset, false, 0.0) || !std::isfinite(offset)) {
    return false;
  }
  offset_ = offset;
  const std::string name = param_prefix_ + "offset";
  on_set_ = params_interface_->add_on_set_parameters_callback(
    [this, name](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : parameters) {
        if (parameter.get_name() != name) {
          continue;
        }
        if (
          parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
          !std::isfinite(parameter.as_double())) {
          result.successful = false;
          result.reason = name + " must be a number";
          return result;
        }
        offset_ = parameter.as_double();
      }
      return result;
    });
  return true;
}

bool Offset::update(const double & data_in, double & data_out)
{
  data_out = data_in - offset_.load();
  return true;
}

}  // namespace horus_device_calibration

PLUGINLIB_EXPORT_CLASS(horus_device_calibration::Offset, filters::FilterBase<double>)
