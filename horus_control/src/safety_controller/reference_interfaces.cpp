/**
 * @file reference_interfaces.cpp
 * @brief Implementation of ReferenceInterfaces.
 */

#include "horus_control/safety_controller/reference_interfaces.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace horus_control
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< no value */

}  // namespace

void ReferenceInterfaces::configure(std::size_t count, double timeout)
{
  values_.assign(count, kNaN);
  ages_.assign(count, 0.0);
  timeout_ = timeout;
}

std::vector<ReferenceInterfaces::Interface::SharedPtr> ReferenceInterfaces::offer(
  const std::string & controller, const std::vector<std::string> & commands)
{
  interfaces_.clear();
  for (const auto & command : commands) {
    hardware_interface::InterfaceInfo info;
    info.name = command;
    info.data_type = "double";
    interfaces_.push_back(
      std::make_shared<Interface>(hardware_interface::InterfaceDescription(controller, info)));
  }
  clear();
  return interfaces_;
}

void ReferenceInterfaces::start()
{
  std::fill(values_.begin(), values_.end(), kNaN);
}

std::optional<std::size_t> ReferenceInterfaces::given() const
{
  for (std::size_t i = 0; i < values_.size(); ++i) {
    if (std::isfinite(values_[i])) {
      return i;
    }
  }
  return std::nullopt;
}

std::optional<std::size_t> ReferenceInterfaces::read(double period)
{
  std::optional<std::size_t> silent;
  for (std::size_t i = 0; i < interfaces_.size(); ++i) {
    const double value = interfaces_[i]->get_optional().value_or(kNaN);
    if (std::isfinite(value)) {
      values_[i] = value;
      ages_[i] = 0.0;
    } else if (std::isfinite(values_[i])) {
      ages_[i] += period;
      if (!silent && ages_[i] > timeout_) {
        silent = i;
      }
    }
  }
  return silent;
}

void ReferenceInterfaces::clear()
{
  for (const auto & interface : interfaces_) {
    (void)interface->set_value(kNaN);
  }
}

}  // namespace horus_control
