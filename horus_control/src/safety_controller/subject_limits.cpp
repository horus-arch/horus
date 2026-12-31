/**
 * @file subject_limits.cpp
 * @brief Implementation of SubjectLimits.
 */

#include "horus_control/safety_controller/subject_limits.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace horus_control
{

void SubjectLimits::configure(const std::vector<Place> & places)
{
  places_ = places;
  min_ = std::make_unique<std::atomic<double>[]>(places.size() + 1);
  max_ = std::make_unique<std::atomic<double>[]>(places.size() + 1);
  for (std::size_t i = 0; i < places.size(); ++i) {
    min_[i].store(places[i].min);
    max_[i].store(places[i].max);
  }
  min_[places.size()].store(std::numeric_limits<double>::quiet_NaN());
  max_[places.size()].store(std::numeric_limits<double>::quiet_NaN());
}

std::size_t SubjectLimits::find(const std::string & name) const
{
  const auto found = std::find_if(
    places_.begin(), places_.end(), [&name](const Place & place) { return place.name == name; });
  return static_cast<std::size_t>(found - places_.begin());
}

std::string SubjectLimits::check(const std::vector<rclcpp::Parameter> & parameters) const
{
  for (std::size_t i = 0; i < places_.size(); ++i) {
    const auto & place = places_[i];
    const std::string max_name = place.name + "." + kSubjectMax;
    const std::string min_name = place.name + "." + kSubjectMin;
    /* the new value where it is set now, else the one that the control loop has: a pair is set at once */
    double most = max_[i].load();
    double least = min_[i].load();
    bool changed = false;
    for (const auto & parameter : parameters) {
      const bool is_max = parameter.get_name() == max_name;
      if (!is_max && parameter.get_name() != min_name) {
        continue;
      }
      changed = true;
      /* infinity and a value that is no number are refused, and not a number is taken: no limit */
      const double value = parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                             ? parameter.as_double()
                             : std::numeric_limits<double>::infinity();
      double lowest = place.lowest;
      double highest = place.highest;
      for (const double number : place.numbers) {
        lowest = is_max ? std::max(lowest, number) : lowest;
        highest = is_max ? highest : std::min(highest, number);
      }
      if (!std::isnan(value) && !(value >= lowest && value <= highest)) {
        return parameter.get_name() + " must be from " + std::to_string(lowest) + " to " +
               std::to_string(highest) +
               ", the range of the device in its own unit, or not a number for none";
      }
      (is_max ? most : least) = value;
    }
    if (changed && least > most) { /* false when one is not a number */
      return place.name + ": the least that the subject takes (" + std::to_string(least) +
             ") is more than the most (" + std::to_string(most) + ")";
    }
  }
  return "";
}

void SubjectLimits::take(const std::vector<rclcpp::Parameter> & parameters)
{
  for (const auto & parameter : parameters) {
    for (std::size_t i = 0; i < places_.size(); ++i) {
      if (parameter.get_name() == places_[i].name + "." + kSubjectMax) {
        max_[i].store(parameter.as_double());
      } else if (parameter.get_name() == places_[i].name + "." + kSubjectMin) {
        min_[i].store(parameter.as_double());
      }
    }
  }
}

}  // namespace horus_control
