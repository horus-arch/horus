/**
 * @file controller_settings.cpp
 * @brief Implementation of ControllerSettings.
 */

#include "horus_device_calibration/controller_settings.hpp"

#include <cmath>
#include <limits>
#include <memory>

namespace horus_device_calibration
{

namespace
{

/**
 * @brief Whether two numbers are the same setting.
 * @param a  One value.
 * @param b  The other.
 * @return True when they are equal, or both are not a number.
 */
bool same(double a, double b)
{
  return a == b || (std::isnan(a) && std::isnan(b));
}

}  // namespace

ControllerSettings::ControllerSettings(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & controller, double timeout,
  Rules rules)
: controller_(controller),
  timeout_(timeout),
  rules_(std::move(rules)),
  logger_(node.get_logger()),
  clock_(node.get_clock()),
  setter_(node.create_client<SetAtOnce>(controller + "/set_parameters_atomically")),
  getter_(node.create_client<GetParameters>(controller + "/get_parameters"))
{
}

ControllerSettings::~ControllerSettings()
{
  giveUp();
}

void ControllerSettings::want(const Number & number, double value, const Unit & unit)
{
  wanted_[number] = Wanted{value, unit, State::WAITING, ""};
}

void ControllerSettings::wantLater(
  const Number & number, const Unit & unit, const std::string & why)
{
  wanted_[number] = Wanted{std::numeric_limits<double>::quiet_NaN(), unit, State::OPEN, why};
}

void ControllerSettings::wantZero(const Unit & unit)
{
  for (auto & [number, wanted] : wanted_) {
    if (wanted.unit == unit) {
      want(number, 0.0, unit);
    }
  }
}

void ControllerSettings::write()
{
  if (writing_ || !setter_->service_is_ready()) {
    return;
  }
  std::map<Number, double> sent;
  auto request = std::make_shared<SetAtOnce::Request>();
  for (auto & [number, wanted] : wanted_) {
    if (wanted.state != State::WAITING) {
      continue;
    }
    if (!sent.empty() && sent.begin()->first.first != number.first) {
      break; /* another value: the answer sends it */
    }
    if (const auto why = rules_.objection(number, wanted.unit); !why.empty()) {
      wanted.why = why;
      continue;
    }
    sent.emplace(number, wanted.value);
    request->parameters.push_back(
      rclcpp::Parameter(rules_.parameter(number), wanted.value).to_parameter_msg());
  }
  if (sent.empty()) {
    return;
  }
  writing_ = true;
  asked_at_ = std::chrono::steady_clock::now();
  setter_->async_send_request(
    request, [this, sent](rclcpp::Client<SetAtOnce>::SharedFuture future) {
      writing_ = false;
      const auto & result = future.get()->result;
      if (!result.successful) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 5000, "%s does not take %s: %s", controller_.c_str(),
          rules_.parameter(sent.begin()->first).c_str(), result.reason.c_str());
      }
      for (const auto & [number, value] : sent) {
        auto & wanted = wanted_.at(number);
        if (wanted.state != State::WAITING || !same(wanted.value, value)) {
          continue; /* another number is wanted meanwhile */
        }
        wanted.state = result.successful ? State::HELD : State::REFUSED;
        wanted.why = result.successful ? "" : controller_ + " does not take it: " + result.reason;
      }
      write(); /* the next value */
      rules_.changed();
    });
}

void ControllerSettings::check()
{
  if (writing_ || checking_ || !getter_->service_is_ready()) {
    return;
  }
  std::map<Number, double> asked;
  auto request = std::make_shared<GetParameters::Request>();
  for (const auto & [number, wanted] : wanted_) {
    if (wanted.state == State::HELD || wanted.state == State::UNSURE) {
      asked.emplace(number, wanted.value);
      request->names.push_back(rules_.parameter(number));
    }
  }
  if (asked.empty()) {
    return;
  }
  checking_ = true;
  asked_at_ = std::chrono::steady_clock::now();
  getter_->async_send_request(
    request, [this, asked](rclcpp::Client<GetParameters>::SharedFuture future) {
      checking_ = false;
      const auto & values = future.get()->values;
      /* A controller that has no such setting gives no value at all, also not of the others. */
      const bool all = values.size() == asked.size();
      std::size_t place = 0;
      for (const auto & [number, value] : asked) {
        const auto found = all ? values[place] : rcl_interfaces::msg::ParameterValue();
        ++place;
        auto & wanted = wanted_.at(number);
        if (
          (wanted.state != State::HELD && wanted.state != State::UNSURE) ||
          !same(wanted.value, value)) {
          continue; /* another number is wanted meanwhile */
        }
        if (
          found.type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
          same(found.double_value, value)) {
          wanted.state = State::HELD;
          wanted.why.clear();
          continue;
        }
        RCLCPP_WARN(
          logger_, "%s does not hold %s = %g any more: it is written again", controller_.c_str(),
          rules_.parameter(number).c_str(), value);
        wanted.state = State::WAITING;
        wanted.why = controller_ + " lost it";
      }
      write();
      rules_.changed();
    });
}

void ControllerSettings::step()
{
  if (!setter_->service_is_ready() || !getter_->service_is_ready()) {
    lose(controller_ + " is not there");
    return;
  }
  if ((writing_ || checking_) && std::chrono::steady_clock::now() - asked_at_ > timeout_) {
    lose(controller_ + " does not answer");
  }
  for (auto & [number, wanted] : wanted_) {
    if (wanted.state == State::REFUSED) {
      wanted.state = State::WAITING;
    }
  }
  check();
  write();
}

void ControllerSettings::giveUp()
{
  setter_->prune_pending_requests();
  getter_->prune_pending_requests();
  writing_ = checking_ = false;
}

void ControllerSettings::lose(const std::string & why)
{
  giveUp();
  for (auto & [number, wanted] : wanted_) {
    if (wanted.state == State::OPEN) {
      continue;
    }
    if (wanted.state == State::HELD) {
      wanted.state = State::UNSURE;
    }
    wanted.why = why;
  }
}

std::map<ControllerSettings::Unit, std::string> ControllerSettings::missing() const
{
  std::map<Unit, std::string> units;
  for (const auto & [number, wanted] : wanted_) {
    if (wanted.state != State::HELD && !wanted.unit.first.empty()) {
      auto & why = units[wanted.unit];
      why = why.empty() ? wanted.why : why;
    }
  }
  return units;
}

std::string ControllerSettings::problem(const std::string & what) const
{
  for (const auto & [number, wanted] : wanted_) {
    if (wanted.state != State::HELD) {
      return what + " " + number.first + " is not applied" +
             (wanted.why.empty() ? " yet" : ": " + wanted.why);
    }
  }
  return "";
}

}  // namespace horus_device_calibration
