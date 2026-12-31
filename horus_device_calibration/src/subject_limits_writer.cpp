/**
 * @file subject_limits_writer.cpp
 * @brief Implementation of SubjectLimitsWriter.
 */

#include "horus_device_calibration/subject_limits_writer.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

namespace horus_device_calibration
{

namespace
{

constexpr char kPosition[] = "/position";    /**< what a joint limit of the body limits */
constexpr char kRange[] = "/position.range"; /**< the setting with the range of a joint */
constexpr double kNone = std::numeric_limits<double>::quiet_NaN(); /**< no limit */

}  // namespace

Range joined(
  const Range & measured, const horus_msgs::msg::JointLimits & body, const Range & device)
{
  const bool own_min = !std::isnan(measured.min) || body.min_given;
  const bool own_max = !std::isnan(measured.max) || body.max_given;
  Range kept = measured;
  if (std::isnan(measured.min)) {
    kept.min = body.min;
  } else if (body.min_given) {
    kept.min = std::fmax(measured.min, body.min);
  }
  if (std::isnan(measured.max)) {
    kept.max = body.max;
  } else if (body.max_given) {
    kept.max = std::fmin(measured.max, body.max);
  }
  if (kept.min >= kept.max) { /* false when one is not a number */
    /* this joint is not a normal one: only what is of the subject counts */
    kept.min = own_min ? kept.min : kNone;
    kept.max = own_max ? kept.max : kNone;
  }
  /* a measured one may be a little outside: the safety controller has a tolerance for it */
  if (std::isnan(measured.min) && kept.min <= device.min) {
    kept.min = kNone;
  }
  if (std::isnan(measured.max) && kept.max >= device.max) {
    kept.max = kNone;
  }
  return kept;
}

SubjectLimitsWriter::SubjectLimitsWriter(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & controller, double timeout,
  const std::string & body, const std::function<void()> & changed)
: ControllerSettings(
    node, controller, timeout,
    /* A limit is written also while a protocol runs: it keeps the device within what the subject takes, also
     * after the safety controller started again. */
    Rules{
      [](const Number & number) { return number.first + "." + number.second; },
      [](const Number &, const Unit &) { return std::string(); }, changed}),
  controller_(controller),
  timeout_(timeout),
  changed_(changed)
{
  if (body.empty()) {
    return;
  }
  body_sub_ = node.create_subscription<BodyState>(
    body, rclcpp::QoS(1).reliable().transient_local(), [this](const BodyState & msg) {
      body_ = msg;
      changed_();
    });
  lister_ = node.create_client<ListParameters>(controller + "/list_parameters");
  reader_ = node.create_client<GetParameters>(controller + "/get_parameters");
}

void SubjectLimitsWriter::measures(const Number & number, const Unit & unit)
{
  measured_[number] = {unit, kNone};
  wantLater(number, unit, "the subject is not known yet");
}

void SubjectLimitsWriter::measured(const Number & number, double limit)
{
  if (const auto found = measured_.find(number); found != measured_.end()) {
    found->second.limit = limit;
  }
}

std::string SubjectLimitsWriter::waiting(const std::string & subject) const
{
  if (!body_sub_) {
    return "";
  }
  const std::string who = subject.empty() ? "nobody" : subject;
  if (!body_ || body_->subject != subject) {
    return "the joint limits of the body of " + who + " are not known yet";
  }
  if (!body_->problem.empty()) {
    return "the joint limits of the body of " + who + " are not known: " + body_->problem;
  }
  return ranges_ ? "" : controller_ + " does not say yet how far the joints of the device go";
}

std::string SubjectLimitsWriter::follow(const std::string & subject)
{
  if (body_sub_ && !ranges_) {
    readRanges();
  }
  const auto why = waiting(subject);
  normal_.clear();
  std::map<Number, double> all;
  for (const auto & [number, one] : measured_) {
    if (why.empty() || !std::isnan(one.limit)) {
      all[number] = one.limit;
    }
  }
  if (why.empty() && body_sub_) {
    for (const auto & [number, limit] : wanted_) {
      all.emplace(number, kNone); /* of the body before, unless this one has it too */
    }
    const auto measured = [this](const Number & number) {
      const auto found = measured_.find(number);
      return found == measured_.end() ? kNone : found->second.limit;
    };
    for (const auto & limits : body_->limits) {
      const auto device = ranges_->find(limits.joint + kPosition);
      if (device == ranges_->end()) {
        continue; /* a joint that the device does not have */
      }
      const Number least{device->first, kSubjectMin};
      const Number most{device->first, kSubjectMax};
      const auto kept = joined({measured(least), measured(most)}, limits, device->second);
      all[least] = kept.min;
      all[most] = kept.max;
      if (
        (!std::isnan(kept.min) && std::isnan(measured(least)) && !limits.min_given) ||
        (!std::isnan(kept.max) && std::isnan(measured(most)) && !limits.max_given)) {
        normal_ += (normal_.empty() ? "" : ", ") + limits.joint;
      }
    }
  }
  for (const auto & [number, limit] : all) {
    const auto last = wanted_.find(number);
    if (
      last != wanted_.end() &&
      (last->second == limit || (std::isnan(last->second) && std::isnan(limit)))) {
      continue; /* it is asked for already */
    }
    wanted_[number] = limit;
    const auto calibration = measured_.find(number);
    want(number, limit, calibration == measured_.end() ? Unit{} : calibration->second.unit);
  }
  return why.empty() && body_sub_ ? problem("the limit of the subject for") : why;
}

void SubjectLimitsWriter::readRanges()
{
  const auto now = std::chrono::steady_clock::now();
  if (
    (asked_at_ && now - *asked_at_ < timeout_) || !lister_->service_is_ready() ||
    !reader_->service_is_ready()) {
    return;
  }
  lister_->prune_pending_requests();
  reader_->prune_pending_requests();
  asked_at_ = now;
  lister_->async_send_request(
    std::make_shared<ListParameters::Request>(),
    [this](rclcpp::Client<ListParameters>::SharedFuture listed) {
      const std::string end = kRange;
      auto request = std::make_shared<GetParameters::Request>();
      for (const auto & name : listed.get()->result.names) {
        if (
          name.size() > end.size() &&
          name.compare(name.size() - end.size(), end.size(), end) == 0) {
          request->names.push_back(name);
        }
      }
      reader_->async_send_request(
        request,
        [this, names = request->names](rclcpp::Client<GetParameters>::SharedFuture answered) {
          const auto & values = answered.get()->values;
          if (values.size() != names.size()) {
            return; /* no answer: it is asked again */
          }
          std::map<std::string, Range> ranges;
          for (std::size_t i = 0; i < names.size(); ++i) {
            const auto & range = values[i].double_array_value;
            if (range.size() == 2) {
              ranges[names[i].substr(0, names[i].rfind('.'))] = {range[0], range[1]};
            }
          }
          ranges_ = ranges;
          changed_();
        });
    });
}

}  // namespace horus_device_calibration
