/**
 * @file joint_monitor.cpp
 * @brief Implementation of JointMonitor and EffortMonitor.
 */

#include "horus_control/safety_controller/joint_monitor.hpp"

#include <algorithm>
#include <cmath>

namespace horus_control
{

void JointMonitor::configure(
  const std::vector<MonitoredJoint> & joints, double range_tolerance, double speed_tolerance,
  double position_timeout)
{
  joints_ = joints;
  range_tolerance_ = range_tolerance;
  speed_tolerance_ = speed_tolerance;
  position_timeout_ = position_timeout;
  allowed_.assign(joints.size(), 0.0);
  from_.assign(joints.size(), std::nan(""));
  unknown_.assign(joints.size(), 0.0);
  elapsed_ = 0.0;
}

void JointMonitor::range(std::size_t index, double min, double max)
{
  auto & joint = joints_[index];
  if (joint.min != min || joint.max != max) {
    joint.min = min;
    joint.max = max;
    allowed_[index] = std::nan(""); /* from where it is now */
  }
}

double JointMonitor::out(std::size_t index, double position) const
{
  return std::max({joints_[index].min - position, position - joints_[index].max, 0.0});
}

void JointMonitor::start(const std::vector<double> & positions)
{
  for (std::size_t i = 0; i < joints_.size() && i < positions.size(); ++i) {
    /* not known yet: it is watched from the first cycle that knows it, as it is then */
    allowed_[i] = std::isfinite(positions[i]) ? out(i, positions[i]) : std::nan("");
    from_[i] = positions[i];
    unknown_[i] = 0.0;
  }
  elapsed_ = 0.0;
}

Violation JointMonitor::update(const std::vector<double> & positions, double period)
{
  Violation broken;
  elapsed_ += period;
  const bool measure = elapsed_ >= kWindow;
  for (std::size_t i = 0; i < joints_.size() && i < positions.size(); ++i) {
    const double position = positions[i];
    unknown_[i] = std::isfinite(position) ? 0.0 : unknown_[i] + period;
    if (broken.reason == Reason::NONE && unknown_[i] > position_timeout_) {
      broken = {Reason::UNKNOWN, i};
    }
    if (!std::isfinite(position)) {
      if (measure) {
        from_[i] =
          position; /* the next time is not judged: it would hold more than its own movement */
      }
      continue;
    }
    const double now = out(i, position);
    allowed_[i] = std::isnan(allowed_[i]) ? now : std::min(allowed_[i], now);
    if (broken.reason == Reason::NONE && now > allowed_[i] + range_tolerance_) {
      broken = {Reason::OUT_OF_RANGE, i};
    }
    if (measure) {
      const double speed = std::abs(position - from_[i]) / elapsed_;
      /* written this way, a joint whose position was not known at the start of the time is not judged */
      if (broken.reason == Reason::NONE && speed > joints_[i].speed * (1.0 + speed_tolerance_)) {
        broken = {Reason::TOO_FAST, i};
      }
      from_[i] = position;
    }
  }
  if (measure) {
    elapsed_ = 0.0;
  }
  return broken;
}

void EffortMonitor::configure(const std::vector<double> & limits, double tolerance, double timeout)
{
  most_.clear();
  for (const double limit : limits) {
    most_.push_back(limit * (1.0 + tolerance));
  }
  timeout_ = timeout;
  start();
}

void EffortMonitor::start()
{
  above_.assign(most_.size(), -1.0);
}

std::optional<std::size_t> EffortMonitor::update(const std::vector<double> & efforts, double period)
{
  std::optional<std::size_t> broken;
  for (std::size_t i = 0; i < most_.size() && i < efforts.size(); ++i) {
    if (std::isnan(efforts[i])) {
      continue;
    }
    if (std::abs(efforts[i]) <= most_[i]) {
      above_[i] = -1.0;
      continue;
    }
    above_[i] = above_[i] < 0.0 ? 0.0 : above_[i] + period;
    if (!broken && above_[i] >= timeout_) {
      broken = i;
    }
  }
  return broken;
}

}  // namespace horus_control
