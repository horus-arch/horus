/**
 * @file joint_path.cpp
 * @brief Implementation of JointPath.
 */

#include "horus_generator_core/joint_path.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace horus_generator_core
{

namespace
{
constexpr double kStopping =
  0.5; /**< a joint that moves at the start loses its velocity in this time [s] */
}  // namespace

JointPath::JointPath(std::vector<double> times, std::vector<JointPoints> joints)
: times_(std::move(times)), joints_(std::move(joints)), time_(0.0)
{
  if (times_.empty() || joints_.empty()) {
    throw std::invalid_argument("a path needs at least one joint and one point");
  }
  if (times_.front() <= 0.0) {
    throw std::invalid_argument("the first point of a path must be later than its start");
  }
  JointStates zero;
  for (const auto & joint : joints_) {
    if (joint.positions.size() != times_.size()) {
      throw std::invalid_argument(joint.joint + " needs one position per time");
    }
    if (!joint.velocities.empty() && joint.velocities.size() != times_.size()) {
      throw std::invalid_argument(joint.joint + " needs one velocity per time, or none");
    }
    zero[joint.joint] = JointState{};
  }
  start(zero); /* so that wrong points are found now and not when it moves */
}

void JointPath::start(const JointStates & now)
{
  std::vector<Curve> curves;
  std::vector<double> velocities;
  std::vector<double> times{0.0};
  times.insert(times.end(), times_.begin(), times_.end());
  for (const auto & joint : joints_) {
    const auto state = now.find(joint.joint);
    if (state == now.end()) {
      throw std::invalid_argument("the position of " + joint.joint + " is not known");
    }
    std::vector<double> positions{state->second.position};
    positions.insert(positions.end(), joint.positions.begin(), joint.positions.end());
    if (joint.velocities.empty()) {
      curves.emplace_back(times, std::move(positions));
    } else {
      std::vector<double> slopes{0.0};
      slopes.insert(slopes.end(), joint.velocities.begin(), joint.velocities.end());
      curves.emplace_back(times, std::move(positions), std::move(slopes));
    }
    velocities.push_back(state->second.velocity);
  }
  curves_ = std::move(curves);
  velocities_ = std::move(velocities);
  time_ = 0.0;
}

JointCommands JointPath::update(double period)
{
  time_ = std::min(time_ + period, duration());
  JointCommands commands;
  commands.reserve(joints_.size());
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    commands.push_back(
      {joints_[i].joint, "position", curves_[i].value(time_) + stopping(velocities_[i])});
  }
  return commands;
}

double JointPath::stopping(double velocity) const
{
  const double longest = std::min(kStopping, times_.front());
  if (time_ >= longest) {
    return 0.0;
  }
  const double left = 1.0 - time_ / longest;
  return velocity * time_ * left * left; /* slope `velocity` at the start, 0 at the end */
}

double JointPath::progress() const
{
  return duration() > 0.0 ? time_ / duration() : 1.0;
}

}  // namespace horus_generator_core
