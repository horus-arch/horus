/**
 * @file builtin_generators.cpp
 * @brief Reads a trajectory that another program made.
 */

#include "horus_generator_server/builtin_generators.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp/duration.hpp"

namespace horus_generator_server
{

Trajectory::Trajectory(const trajectory_msgs::msg::JointTrajectory & msg)
{
  std::vector<double> times;
  std::vector<horus_generator_core::JointPoints> joints;
  for (const auto & name : msg.joint_names) {
    joints.push_back({name, {}, {}});
  }
  const bool velocities = std::all_of(
    msg.points.begin(), msg.points.end(),
    [&joints](const auto & point) { return point.velocities.size() == joints.size(); });
  for (const auto & point : msg.points) {
    const double time = rclcpp::Duration(point.time_from_start).seconds();
    if (times.empty() && time <= 0.0 && msg.points.size() > 1) {
      continue;
    }
    if (point.positions.size() != joints.size()) {
      throw std::invalid_argument("every point needs one position per joint");
    }
    times.push_back(time);
    for (std::size_t i = 0; i < joints.size(); ++i) {
      joints[i].positions.push_back(point.positions[i]);
      if (velocities) {
        joints[i].velocities.push_back(point.velocities[i]);
      }
    }
  }
  path_ = horus_generator_core::JointPath(std::move(times), std::move(joints));
}

}  // namespace horus_generator_server
