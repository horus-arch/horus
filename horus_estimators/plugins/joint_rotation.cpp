/**
 * @file joint_rotation.cpp
 * @brief Implementation of jointAngles() and jointRotation().
 */

#include "joint_rotation.hpp"

#include <algorithm>
#include <cmath>

#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Vector3.hpp"

namespace horus_estimators
{

JointAngles3 jointAngles(
  const tf2::Quaternion & parent, const tf2::Quaternion & child,
  const std::array<double, 3> & signs)
{
  /* The child as the parent sees it. With R = Ry(a) Rx(b) Rz(c):
       R[0][2] = sin a cos b    R[1][2] = -sin b    R[2][2] = cos a cos b
       R[1][0] = cos b sin c    R[1][1] = cos b cos c */
  const tf2::Matrix3x3 rotation(parent.inverse() * child);
  const double side = std::atan2(rotation[0][2], rotation[2][2]);
  const double front = std::asin(std::clamp(-rotation[1][2], -1.0, 1.0));
  const double along = std::atan2(rotation[1][0], rotation[1][1]);
  return {signs[0] * side, signs[1] * front, signs[2] * along};
}

tf2::Quaternion jointRotation(const JointAngles3 & angles, const std::array<double, 3> & signs)
{
  const tf2::Quaternion side(tf2::Vector3(0.0, 1.0, 0.0), signs[0] * angles[0]);
  const tf2::Quaternion front(tf2::Vector3(1.0, 0.0, 0.0), signs[1] * angles[1]);
  const tf2::Quaternion along(tf2::Vector3(0.0, 0.0, 1.0), signs[2] * angles[2]);
  return side * front * along;
}

}  // namespace horus_estimators
