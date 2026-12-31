/**
 * @file joint_rotation.hpp
 * @brief The three angles of a joint of the body, from the orientations of the two segments that it connects.
 *
 * A joint of the body model is three hinges: sagittal, frontal, transverse, from the parent to the child. The
 * child is turned first about the side axis of the body (y), then about the front axis (x), then about the long
 * axis (z). The rotation between the two segments is taken apart into these three turns. It is the method that
 * the makers of inertial motion capture describe: the difference between the orientation of two segments, as
 * angles in the order flexion, abduction, rotation.
 *
 * Near a frontal angle of a quarter turn the other two cannot be told apart, and past it the frontal angle is read
 * wrong. The legs and the trunk do not come close to that; a shoulder lifted to the side can.
 */

#ifndef JOINT_ROTATION_HPP_
#define JOINT_ROTATION_HPP_

#include <array>

#include "horus_estimators/joint_angles_method.hpp"
#include "tf2/LinearMath/Quaternion.hpp"

namespace horus_estimators
{

/**
 * @brief Take the rotation between two segments apart into the angles of the three hinges of their joint.
 * @param parent  Orientation of the segment that the joint hangs on, in any frame.
 * @param child   Orientation of the other segment, in the same frame.
 * @param signs   For each hinge, +1 when a positive angle turns about +y, +x and +z, and -1 when about the
 *                opposite axis.
 * @return The three angles [rad]. Both segments standing in the pose of zero give three zeros.
 */
JointAngles3 jointAngles(
  const tf2::Quaternion & parent, const tf2::Quaternion & child,
  const std::array<double, 3> & signs);

/**
 * @brief The rotation that three angles of a joint give: the opposite of jointAngles().
 * @param angles  Sagittal, frontal, transverse [rad].
 * @param signs   As in jointAngles().
 * @return The orientation of the child in the frame of the parent.
 */
tf2::Quaternion jointRotation(const JointAngles3 & angles, const std::array<double, 3> & signs);

}  // namespace horus_estimators

#endif  // JOINT_ROTATION_HPP_
