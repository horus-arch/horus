/**
 * @file test_joint_rotation.cpp
 * @brief The angles of a joint: what three hinges turned is found again, whatever the frame of the sensors.
 */

#include <gtest/gtest.h>

#include "joint_rotation.hpp"
#include "tf2/LinearMath/Vector3.hpp"

using horus_estimators::jointAngles;
using horus_estimators::JointAngles3;
using horus_estimators::jointRotation;

namespace
{

constexpr std::array<double, 3> kKnee{1.0, -1.0, 1.0}; /**< hinges of a right knee: +y, -x, +z */
constexpr std::array<double, 3> kHip{-1.0, 1.0, -1.0}; /**< hinges of a left hip: -y, +x, -z */

}  // namespace

TEST(JointRotation, TwoSegmentsInTheSamePoseGiveZero)
{
  const tf2::Quaternion any(tf2::Vector3(1.0, 2.0, 3.0).normalized(), 0.8);
  const auto angles = jointAngles(any, any, kKnee);
  for (const double angle : angles) {
    EXPECT_NEAR(angle, 0.0, 1e-12);
  }
}

TEST(JointRotation, WhatTheHingesTurnedIsFoundAgain)
{
  for (const auto & signs : {kKnee, kHip}) {
    for (const JointAngles3 & turned :
         {JointAngles3{0.9, 0.0, 0.0}, JointAngles3{0.0, 0.3, 0.0}, JointAngles3{0.0, 0.0, -0.4},
          JointAngles3{1.2, -0.25, 0.35}, JointAngles3{-0.6, 0.2, -0.5}}) {
      const auto found =
        jointAngles(tf2::Quaternion::getIdentity(), jointRotation(turned, signs), signs);
      for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(found[i], turned[i], 1e-9);
      }
    }
  }
}

TEST(JointRotation, TheFrameOfTheSensorsDoesNotMatter)
{
  const JointAngles3 turned{0.7, 0.1, -0.2};
  const tf2::Quaternion parent(
    tf2::Vector3(0.3, -1.0, 0.5).normalized(), 1.1); /* the person is turned */
  const auto found = jointAngles(parent, parent * jointRotation(turned, kHip), kHip);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(found[i], turned[i], 1e-9);
  }
}

TEST(JointRotation, AFlexedKneeIsATurnAboutTheSideAxis)
{
  /* The shank goes back when it turns about the axis to the left. */
  const tf2::Quaternion shank(tf2::Vector3(0.0, 1.0, 0.0), 0.5);
  const auto angles = jointAngles(tf2::Quaternion::getIdentity(), shank, kKnee);
  EXPECT_NEAR(angles[0], 0.5, 1e-12);
  EXPECT_NEAR(angles[1], 0.0, 1e-12);
  EXPECT_NEAR(angles[2], 0.0, 1e-12);
}
