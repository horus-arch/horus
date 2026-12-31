/**
 * @file test_joint_path.cpp
 * @brief A path starts where the joints are and ends at its last point.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "horus_generator_core/joint_path.hpp"

using horus_generator_core::JointPath;
using horus_generator_core::JointStates;

/** The knee bent at 1 rad and the hip straight. */
const JointStates kNow{{"hip", {0.0, 0.0}}, {"knee", {1.0, 0.0}}, {"other", {5.0, 0.0}}};

TEST(JointPathTest, GoesFromHereToThePoint)
{
  JointPath path({2.0}, {{"hip", {0.4}, {}}, {"knee", {0.0}, {}}});
  path.start(kNow);
  auto command = path.update(0.0);
  ASSERT_EQ(command.size(), 2U);
  EXPECT_EQ(command[1].joint, "knee");
  EXPECT_EQ(command[1].quantity, "position");
  EXPECT_DOUBLE_EQ(command[1].value, 1.0);
  command = path.update(1.0);
  EXPECT_NEAR(command[1].value, 0.5, 1e-9);
  EXPECT_NEAR(path.progress(), 0.5, 1e-9);
  EXPECT_FALSE(path.finished());
  command = path.update(1.5);
  EXPECT_DOUBLE_EQ(command[0].value, 0.4);
  EXPECT_DOUBLE_EQ(command[1].value, 0.0);
  EXPECT_TRUE(path.finished());
}

TEST(JointPathTest, StartsAndEndsSlowly)
{
  JointPath path({2.0}, {{"knee", {0.0}, {}}});
  path.start(kNow);
  EXPECT_NEAR(path.update(0.01)[0].value, 1.0, 1e-3);
  path.update(1.98);
  EXPECT_NEAR(path.update(0.0)[0].value, 0.0, 1e-3);
}

TEST(JointPathTest, ContinuesWithTheVelocityItHas)
{
  JointPath path({2.0}, {{"knee", {0.0}, {}}});
  path.start({{"knee", {1.0, -0.5}}});
  EXPECT_NEAR((path.update(1e-4)[0].value - 1.0) / 1e-4, -0.5, 1e-2);
}

TEST(JointPathTest, AJointThatMovesStopsSoonHoweverLongThePathIs)
{
  for (const double duration : {0.2, 3.0, 20.0}) {
    JointPath path({duration}, {{"knee", {0.1}, {}}});
    path.start({{"knee", {0.8, 1.5}}});
    double highest = 0.0;
    double last = 0.8;
    while (!path.finished()) {
      const double value = path.update(0.001)[0].value;
      highest = std::max(highest, value);
      EXPECT_LT(std::abs(value - last), 0.01);
      last = value;
    }
    EXPECT_LT(highest, 0.8 + 0.12);
    EXPECT_DOUBLE_EQ(last, 0.1);
  }
}

TEST(JointPathTest, CanStartAgain)
{
  JointPath path({1.0}, {{"knee", {0.0}, {}}});
  path.start(kNow);
  path.update(2.0);
  ASSERT_TRUE(path.finished());
  path.start({{"knee", {0.3, 0.0}}});
  EXPECT_FALSE(path.finished());
  EXPECT_DOUBLE_EQ(path.update(0.0)[0].value, 0.3);
}

TEST(JointPathTest, RefusesWrongPaths)
{
  EXPECT_THROW(JointPath({}, {{"knee", {}, {}}}), std::invalid_argument);
  EXPECT_THROW(JointPath({1.0}, {}), std::invalid_argument);
  EXPECT_THROW(JointPath({0.0}, {{"knee", {0.0}, {}}}), std::invalid_argument);
  EXPECT_THROW(JointPath({1.0, 2.0}, {{"knee", {0.0}, {}}}), std::invalid_argument);
  EXPECT_THROW(JointPath({2.0, 1.0}, {{"knee", {0.0, 1.0}, {}}}), std::invalid_argument);
  JointPath path({1.0}, {{"elbow", {0.0}, {}}});
  EXPECT_THROW(path.start(kNow), std::invalid_argument);
}
