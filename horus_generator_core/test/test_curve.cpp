/**
 * @file test_curve.cpp
 * @brief The curve passes its points, is smooth and does not overshoot.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "horus_generator_core/curve.hpp"

using horus_generator_core::Curve;

TEST(CurveTest, PassesItsPoints)
{
  const Curve curve({0.0, 1.0, 3.0}, {0.2, 0.8, -0.4});
  EXPECT_DOUBLE_EQ(curve.value(0.0), 0.2);
  EXPECT_DOUBLE_EQ(curve.value(1.0), 0.8);
  EXPECT_DOUBLE_EQ(curve.value(3.0), -0.4);
}

TEST(CurveTest, StaysAtTheEnds)
{
  const Curve curve({0.0, 1.0}, {0.2, 0.8});
  EXPECT_DOUBLE_EQ(curve.value(-5.0), 0.2);
  EXPECT_DOUBLE_EQ(curve.value(5.0), 0.8);
}

TEST(CurveTest, DoesNotOvershoot)
{
  /* a cubic spline goes above 1 and below 0 here */
  const Curve curve({0.0, 1.0, 2.0, 3.0, 4.0}, {0.0, 0.0, 1.0, 1.0, 0.0});
  for (double t = 0.0; t <= 4.0; t += 0.001) {
    EXPECT_GE(curve.value(t), -1e-9);
    EXPECT_LE(curve.value(t), 1.0 + 1e-9);
  }
}

TEST(CurveTest, TakesGivenSlopes)
{
  const Curve curve({0.0, 1.0}, {0.0, 1.0}, {0.5, 0.0});
  EXPECT_NEAR((curve.value(1e-6) - curve.value(0.0)) / 1e-6, 0.5, 1e-3);
}

TEST(CurveTest, CycleJoinsItsEnds)
{
  const Curve curve = Curve::cycle({0.0, 0.5, 1.0, 0.3});
  EXPECT_DOUBLE_EQ(curve.value(0.0), curve.value(1.0));
  const double end = (curve.value(1.0) - curve.value(1.0 - 1e-6)) / 1e-6;
  const double begin = (curve.value(1e-6) - curve.value(0.0)) / 1e-6;
  EXPECT_NEAR(begin, end, 1e-2);
}

TEST(CurveTest, HasNoJumps)
{
  const Curve curve = Curve::cycle({0.52, 0.31, 0.0, -0.17, -0.1, 0.2, 0.45, 0.55});
  for (double t = 0.0; t < 1.0; t += 0.001) {
    EXPECT_LT(std::abs(curve.value(t + 0.001) - curve.value(t)), 0.01);
  }
}

TEST(CurveTest, RefusesWrongPoints)
{
  EXPECT_THROW(Curve({0.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(Curve({0.0, 1.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(Curve({0.0, 0.0}, {1.0, 2.0}), std::invalid_argument);
  EXPECT_THROW(Curve({0.0, 1.0}, {1.0, std::nan("")}), std::invalid_argument);
  EXPECT_THROW(Curve::cycle({0.0, 1.0}), std::invalid_argument);
}
