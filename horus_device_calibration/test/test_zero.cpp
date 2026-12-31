/**
 * @file test_zero.cpp
 * @brief The zero calibration: the mean becomes the offset, a value that was not at rest gives none, each unit
 *        has its own, and a result is used only after it was loaded.
 */

#include <gtest/gtest.h>

#include <limits>

#include "horus_device_calibration/plugins/zero.hpp"

using horus_device_calibration::Zero;

TEST(Zero, TheMeanIsSubtracted)
{
  Zero zero;
  zero.begin("right_knee_sagittal");
  for (const double value : {1.4, 1.5, 1.6, std::numeric_limits<double>::quiet_NaN()}) {
    zero.add("right_knee_sagittal", value);
  }
  const auto result = zero.finish("right_knee_sagittal");
  ASSERT_TRUE(result.ok) << result.summary;
  EXPECT_NEAR(result.data["offset"].as<double>(), 1.5, 1e-12);
  EXPECT_EQ(result.summary, "offset 1.500");

  double sample = 2.0;
  EXPECT_FALSE(zero.apply("right_knee_sagittal", sample)); /* not loaded yet */
  EXPECT_DOUBLE_EQ(sample, 2.0);
  ASSERT_TRUE(zero.load("right_knee_sagittal", result.data));
  EXPECT_TRUE(zero.apply("right_knee_sagittal", sample));
  EXPECT_NEAR(sample, 0.5, 1e-12);
}

TEST(Zero, AValueThatWasNotAtRestGivesNoResult)
{
  Zero zero;
  zero.begin("right_knee_sagittal");
  zero.add("right_knee_sagittal", 0.0);
  zero.add("right_knee_sagittal", 0.6); /* the tolerance is 0.5 */
  const auto result = zero.finish("right_knee_sagittal");
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.summary.find("not at rest"), std::string::npos) << result.summary;
}

TEST(Zero, WithoutDataThereIsNoResult)
{
  Zero zero;
  EXPECT_FALSE(zero.finish("right_knee_sagittal").ok); /* never begun */
  zero.begin("right_knee_sagittal");
  zero.add("right_knee_sagittal", std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(zero.finish("right_knee_sagittal").ok);
}

TEST(Zero, EveryUnitHasItsOwn)
{
  Zero zero;
  YAML::Node data;
  data["offset"] = 2.0;
  ASSERT_TRUE(zero.load("right_knee_sagittal", data));
  double sample = 1.0;
  EXPECT_FALSE(zero.apply("left_knee_sagittal", sample));
  EXPECT_TRUE(zero.apply("right_knee_sagittal", sample));
  EXPECT_DOUBLE_EQ(sample, -1.0);
}

TEST(Zero, ANewCollectionKeepsTheResultInUse)
{
  Zero zero;
  YAML::Node data;
  data["offset"] = 2.0;
  ASSERT_TRUE(zero.load("right_knee_sagittal", data));
  zero.begin("right_knee_sagittal");
  zero.add("right_knee_sagittal", 5.0);
  double sample = 3.0;
  EXPECT_TRUE(zero.apply("right_knee_sagittal", sample));
  EXPECT_DOUBLE_EQ(sample, 1.0);
}

TEST(Zero, AWrongResultIsRefused)
{
  Zero zero;
  YAML::Node data;
  EXPECT_FALSE(zero.load("right_knee_sagittal", data));
  data["offset"] = "much";
  EXPECT_FALSE(zero.load("right_knee_sagittal", data));
  data["offset"] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(zero.load("right_knee_sagittal", data));
}
