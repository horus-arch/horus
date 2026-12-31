/**
 * @file test_range.cpp
 * @brief The range calibration: the lowest and the highest value become the result, a value that did not move
 *        gives none, it corrects nothing, and a result is used only after it was loaded.
 */

#include <gtest/gtest.h>

#include <limits>

#include "horus_device_calibration/plugins/range.hpp"

using horus_device_calibration::Range;

TEST(Range, TheLowestAndTheHighestAreTheResult)
{
  Range range;
  range.begin("right_knee_sagittal");
  for (const double value : {0.4, 1.2, -0.05, std::numeric_limits<double>::quiet_NaN(), 0.9}) {
    range.add("right_knee_sagittal", value);
  }
  const auto result = range.finish("right_knee_sagittal");
  ASSERT_TRUE(result.ok) << result.summary;
  EXPECT_DOUBLE_EQ(result.data["lowest"].as<double>(), -0.05);
  EXPECT_DOUBLE_EQ(result.data["highest"].as<double>(), 1.2);
  EXPECT_EQ(result.summary, "-0.050 to 1.200");
  EXPECT_EQ(range.numbers(), (std::vector<std::string>{"lowest", "highest"}));

  double sample = 2.0;
  EXPECT_FALSE(range.apply("right_knee_sagittal", sample)); /* not loaded yet */
  ASSERT_TRUE(range.load("right_knee_sagittal", result.data));
  EXPECT_TRUE(range.apply("right_knee_sagittal", sample));
  EXPECT_DOUBLE_EQ(sample, 2.0); /* a limit, no correction */
}

TEST(Range, AValueThatDidNotMoveGivesNoResult)
{
  Range range;
  EXPECT_FALSE(range.finish("right_knee_sagittal").ok); /* never begun */
  range.begin("right_knee_sagittal");
  range.add("right_knee_sagittal", 0.30);
  range.add("right_knee_sagittal", 0.32); /* it must move 0.05 */
  const auto result = range.finish("right_knee_sagittal");
  EXPECT_FALSE(result.ok);
  EXPECT_NE(result.summary.find("did not move"), std::string::npos) << result.summary;
}

TEST(Range, ABeginForgetsWhatWasCollected)
{
  Range range;
  range.begin("right_knee_sagittal");
  range.add("right_knee_sagittal", 0.0);
  range.add("right_knee_sagittal", 1.0);
  range.begin("right_knee_sagittal");
  EXPECT_FALSE(range.finish("right_knee_sagittal").ok);
}

TEST(Range, AWrongFileIsNotLoaded)
{
  Range range;
  YAML::Node crossed;
  crossed["lowest"] = 1.0;
  crossed["highest"] = 0.5;
  EXPECT_FALSE(range.load("right_knee_sagittal", crossed));
  YAML::Node other;
  other["offset"] = 1.0;
  EXPECT_FALSE(range.load("right_knee_sagittal", other));
  double sample = 0.0;
  EXPECT_FALSE(range.apply("right_knee_sagittal", sample));
}
