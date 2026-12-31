/**
 * @file test_joined_limits.cpp
 * @brief Which limit of a joint counts: the measured one, the one that was typed for the subject, or the normal one.
 */

#include <gtest/gtest.h>

#include <cmath>

#include "horus_device_calibration/subject_limits_writer.hpp"

namespace
{

using horus_device_calibration::joined;
using horus_device_calibration::Range;

constexpr double kNone = std::numeric_limits<double>::quiet_NaN(); /**< no limit */
const Range kDevice{0.0, 1.75};                                    /**< how far the device goes */

/**
 * @brief The limits of a joint of the body.
 * @param min        The least.
 * @param max        The most.
 * @param min_given  Whether the least was typed for the subject.
 * @param max_given  Whether the most was.
 * @return The message.
 */
horus_msgs::msg::JointLimits body(
  double min, double max, bool min_given = false, bool max_given = false)
{
  horus_msgs::msg::JointLimits limits;
  limits.min = min;
  limits.max = max;
  limits.min_given = min_given;
  limits.max_given = max_given;
  return limits;
}

/**
 * @brief Whether a joint goes just this far.
 * @param range  What is asked about.
 * @param min    The least; not a number: no limit.
 * @param max    The most; the same.
 * @return True when both sides are the same.
 */
bool is(const Range & range, double min, double max)
{
  const auto same = [](double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); };
  return same(range.min, min) && same(range.max, max);
}

}  // namespace

TEST(JoinedLimits, TheNormalOneCountsWhereNothingElseIsKnown)
{
  EXPECT_TRUE(is(joined({}, body(0.2, 1.2), kDevice), 0.2, 1.2));
  EXPECT_TRUE(is(joined({kNone, 0.9}, body(0.2, 1.2), kDevice), 0.2, 0.9));
  EXPECT_TRUE(is(joined({}, body(kNone, kNone), kDevice), kNone, kNone));
}

TEST(JoinedLimits, AMeasuredOneCountsAlsoWhenItIsWiderThanTheNormalOne)
{
  EXPECT_TRUE(is(joined({0.1, 1.5}, body(0.2, 1.2), kDevice), 0.1, 1.5));
}

TEST(JoinedLimits, OfAMeasuredAndATypedOneTheNarrowerCounts)
{
  EXPECT_TRUE(is(joined({0.1, 1.5}, body(0.2, 1.2, true, true), kDevice), 0.2, 1.2));
  EXPECT_TRUE(is(joined({0.3, 1.0}, body(0.2, 1.2, true, true), kDevice), 0.3, 1.0));
}

TEST(JoinedLimits, ANormalOneThatDoesNotFitToOneOfTheSubjectIsLeftOut)
{
  EXPECT_TRUE(is(joined({1.3, 1.6}, body(0.2, 1.2), kDevice), 1.3, 1.6));
  EXPECT_TRUE(is(joined({1.3, kNone}, body(0.2, 1.2), kDevice), 1.3, kNone));
  EXPECT_TRUE(is(joined({}, body(0.2, 0.1, false, true), kDevice), kNone, 0.1));
}

TEST(JoinedLimits, LimitsOfTheSubjectThatDoNotFitTogetherAreKeptForTheSafetyControllerToRefuse)
{
  EXPECT_TRUE(is(joined({1.3, 1.6}, body(0.2, 1.2, true, true), kDevice), 1.3, 1.2));
}

TEST(JoinedLimits, OneOfTheBodyBeyondTheDeviceLimitsNothing)
{
  EXPECT_TRUE(is(joined({}, body(-0.02, 2.4), kDevice), kNone, kNone));
  EXPECT_TRUE(is(joined({}, body(-0.02, 2.4, true, true), kDevice), kNone, kNone));
  EXPECT_TRUE(is(joined({-0.02, 1.76}, body(kNone, kNone), kDevice), -0.02, 1.76)); /* measured */
}
