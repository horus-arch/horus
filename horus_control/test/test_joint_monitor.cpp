/**
 * @file test_joint_monitor.cpp
 * @brief Every rule of JointMonitor and EffortMonitor, without a robot: the range, the speed and the torque of the
 *        joints while a device moves.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "horus_control/safety_controller/joint_monitor.hpp"

using horus_control::EffortMonitor;
using horus_control::JointMonitor;
using horus_control::MonitoredJoint;
using horus_control::Reason;
using horus_control::Violation;

/** @brief Two joints, each with a range of 0 to 1 rad and a speed of 2 rad/s, watched at 100 Hz. */
class JointMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    watch.configure(
      {MonitoredJoint{0.0, 1.0, 2.0}, MonitoredJoint{0.0, 1.0, 2.0}}, 0.05, 0.5, 0.05);
  }

  /**
   * @brief Move the first joint from one position to another at a speed, one cycle at a time.
   * @param from   Where it starts [rad].
   * @param to     Where it ends [rad].
   * @param speed  How fast [rad/s].
   * @return The first rule that was broken, or none.
   */
  Reason move(double from, double to, double speed)
  {
    const double step = speed * kPeriod * (to > from ? 1.0 : -1.0);
    for (double at = from; std::abs(to - at) > 1e-9;) {
      at = std::abs(to - at) < std::abs(step) ? to : at + step;
      const Violation broken = watch.update({at, 0.5}, kPeriod);
      if (broken.reason != Reason::NONE) {
        EXPECT_EQ(broken.index, 0U);
        return broken.reason;
      }
    }
    return Reason::NONE;
  }

  static constexpr double kPeriod = 0.01; /**< [s] */
  JointMonitor watch;                     /**< what is tested */
};

TEST_F(JointMonitorTest, AJointInsideItsRangeIsFine)
{
  watch.start({0.5, 0.5});
  EXPECT_EQ(move(0.5, 1.0, 2.0), Reason::NONE);
  EXPECT_EQ(move(1.0, 1.04, 0.5), Reason::NONE); /* inside the tolerance */
}

TEST_F(JointMonitorTest, AJointThatLeavesItsRangeStops)
{
  watch.start({0.5, 0.5});
  EXPECT_EQ(move(0.5, 1.1, 1.0), Reason::OUT_OF_RANGE);
}

TEST_F(JointMonitorTest, AJointOutOfItsRangeMayComeBackButNotGoFartherOut)
{
  watch.start({1.2, 0.5});
  EXPECT_EQ(move(1.2, 1.24, 0.5), Reason::NONE);        /* the tolerance holds from where it was */
  EXPECT_EQ(move(1.24, 1.1, 1.0), Reason::NONE);        /* it comes back */
  EXPECT_EQ(move(1.1, 1.2, 1.0), Reason::OUT_OF_RANGE); /* and may not go back out */
}

TEST_F(JointMonitorTest, AJointThatIsTooFastStops)
{
  watch.start({0.2, 0.5});
  EXPECT_EQ(move(0.2, 0.8, 2.9), Reason::NONE); /* below 2 rad/s and half */
  watch.start({0.2, 0.5});
  EXPECT_EQ(move(0.2, 0.8, 3.5), Reason::TOO_FAST);
}

TEST_F(JointMonitorTest, ASpeedIsAMeanSoNoiseDoesNotStop)
{
  watch.start({0.5, 0.5});
  /* noise of 0.02 rad up and down is 4 rad/s from one cycle to the next, and at most 0.8 rad/s over 0.05 s */
  for (int i = 0; i < 100; ++i) {
    const double noise = (i % 2 == 0 ? 0.02 : -0.02);
    EXPECT_EQ(watch.update({0.5 + noise, 0.5}, kPeriod).reason, Reason::NONE);
  }
  for (int i = 0; i < 100;
       ++i) { /* a jump of 0.05 rad for one cycle is 5 rad/s, over 0.05 s at most 1 */
    EXPECT_EQ(watch.update({0.5 + (i % 10 == 0 ? 0.05 : 0.0), 0.5}, kPeriod).reason, Reason::NONE);
  }
}

TEST_F(JointMonitorTest, AJointThatIsNotKnownIsNotJudged)
{
  watch.start({std::nan(""), 0.5});
  EXPECT_EQ(watch.update({std::nan(""), 0.5}, kPeriod).reason, Reason::NONE);
  EXPECT_EQ(
    watch.update({1.3, 0.5}, kPeriod).reason, Reason::NONE); /* where it is first known counts */
  EXPECT_EQ(move(1.3, 1.4, 1.0), Reason::OUT_OF_RANGE);
}

TEST_F(JointMonitorTest, AJointThatStaysUnknownStops)
{
  const double unknown = std::numeric_limits<double>::quiet_NaN();
  watch.start({0.5, 0.5});
  for (int i = 0; i < 5; ++i) { /* 0.05 s: a value that is missing now and then does not stop it */
    EXPECT_EQ(watch.update({0.5, unknown}, kPeriod).reason, Reason::NONE);
  }
  EXPECT_EQ(watch.update({0.5, 0.5}, kPeriod).reason, Reason::NONE);
  Violation broken;
  for (int i = 0; i < 7; ++i) {
    broken = watch.update({0.5, unknown}, kPeriod);
  }
  EXPECT_EQ(broken.reason, Reason::UNKNOWN);
  EXPECT_EQ(broken.index, 1U);
}

TEST_F(JointMonitorTest, AJointWithoutLimitsIsNotWatched)
{
  watch.configure({MonitoredJoint{}}, 0.05, 0.5, 0.05);
  watch.start({0.0});
  EXPECT_EQ(watch.update({100.0}, kPeriod).reason, Reason::NONE);
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(watch.update({100.0 + i * 10.0}, kPeriod).reason, Reason::NONE);
  }
}

TEST(WatchRangeTest, ANewRangeCountsFromWhereTheJointIs)
{
  JointMonitor watch;
  watch.configure({MonitoredJoint{0.0, 2.0, 10.0}}, 0.05, 0.5, 0.05);
  watch.start({1.5});
  EXPECT_EQ(watch.update({1.5}, 0.01).reason, Reason::NONE);
  watch.range(0, 0.0, 1.0); /* the subject takes less than where the joint is */
  EXPECT_EQ(watch.update({1.5}, 0.01).reason, Reason::NONE);
  EXPECT_EQ(watch.update({1.4}, 0.01).reason, Reason::NONE);          /* it comes back */
  EXPECT_EQ(watch.update({1.46}, 0.01).reason, Reason::OUT_OF_RANGE); /* and not out again */
  watch.range(0, 0.0, 1.0); /* the same: nothing changes */
  EXPECT_EQ(watch.update({1.46}, 0.01).reason, Reason::OUT_OF_RANGE);
}

/** @brief Two joints of 100 Nm and 60 Nm, which may have a tenth more for 0.05 s, watched at 100 Hz. */
class EffortMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override { watch.configure({100.0, 60.0}, 0.1, 0.05); }

  /**
   * @brief Several equal cycles.
   * @param cycles  How many.
   * @param first   Torque of the first joint [Nm].
   * @param second  Torque of the second joint [Nm].
   * @return What the last one said.
   */
  std::optional<std::size_t> steps(int cycles, double first, double second)
  {
    std::optional<std::size_t> broken;
    for (int i = 0; i < cycles; ++i) {
      broken = watch.update({first, second}, 0.01);
    }
    return broken;
  }

  EffortMonitor watch; /**< what is tested */
};

TEST_F(EffortMonitorTest, ATorqueThatStaysTooHighStops)
{
  EXPECT_FALSE(steps(100, 109.0, 0.0)); /* inside the tolerance */
  EXPECT_FALSE(steps(5, 111.0, 0.0));
  EXPECT_EQ(steps(2, 111.0, 0.0), 0U);
  EXPECT_FALSE(steps(5, 0.0, -67.0)); /* both ways, each joint by its own limit */
  EXPECT_EQ(steps(2, 0.0, -67.0), 1U);
}

TEST_F(EffortMonitorTest, APeakIsNoFault)
{
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(steps(4, 200.0, 0.0));
    EXPECT_FALSE(steps(1, 50.0, 0.0));
  }
  EXPECT_FALSE(steps(4, 200.0, 0.0));
  watch.start(); /* the next movement begins without the time of this one */
  EXPECT_FALSE(steps(4, 200.0, 0.0));
}

TEST_F(EffortMonitorTest, AValueThatIsNotANumberSaysNothing)
{
  EXPECT_FALSE(steps(5, 200.0, 0.0));
  EXPECT_FALSE(steps(100, std::nan(""), 0.0)); /* it does not count */
  EXPECT_EQ(steps(2, 200.0, 0.0), 0U);         /* and it did not start the time again */
}

TEST_F(EffortMonitorTest, WithoutATimeTheFirstSampleCounts)
{
  watch.configure({100.0}, 0.0, 0.0);
  EXPECT_FALSE(watch.update({100.0}, 0.01));
  EXPECT_EQ(watch.update({100.1}, 0.0), 0U);
}
