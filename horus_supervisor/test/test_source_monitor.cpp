/**
 * @file test_source_monitor.cpp
 * @brief Which problem is a fault, which a warning, and what is only waited for.
 */

#include <gtest/gtest.h>

#include "horus_supervisor/source_monitor.hpp"

using horus_supervisor::Level;
using horus_supervisor::SourceMonitor;

/** @brief A session that needs the device, and has a sensor that is only recorded. */
class SourceMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override { monitor.configure({"device"}, 2.0); }
  SourceMonitor monitor;
};

TEST_F(SourceMonitorTest, WaitsForACriticalSourceThatNeverReported)
{
  EXPECT_EQ(monitor.check(100.0).waiting.size(), 1U);
  EXPECT_TRUE(monitor.check(100.0).faults.empty());
  monitor.report("device", Level::OK, "idle", 100.0);
  EXPECT_TRUE(monitor.check(100.0).waiting.empty());
}

TEST_F(SourceMonitorTest, ErrorOfACriticalSourceIsAFault)
{
  monitor.report("device", Level::ERROR, "stopped", 0.0);
  ASSERT_EQ(monitor.check(0.0).faults.size(), 1U);
  EXPECT_EQ(monitor.check(0.0).faults[0], "device: stopped");
  monitor.report("device", Level::WARN, "stopped", 0.1);
  EXPECT_TRUE(monitor.check(0.1).faults.empty());
  EXPECT_EQ(monitor.check(0.1).warnings.size(), 1U);
}

TEST_F(SourceMonitorTest, SilenceOfACriticalSourceIsAFault)
{
  monitor.report("device", Level::OK, "idle", 0.0);
  EXPECT_TRUE(monitor.check(1.9).faults.empty());
  ASSERT_EQ(monitor.check(2.1).faults.size(), 1U);
  EXPECT_EQ(monitor.check(2.1).faults[0], "device: silent");
  monitor.report("device", Level::STALE, "", 3.0);
  EXPECT_EQ(monitor.check(3.0).faults.size(), 1U);
}

TEST_F(SourceMonitorTest, SourcesOfADeviceSwitchedOffAreLeftOut)
{
  monitor.configure({"/devices/arm/safety_controller", "/devices/legs/safety_controller"}, 2.0);
  monitor.report("/devices/arm/safety_controller", Level::ERROR, "stopped", 0.0);
  monitor.report("/devices/arm/calibration", Level::WARN, "old", 0.0);
  const auto problems = monitor.check(0.0, {"/devices/arm/"});
  EXPECT_TRUE(problems.faults.empty());
  EXPECT_TRUE(problems.warnings.empty());
  ASSERT_EQ(problems.waiting.size(), 1U); /* the other device is still waited for */
  EXPECT_EQ(problems.waiting[0], "/devices/legs/safety_controller has not reported yet");
}

/** @brief A session that needs a device, and the muscle data that a node makes of what a sensor sends. */
class StoppedOnPurpose : public ::testing::Test
{
protected:
  void SetUp() override
  {
    monitor.configure({"/devices/legs/safety_controller", "/sensors/emg", "/human/emg"}, 2.0);
    all(0.0, Level::OK, Level::OK);
  }

  /**
   * @brief Every source reports.
   * @param now     The time [s].
   * @param sensor  How the sensor is.
   * @param human   How the node is that lives on its data.
   */
  void all(double now, Level sensor, Level human)
  {
    monitor.report("/devices/legs/safety_controller", Level::OK, "idle", now);
    monitor.report("/sensors/emg", sensor, "sensor", now);
    monitor.report("/human/emg", human, "no data", now);
  }

  SourceMonitor monitor;
};

TEST_F(StoppedOnPurpose, BlocksAStartAndIsNoFaultWhileNothingMoves)
{
  monitor.stopped({"/sensors/emg"}, 1.0);
  all(1.0, Level::ERROR, Level::ERROR); /* what the sensor still says is not listened to */
  auto problems = monitor.check(1.0);
  EXPECT_TRUE(problems.faults.empty());
  EXPECT_EQ(
    problems.waiting,
    (std::vector<std::string>{"/sensors/emg is stopped: start it", "/human/emg: no data"}));
  EXPECT_TRUE(problems.warnings.empty());

  /* it is started again: each is waited for until it works */
  monitor.stopped({}, 2.0);
  all(2.0, Level::ERROR, Level::ERROR);
  problems = monitor.check(2.0);
  EXPECT_TRUE(problems.faults.empty());
  EXPECT_EQ(problems.waiting.size(), 2U);
  all(3.0, Level::OK, Level::OK);
  EXPECT_TRUE(monitor.check(3.0).waiting.empty());

  /* from then on an error is one again */
  all(4.0, Level::OK, Level::ERROR);
  EXPECT_EQ(monitor.check(4.0).faults.size(), 1U);
}

TEST_F(StoppedOnPurpose, IsAFaultDuringAMotion)
{
  monitor.stopped({"/sensors/emg"}, 1.0);
  all(1.0, Level::OK, Level::ERROR);
  const auto problems = monitor.check(1.0, {}, true);
  EXPECT_TRUE(problems.waiting.empty());
  EXPECT_EQ(problems.faults.size(), 2U);
}

TEST_F(StoppedOnPurpose, IsAFaultDuringAMotionUntilItReportsAgain)
{
  /* stopped and started again before anybody looked, and it does not come back */
  monitor.stopped({"/sensors/emg"}, 1.0);
  monitor.stopped({}, 1.1);
  const auto problems = monitor.check(1.2, {}, true);
  EXPECT_EQ(problems.faults, (std::vector<std::string>{"/sensors/emg has not reported yet"}));
  EXPECT_EQ(monitor.check(1.2).waiting.size(), 1U);
}

TEST_F(StoppedOnPurpose, NeverExcusesADevice)
{
  monitor.stopped({"/sensors/emg"}, 1.0);
  monitor.report("/devices/legs/safety_controller", Level::ERROR, "stopped", 1.0);
  EXPECT_EQ(monitor.check(1.0).faults.size(), 1U);
}

TEST_F(StoppedOnPurpose, ANodeThatNobodyNeedsIsNotEvenAWarning)
{
  monitor.report("/sensors/insoles", Level::OK, "", 0.0);
  monitor.stopped({"/sensors/insoles"}, 1.0);
  all(5.0, Level::OK, Level::OK);
  monitor.stopped({"/sensors/insoles"}, 5.0);
  const auto problems = monitor.check(5.0);
  EXPECT_TRUE(problems.faults.empty() && problems.waiting.empty() && problems.warnings.empty());
}

TEST_F(StoppedOnPurpose, CountsOnlyWhileSomebodySaysSo)
{
  monitor.stopped({"/sensors/emg"}, 1.0);
  all(
    4.0, Level::OK,
    Level::OK); /* the lifecycle manager is silent: what the sensor says counts again */
  EXPECT_TRUE(monitor.check(4.0).waiting.empty());
}

TEST_F(SourceMonitorTest, ProblemOfAnotherSourceIsAWarning)
{
  monitor.report("device", Level::OK, "idle", 10.0);
  monitor.report("sensor", Level::ERROR, "unplugged", 10.0);
  monitor.report("other", Level::OK, "", 0.0);
  const auto problems = monitor.check(10.0);
  EXPECT_TRUE(problems.faults.empty());
  EXPECT_EQ(problems.warnings.size(), 2U);
}
