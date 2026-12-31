/**
 * @file test_calibration_monitor.cpp
 * @brief What a protocol finds missing among the calibrations that it needs, and when a device may not move because
 *        of the limits of the subject.
 */

#include <gtest/gtest.h>

#include "horus_supervisor/calibration_monitor.hpp"

using horus_supervisor::CalibrationMonitor;
using horus_supervisor::CalibrationUnit;

/** @brief Two muscles of an EMG node, and the channel of a stimulator. */
class CalibrationMonitorTest : public ::testing::Test
{
protected:
  /**
   * @brief Let the EMG node say how its muscles are.
   * @param thigh     Whether the thigh has a result.
   * @param hamstring Whether the hamstring has one.
   * @param now       Time [s].
   */
  void emg(bool thigh, bool hamstring, double now)
  {
    monitor.report(
      "/human/emg", {"mvc"},
      {{"mvc", "right_rectus_femoris", thigh}, {"mvc", "right_biceps_femoris", hamstring}}, now);
  }

  CalibrationMonitor monitor; /**< under test */
};

TEST_F(CalibrationMonitorTest, NothingIsNeededWithoutNeeds)
{
  EXPECT_EQ(monitor.missing({}, 100.0), "");
}

TEST_F(CalibrationMonitorTest, EveryUnitMustHaveAResult)
{
  emg(true, false, 100.0);
  EXPECT_EQ(
    monitor.missing({"/human/emg/mvc"}, 100.0),
    "not calibrated: /human/emg mvc right_biceps_femoris");
  emg(false, false, 100.0);
  EXPECT_EQ(
    monitor.missing({"/human/emg/mvc"}, 100.0),
    "not calibrated: /human/emg mvc right_rectus_femoris, right_biceps_femoris");
  emg(true, true, 100.0);
  EXPECT_EQ(monitor.missing({"/human/emg/mvc"}, 100.0), "");
}

TEST_F(CalibrationMonitorTest, ANodeThatNeverSpokeOrIsSilentIsMissing)
{
  EXPECT_EQ(monitor.missing({"/human/emg/mvc"}, 100.0), "/human/emg does not say its calibrations");
  emg(true, true, 100.0);
  EXPECT_EQ(monitor.missing({"/human/emg/mvc"}, 102.5), "");
  /* its last word stays on the latched topic when it dies: an old one is not believed */
  EXPECT_EQ(monitor.missing({"/human/emg/mvc"}, 104.0), "/human/emg does not say its calibrations");
}

TEST_F(CalibrationMonitorTest, ACalibrationWithoutUnitsIsMissing)
{
  /* units appear with their data: a sensor that does not send has none, and nothing is calibrated */
  monitor.report("/human/imus", {"pose"}, {}, 100.0);
  EXPECT_EQ(
    monitor.missing({"/human/imus/pose"}, 100.0),
    "/human/imus has no unit of the calibration 'pose' yet");
  EXPECT_EQ(monitor.unknown("/human/imus/pose", 100.0), ""); /* but it can run: the name is right */
  emg(true, true, 100.0);
  EXPECT_EQ(
    monitor.missing({"/human/emg/offset"}, 100.0),
    "/human/emg has no unit of the calibration 'offset' yet");
}

TEST_F(CalibrationMonitorTest, AWrongNameIsSaid)
{
  EXPECT_EQ(monitor.unknown("/human/emg/mvc", 100.0), "/human/emg does not say its calibrations");
  emg(false, false, 100.0);
  EXPECT_EQ(monitor.unknown("/human/emg/mvc", 100.0), ""); /* it can run without a result */
  EXPECT_EQ(monitor.unknown("/human/emg/mcv", 100.0), "/human/emg has no calibration 'mcv'");
  EXPECT_EQ(monitor.unknown("/human/emg/mvc", 104.0), "/human/emg does not say its calibrations");
}

TEST_F(CalibrationMonitorTest, OnlyTheNamedCalibrationCounts)
{
  monitor.report(
    "/devices/arm/calibration", {"torque_zero", "pulse_width", "current"},
    {{"torque_zero", "right_elbow_sagittal", false},
     {"pulse_width", "right_biceps_brachii", true},
     {"current", "right_biceps_brachii", true}},
    100.0);
  EXPECT_EQ(
    monitor.missing(
      {"/devices/arm/calibration/pulse_width", "/devices/arm/calibration/current"}, 100.0),
    "");
}

TEST_F(CalibrationMonitorTest, EveryProblemIsSaidAtOnce)
{
  emg(true, false, 100.0);
  EXPECT_EQ(
    monitor.missing({"/human/emg/mvc", "/human/imus/pose"}, 100.0),
    "not calibrated: /human/emg mvc right_biceps_femoris; /human/imus does not say its "
    "calibrations");
}

TEST_F(CalibrationMonitorTest, ANeedIsANodeAndACalibration)
{
  EXPECT_EQ(CalibrationMonitor::wrong("/human/emg/mvc"), "");
  EXPECT_EQ(CalibrationMonitor::wrong("/devices/arm/calibration/pulse_width"), "");
  for (const char * need : {"", "mvc", "/mvc", "/human/emg/", "human/emg/mvc"}) {
    EXPECT_NE(CalibrationMonitor::wrong(need), "") << need;
  }
}

/** @brief A device with a limit for each knee, and an offset that is no limit. */
class LimitsTest : public ::testing::Test
{
protected:
  /**
   * @brief Let the calibration node of the device speak at 100 s.
   * @param right    Whether the right knee has a result.
   * @param applied  Whether the safety controller has its limit, or none without a result.
   */
  void says(bool right, bool applied)
  {
    monitor.report(
      "/devices/exo/calibration", {"knee_range", "torque_zero"},
      {{"knee_range", "right_knee_sagittal", right, true, applied},
       {"knee_range", "left_knee_sagittal", true, true, true},
       {"torque_zero", "right_knee_sagittal", false, false, true}},
      100.0, "S01");
  }

  CalibrationMonitor monitor;       /**< under test */
  const std::string subject{"S01"}; /**< selected */
};

TEST_F(LimitsTest, NothingIsAgainstADeviceWhoseLimitsAreApplied)
{
  says(true, true);
  EXPECT_EQ(monitor.againstLimits("exo", subject, 100.0), "");
  EXPECT_EQ(monitor.againstLimits("exo", std::nullopt, 100.0), ""); /* no session */
  EXPECT_TRUE(monitor.withoutLimit("exo").empty()); /* a missing offset is no missing limit */
}

TEST_F(LimitsTest, ALimitThatIsNotAppliedIsAgainstTheDevice)
{
  says(false, false);
  EXPECT_EQ(
    monitor.againstLimits("exo", subject, 100.0),
    "exo: its safety controller has not taken the limits of the subject: right_knee_sagittal "
    "(knee_range)");
  EXPECT_TRUE(monitor.withoutLimit("exo").empty()); /* it is there: it is not applied */
}

TEST_F(LimitsTest, ALimitOfTheBodyThatIsNotKeptIsAgainstTheDevice)
{
  const std::string why = "the joint limits of the body of S01 are not known yet";
  monitor.report("/devices/exo/calibration", {}, {}, 100.0, "S01", why);
  EXPECT_EQ(monitor.againstLimits("exo", subject, 100.0), "exo: " + why);
  says(true, true);
  EXPECT_EQ(monitor.againstLimits("exo", subject, 100.0), "");
}

TEST_F(LimitsTest, ANodeThatNeverSpokeIsAgainstTheDevice)
{
  const std::string why = "its calibration node says nothing: the subject may have limits";
  EXPECT_EQ(monitor.againstLimits("exo", subject, 100.0), "exo: " + why);
  EXPECT_EQ(monitor.againstLimits("exo", std::nullopt, 100.0), "exo: " + why);
  says(true, true);
  EXPECT_EQ(monitor.againstLimits("arm", subject, 100.0), "arm: " + why);
}

TEST_F(LimitsTest, ALimitThatWasNeverMeasuredIsOnlySaid)
{
  says(false, true);
  EXPECT_EQ(monitor.againstLimits("exo", subject, 100.0), "");
  EXPECT_EQ(
    monitor.withoutLimit("exo"),
    std::vector<std::string>{
      "exo: the subject has no measured limit for right_knee_sagittal (knee_range): a normal one "
      "counts, or the full range of the device"});
}

TEST_F(LimitsTest, TheLimitsOfSomebodyElseAreAgainstTheDevice)
{
  says(true, true);
  EXPECT_EQ(
    monitor.againstLimits("exo", "S02", 100.0),
    "exo: it still has the calibrations and limits of S01, not of S02");
  EXPECT_EQ(
    monitor.againstLimits("exo", "", 100.0),
    "exo: it still has the calibrations and limits of S01, not of nobody");
}

TEST_F(LimitsTest, ANodeThatWentSilentIsAgainstTheDevice)
{
  says(true, true);
  EXPECT_EQ(monitor.againstLimits("exo", subject, 102.9), "");
  EXPECT_EQ(
    monitor.againstLimits("exo", subject, 103.1),
    "exo: its calibration node is silent: nobody knows which limits of the subject it keeps");
}
