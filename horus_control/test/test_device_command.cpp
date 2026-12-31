/**
 * @file test_device_command.cpp
 * @brief The range of a command, what it does when no behavior gives it, and which settings are refused.
 */

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "horus_control/safety_controller/device_command.hpp"

using horus_control::CommandSetting;
using horus_control::DeviceCommand;
using horus_control::JointLimits;
using horus_control::makeCommands;

namespace
{

/** The limits of a device with a knee, an ankle and two joints with wrong limits. @return By joint. */
JointLimits device()
{
  joint_limits::JointLimits knee;
  knee.has_position_limits = knee.has_velocity_limits = knee.has_effort_limits = true;
  knee.min_position = 0.0;
  knee.max_position = 1.75;
  knee.max_velocity = 4.0;
  knee.max_effort = 100.0;
  joint_limits::JointLimits ankle = knee;
  ankle.min_position = -0.5;
  ankle.max_position = 0.35;
  joint_limits::JointLimits free; /* a joint without limits */
  joint_limits::JointLimits stuck = knee;
  stuck.max_velocity = 0.0; /* as a URDF exported with velocity="0" */
  return {{"knee", knee}, {"ankle", ankle}, {"free", free}, {"stuck", stuck}};
}

/** Make one command. @param setting Its settings. @return The command. */
DeviceCommand make(const CommandSetting & setting)
{
  return makeCommands({setting}, device()).front();
}

/** Why some settings are refused. @param settings Of the commands. @return The reason, empty if they are not. */
std::string refused(const std::vector<CommandSetting> & settings)
{
  try {
    (void)makeCommands(settings, device());
  } catch (const std::invalid_argument & e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(DeviceCommandTest, PositionMovesNotFasterThanTheVelocity)
{
  const auto knee = make({"knee/position", "keep", {}, {}});
  EXPECT_DOUBLE_EQ(knee.limit(1.0, 0.5, 0.01), 0.54);
  EXPECT_DOUBLE_EQ(knee.limit(0.0, 0.5, 0.01), 0.46);
  EXPECT_DOUBLE_EQ(knee.limit(0.51, 0.5, 0.01), 0.51);
}

TEST(DeviceCommandTest, PositionStopsAtTheEndOfTheRange)
{
  const auto knee = make({"knee/position", "keep", {}, {}});
  double command = 1.7;
  for (int i = 0; i < 100; ++i) {
    command = knee.limit(10.0, command, 0.01);
  }
  EXPECT_DOUBLE_EQ(command, 1.75);
}

TEST(DeviceCommandTest, JointBeyondItsRangeComesBackSlowly)
{
  EXPECT_DOUBLE_EQ(make({"knee/position", "keep", {}, {}}).limit(-1.0, -0.1, 0.01), -0.06);
  /* with the setting, at a tenth of its velocity, and only on the way back */
  const auto knee = makeCommands({{"knee/position", "keep", {}, {}}}, device(), 0.1).front();
  EXPECT_DOUBLE_EQ(knee.limit(1.0, -0.1, 0.01), -0.096);
  EXPECT_DOUBLE_EQ(knee.limit(1.0, 0.5, 0.01), 0.54);
  /* the same when the subject takes less than where the joint is */
  EXPECT_DOUBLE_EQ(knee.limit(0.2, 1.5, 0.01, 0.0, 1.0), 1.496);
}

TEST(DeviceCommandTest, TheSubjectOnlyMakesTheRangeSmaller)
{
  const double none = std::numeric_limits<double>::quiet_NaN();
  const auto knee = make({"knee/position", "keep", {}, {}});
  EXPECT_DOUBLE_EQ(knee.limit(1.0, 0.99, 1.0, none, 0.5), 0.5);
  EXPECT_DOUBLE_EQ(knee.limit(0.0, 0.5, 1.0, 0.3, none), 0.3);
  EXPECT_DOUBLE_EQ(knee.limit(3.0, 1.0, 1.0, none, 2.5), 1.75); /* never larger */
}

TEST(DeviceCommandTest, TorqueAndVelocityAreCutBothWays)
{
  const auto torque = make({"knee/effort", "0", {}, {}});
  EXPECT_DOUBLE_EQ(torque.limit(500.0, 0.0, 0.01), 100.0);
  EXPECT_DOUBLE_EQ(torque.limit(-500.0, 0.0, 0.01), -100.0);
  const auto velocity = make({"knee/velocity", "0", {}, {}});
  EXPECT_DOUBLE_EQ(velocity.limit(9.0, 0.0, 0.01), 4.0);
  EXPECT_DOUBLE_EQ(velocity.limit(-9.0, 0.0, 0.01), -4.0);
}

TEST(DeviceCommandTest, AnyOtherCommandStaysInTheRangeOfItsSettings)
{
  const auto channel = make({"right_soleus/pulse_width", "0", 0.0, 0.0003});
  EXPECT_FALSE(channel.position);
  EXPECT_FALSE(channel.pushes);
  EXPECT_EQ(channel.owner, "right_soleus");
  EXPECT_DOUBLE_EQ(channel.limit(0.0002, 0.0, 0.01), 0.0002); /* it may jump */
  EXPECT_DOUBLE_EQ(channel.limit(0.001, 0.0, 0.01), 0.0003);
  EXPECT_DOUBLE_EQ(channel.limit(-0.001, 0.0002, 0.01), 0.0);
}

TEST(DeviceCommandTest, TheSettingsOnlyMakeTheRangeOfAJointSmaller)
{
  const auto narrow = make({"knee/position", "keep", 0.2, 1.0});
  EXPECT_DOUBLE_EQ(narrow.range.min, 0.2);
  EXPECT_DOUBLE_EQ(narrow.range.max, 1.0);
  const auto wide = make({"knee/position", "keep", -3.0, 3.0});
  EXPECT_DOUBLE_EQ(wide.range.min, 0.0);
  EXPECT_DOUBLE_EQ(wide.range.max, 1.75);
  const auto torque = make({"knee/effort", "0", -20.0, 500.0});
  EXPECT_DOUBLE_EQ(torque.range.min, -20.0);
  EXPECT_DOUBLE_EQ(torque.range.max, 100.0);
}

TEST(DeviceCommandTest, AJointMayHaveSeveralCommandsInTheOrderOfTheSettings)
{
  const auto commands = makeCommands(
    {{"right_soleus/current", "0", 0.0, 0.04},
     {"knee/position", "keep", {}, {}},
     {"knee/effort", "0", {}, {}, "keep"},
     {"knee/velocity", "0.0", {}, {}},
     {"knee/damping", "5.5", 0.0, 10.0, "1e-1"}},
    device());
  ASSERT_EQ(commands.size(), 5U);
  EXPECT_EQ(commands[0].name, "right_soleus/current");
  EXPECT_TRUE(commands[1].position);
  EXPECT_FALSE(commands[1].on_stop); /* it keeps its value */
  EXPECT_FALSE(commands[1].on_idle); /* not given: as on a stop */
  EXPECT_TRUE(commands[2].pushes);
  EXPECT_EQ(commands[2].on_stop, 0.0);
  EXPECT_FALSE(commands[2].on_idle);
  EXPECT_TRUE(commands[3].pushes);
  EXPECT_EQ(commands[3].on_idle, 0.0);
  EXPECT_EQ(commands[4].owner, "knee");
  EXPECT_EQ(commands[4].on_stop, 5.5);
  EXPECT_EQ(commands[4].on_idle, 0.1);
}

TEST(DeviceCommandTest, ATorqueRisesWithItsRateAndEndsAtOnce)
{
  const auto torque = make({"knee/effort", "0", {}, {}, "", 200.0});
  EXPECT_DOUBLE_EQ(torque.limit(50.0, 0.0, 0.01), 2.0);
  EXPECT_DOUBLE_EQ(torque.limit(-50.0, 0.0, 0.01), -2.0);
  /* a number of the settings does not wait for the rate */
  EXPECT_DOUBLE_EQ(torque.rest(torque.on_stop, 50.0, 0.01), 0.0);
  EXPECT_DOUBLE_EQ(torque.rest({}, 50.0, 0.01), 50.0); /* keep */
  /* a position only gets slower */
  EXPECT_DOUBLE_EQ(make({"knee/position", "keep", {}, {}, "", 1.0}).rate, 1.0);
  EXPECT_DOUBLE_EQ(make({"knee/position", "keep", {}, {}, "", 9.0}).rate, 4.0);
}

TEST(DeviceCommandTest, APositionGoesToItsNumberAsFastAsItsJointMay)
{
  const auto knee = make({"knee/position", "1.0", {}, {}, "keep"});
  EXPECT_DOUBLE_EQ(knee.rest(knee.on_stop, 0.5, 0.01), 0.54);
  EXPECT_DOUBLE_EQ(knee.rest(knee.on_stop, 0.99, 0.01), 1.0);
  EXPECT_DOUBLE_EQ(knee.rest(knee.on_stop, 0.79, 0.01, 0.0, 0.8), 0.8); /* the subject takes less */
  EXPECT_DOUBLE_EQ(knee.rest(knee.on_idle, 0.5, 0.01), 0.5);
}

TEST(DeviceCommandTest, APositionGoesOnFromWhereItsJointIs)
{
  const double unknown = std::numeric_limits<double>::quiet_NaN();
  const auto knee = make({"knee/position", "keep", {}, {}});
  EXPECT_DOUBLE_EQ(knee.from(0.5, 0.52, 0.05), 0.5);
  EXPECT_DOUBLE_EQ(knee.from(0.5, 0.7, 0.05), 0.7);
  EXPECT_DOUBLE_EQ(knee.from(0.5, 0.3, 0.05), 0.3);
  EXPECT_DOUBLE_EQ(knee.from(0.5, unknown, 0.05), 0.5);
  /* a torque has nothing to do with where the joint is */
  EXPECT_DOUBLE_EQ(make({"knee/effort", "0", {}, {}}).from(20.0, 0.7, 0.05), 20.0);
}

TEST(DeviceCommandTest, WarnsOfWhatMovesAJointWithoutABehavior)
{
  EXPECT_EQ(make({"knee/position", "keep", {}, {}}).warning(), "");
  EXPECT_NE(make({"knee/position", "0.5", {}, {}}).warning(), "");
  EXPECT_NE(make({"knee/position", "keep", {}, {}, "0.5"}).warning(), "");
  EXPECT_EQ(make({"knee/effort", "0", {}, {}}).warning(), "");
  EXPECT_NE(make({"knee/effort", "0", {}, {}, "keep"}).warning(), "");
  EXPECT_NE(make({"knee/velocity", "keep", {}, {}}).warning(), "");
  EXPECT_EQ(make({"knee/stiffness", "keep", 0.0, 300.0}).warning(), "");
  EXPECT_EQ(make({"knee/stiffness", "20", 0.0, 300.0}).warning(), "");
}

TEST(DeviceCommandTest, RefusesWhatHasNoRangeOrNoValue)
{
  using Settings = std::vector<CommandSetting>;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(refused(Settings{{"knee/position", "keep", {}, {}}}), "");

  EXPECT_NE(refused(Settings{{"knee", "keep", {}, {}}}), "");
  EXPECT_NE(refused(Settings{{"knee/", "keep", {}, {}}}), "");
  EXPECT_NE(refused(Settings{{"knee/position", "", {}, {}}}), "");
  for (const std::string word : {"zero", "hold", "damp", "5 Nm", " 5", "nan", "inf", "0x5"}) {
    EXPECT_NE(refused(Settings{{"knee/effort", word, {}, {}}}), "") << word;
    EXPECT_NE(refused(Settings{{"knee/effort", "0", {}, {}, word}}), "") << word;
  }
  /* a joint without limits, and one that the device does not have */
  EXPECT_NE(refused(Settings{{"free/position", "keep", {}, {}}}), "");
  EXPECT_NE(refused(Settings{{"elbow/effort", "0", {}, {}}}), "");
  /* a position without a speed limit would jump to its target in one cycle */
  EXPECT_NE(refused(Settings{{"stuck/position", "keep", {}, {}}}), "");
  EXPECT_EQ(refused(Settings{{"stuck/effort", "0", {}, {}}}), "");
  /* a command that is no joint has no range by itself */
  EXPECT_NE(refused(Settings{{"right_soleus/current", "0", {}, {}}}), "");
  EXPECT_NE(refused(Settings{{"right_soleus/current", "0", 0.0, {}}}), "");
  EXPECT_NE(refused(Settings{{"right_soleus/current", "0", 0.04, 0.0}}), "");
  EXPECT_NE(refused(Settings{{"right_soleus/current", "0", 0.0, nan}}), "");
  EXPECT_NE(
    refused(Settings{{"knee/position", "keep", 1.9, {}}}), ""); /* nothing is left of its range */
  /* a number that the range does not hold: a channel whose lowest value is a threshold */
  EXPECT_NE(refused(Settings{{"right_soleus/current", "0", 0.005, 0.04}}), "");
  EXPECT_NE(refused(Settings{{"valve/pressure", "0", -5.0, -1.0}}), "");
  EXPECT_EQ(refused(Settings{{"right_soleus/current", "keep", 0.005, 0.04}}), "");
  EXPECT_NE(refused(Settings{{"right_soleus/current", "keep", 0.005, 0.04, "0.05"}}), "");
  EXPECT_NE(refused(Settings{{"knee/effort", "0", 5.0, {}}}), "");
  EXPECT_NE(refused(Settings{{"knee/position", "1.8", {}, {}}}), "");
  EXPECT_NE(refused(Settings{{"knee/effort", "0", {}, {}, "", 0.0}}), "");
  EXPECT_NE(refused(Settings{{"knee/effort", "0", {}, {}, "", nan}}), "");
}

TEST(DeviceCommandTest, RefusesNothingByItsKind)
{
  using Settings = std::vector<CommandSetting>;
  EXPECT_EQ(refused(Settings{{"knee/position", "0", {}, {}}}), "");
  EXPECT_EQ(refused(Settings{{"knee/velocity", "keep", {}, {}}}), "");
  EXPECT_EQ(refused(Settings{{"knee/effort", "keep", {}, {}}}), "");
  EXPECT_EQ(refused(Settings{{"knee/position", "keep", {}, {}}, {"knee/effort", "0", {}, {}}}), "");
}
