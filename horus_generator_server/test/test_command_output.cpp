/**
 * @file test_command_output.cpp
 * @brief What a controller on top of the safety controller gets of a movement, and what is left of it at the end.
 */

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "horus_generator_server/command_output.hpp"

using horus_generator_server::CommandOutput;
using Names = std::vector<std::string>;

/** What a PID of two joints takes, in its own order. */
const Names kPid{"knee/position", "hip/position", "knee/velocity", "hip/velocity"};

TEST(CommandOutput, WithoutAControllerTheSafetyControllerTakesAll)
{
  const CommandOutput output;
  EXPECT_TRUE(output.isDirect());
  EXPECT_FALSE(output.takes("knee", "position"));
  EXPECT_EQ(output.missing({}), "");
  EXPECT_TRUE(output.stay({{"knee/position", 0.4}}).empty()); /* the device keeps it by itself */
}

TEST(CommandOutput, AControllerGetsItsValuesInItsOwnOrder)
{
  const CommandOutput output("pid", kPid);
  EXPECT_EQ(output.dofs(), (Names{"knee", "hip"}));
  EXPECT_TRUE(output.takes("hip", "velocity"));
  EXPECT_FALSE(output.takes("biceps", "current"));
  const auto msg = output.message(
    {{"hip/position", 1.0}, {"hip/velocity", 2.0}, {"knee/position", 3.0}, {"knee/velocity", 4.0}});
  EXPECT_EQ(msg.dof_names, (Names{"knee", "hip"}));
  EXPECT_EQ(msg.values, (std::vector<double>{3.0, 1.0}));
  EXPECT_EQ(msg.values_dot, (std::vector<double>{4.0, 2.0}));
}

TEST(CommandOutput, NamesWhatAMovementDoesNotGive)
{
  const CommandOutput output("pid", kPid);
  EXPECT_EQ(output.missing({{"knee/position", 0.1}, {"knee/velocity", 0.0}}), "hip/position");
}

TEST(CommandOutput, KeepsAPoseWithoutMoving)
{
  const CommandOutput output("pid", kPid);
  const CommandOutput::Values sent{
    {"hip/position", 1.0}, {"hip/velocity", 2.0}, {"knee/position", 3.0}, {"knee/velocity", 4.0}};
  const auto commands = output.stay(sent);
  ASSERT_EQ(commands.size(), 4U);
  EXPECT_EQ(commands[0].joint + "/" + commands[0].quantity, "knee/position");
  EXPECT_DOUBLE_EQ(commands[0].value, 3.0);
  EXPECT_EQ(commands[1].joint + "/" + commands[1].quantity, "knee/velocity");
  EXPECT_DOUBLE_EQ(commands[1].value, 0.0);

  EXPECT_TRUE(output.stay({{"knee/position", 3.0}}).empty()); /* it ended before it began */
  EXPECT_TRUE(CommandOutput("torque", {"knee/effort"}).stay({{"knee/effort", 5.0}}).empty());
}

TEST(CommandOutput, KeepsNoTorqueOfTheMovementBefore)
{
  /* a guide of both joints is replaced by one of the hip alone: from rest it would be refused, and here too */
  const CommandOutput torque("gravity", {"hip/effort", "knee/effort"});
  const auto before =
    CommandOutput::values({}, {{"hip", "effort", 12.0}, {"knee", "effort", 25.0}});
  const auto now = CommandOutput::values(torque.stay(before), {{"hip", "effort", 5.0}});
  EXPECT_EQ(torque.missing(now), "knee/effort");
}

TEST(CommandOutput, KeepsThePositionOfAJointThatTheNextMovementDoesNotName)
{
  const CommandOutput output("pid", kPid);
  const CommandOutput::Values before{
    {"hip/position", 1.0},
    {"hip/velocity", 2.0},
    {"knee/position", 3.0},
    {"knee/velocity", 4.0},
    {"biceps/current", 0.01}};
  const auto now = CommandOutput::values(
    output.stay(before), {{"hip", "position", 1.1}, {"hip", "velocity", 0.5}});
  EXPECT_EQ(output.missing(now), "");
  EXPECT_DOUBLE_EQ(now.at("hip/position"), 1.1);
  EXPECT_DOUBLE_EQ(now.at("hip/velocity"), 0.5);
  EXPECT_DOUBLE_EQ(now.at("knee/position"), 3.0);
  EXPECT_DOUBLE_EQ(now.at("knee/velocity"), 0.0);
  EXPECT_EQ(now.count("biceps/current"), 0U); /* the stimulation ends */
}

TEST(CommandOutput, RefusesAControllerThatDoesNotFit)
{
  EXPECT_THROW(CommandOutput("pid", {}), std::runtime_error);
  EXPECT_THROW(
    CommandOutput("pid", {"knee/position", "knee/velocity", "knee/effort"}), std::runtime_error);
}
