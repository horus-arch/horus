/**
 * @file test_generators.cpp
 * @brief The generators, with the same settings as in a file.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "horus_generators/plugins/guide.hpp"
#include "horus_generators/plugins/manual.hpp"
#include "horus_generators/plugins/pattern.hpp"
#include "horus_generators/plugins/waypoints.hpp"

using horus_generator_core::JointStates;
using horus_generator_core::Measurements;
using horus_generators::Guide;
using horus_generators::Manual;
using horus_generators::Pattern;
using horus_generators::Waypoints;
using Parameters = std::vector<rclcpp::Parameter>;
using Names = std::vector<std::string>;
using Values = std::vector<double>;

/** A node with parameters. @param parameters They. @return The node. */
rclcpp_lifecycle::LifecycleNode::SharedPtr node(const Parameters & parameters)
{
  return std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "test", rclcpp::NodeOptions().parameter_overrides(parameters));
}

/** Two joints that are not at zero. */
const JointStates kNow{{"right_knee", {0.5, 0.0}}, {"left_knee", {0.1, 0.0}}};

/** Settings of a walk. @param curve Curve of the left knee. @return The parameters. */
Parameters walk(const std::string & curve = "knee")
{
  return {
    {"walk.commands", Names{"right_knee/position", "left_knee/position"}},
    {"walk.period", 2.0},
    {"walk.start_duration", 1.0},
    {"walk.curves", Names{"knee"}},
    {"walk.knee.values", Values{0.0, 0.4, 0.8, 0.4}},
    {"walk.right_knee/position.curve", "knee"},
    {"walk.left_knee/position.curve", curve},
    {"walk.left_knee/position.phase", 0.5}};
}

/** Parameters and more. @param parameters The first. @param more The others. @return All. */
Parameters with(Parameters parameters, const Parameters & more)
{
  parameters.insert(parameters.end(), more.begin(), more.end());
  return parameters;
}

/** Settings of a way home. @param more Next to the usual ones. @return The parameters. */
Parameters homeward(const Parameters & more = {})
{
  return with(
    {{"home.commands", Names{"right_knee/position", "left_knee/position"}},
     {"home.times", Values{2.0}},
     {"home.right_knee/position.points", Values{0.0}},
     {"home.left_knee/position.value", 0.0}},
    more);
}

TEST(WaypointsTest, GoesHomeAndEnds)
{
  Waypoints home;
  home.configure(node(homeward()), "home");
  home.start(kNow);
  auto command = home.update({}, 0.0);
  EXPECT_DOUBLE_EQ(command[0].value, 0.5);
  EXPECT_DOUBLE_EQ(command[1].value, 0.1);
  EXPECT_NEAR(home.update({}, 1.0)[0].value, 0.25, 1e-9);
  EXPECT_FALSE(home.finished());
  EXPECT_FALSE(home.finish()); /* the server may end it */
  command = home.update({}, 1.0);
  EXPECT_NEAR(command[0].value, 0.0, 1e-9);
  EXPECT_NEAR(command[1].value, 0.0, 1e-9);
  EXPECT_TRUE(home.finished());
  EXPECT_DOUBLE_EQ(home.progress(), 1.0);
}

TEST(WaypointsTest, AnyCommandGoesThroughPointsOrKeepsAValue)
{
  Waypoints lift;
  lift.configure(
    node(
      {{"lift.commands", Names{"knee/stiffness", "channel/current", "right_knee/position"}},
       {"lift.times", Values{1.0, 3.0}},
       {"lift.right_knee/position.points", Values{0.7, 0.9}},
       {"lift.knee/stiffness.value", 60.0},
       {"lift.channel/current.points", Values{10.0, 20.0}}}),
    "lift");
  lift.start(kNow);
  auto command = lift.update({}, 0.0);
  ASSERT_EQ(command.size(), 3U);
  EXPECT_EQ(command[0].quantity, "position");
  EXPECT_DOUBLE_EQ(command[0].value, 0.5); /* only this one begins where the joint is */
  EXPECT_EQ(command[1].joint, "knee");
  EXPECT_EQ(command[1].quantity, "stiffness");
  EXPECT_DOUBLE_EQ(command[1].value, 60.0);
  EXPECT_EQ(command[2].quantity, "current");
  EXPECT_DOUBLE_EQ(command[2].value, 10.0);
  EXPECT_DOUBLE_EQ(lift.update({}, 1.0)[2].value, 10.0);
  EXPECT_NEAR(lift.update({}, 1.0)[2].value, 15.0, 1e-9);
  command = lift.update({}, 1.0);
  EXPECT_DOUBLE_EQ(command[1].value, 60.0);
  EXPECT_DOUBLE_EQ(command[2].value, 20.0);
  EXPECT_TRUE(lift.finished());
}

TEST(WaypointsTest, NeedsNoPosition)
{
  Waypoints pulse;
  pulse.configure(
    node(
      {{"pulse.commands", Names{"channel/current"}},
       {"pulse.times", Values{1.0}},
       {"pulse.channel/current.value", 10.0}}),
    "pulse");
  pulse.start({});
  EXPECT_DOUBLE_EQ(pulse.update({}, 0.5)[0].value, 10.0);
  EXPECT_DOUBLE_EQ(pulse.progress(), 0.5);
  EXPECT_FALSE(pulse.finished());
  pulse.update({}, 0.5);
  EXPECT_TRUE(pulse.finished());
}

TEST(WaypointsTest, WaitsUntilTheJointsArrived)
{
  Waypoints home;
  home.configure(node(homeward({{"home.arrive_tolerance", 0.05}})), "home");
  home.start(kNow);
  Measurements now{{{"right_knee", {0.2, 0.0, 0.0}}, {"left_knee", {0.0, 0.0, 0.0}}}, {}};
  home.update(now, 2.0);
  EXPECT_FALSE(home.finished()); /* the time is over, and the knee is still on its way */
  home.update(now, 0.9);
  EXPECT_FALSE(home.finished());
  now.joints["right_knee"].position = 0.04;
  home.update(now, 0.05);
  EXPECT_TRUE(home.finished());
  now.joints["right_knee"].position = 0.2;
  EXPECT_NO_THROW(home.update(now, 5.0)); /* it has ended */
}

TEST(WaypointsTest, FailsWhenAJointDoesNotArrive)
{
  Waypoints home;
  home.configure(
    node(homeward({{"home.arrive_tolerance", 0.05}, {"home.arrive_timeout", 0.5}})), "home");
  home.start(kNow);
  const Measurements now{{{"right_knee", {0.0, 0.0, 0.0}}, {"left_knee", {0.1, 0.0, 0.0}}}, {}};
  home.update(now, 2.0);
  EXPECT_NO_THROW(home.update(now, 0.4));
  try {
    home.update(now, 0.2);
    ADD_FAILURE() << "it did not fail";
  } catch (const std::runtime_error & error) {
    EXPECT_STREQ(
      error.what(), "left_knee did not arrive: it is at 0.100 rad and should be at 0.000 rad");
  }
  EXPECT_FALSE(home.finished());
}

/**
 * The reason why settings are refused.
 * @tparam Kind Generator to configure.
 * @param name Of the behavior.
 * @param parameters Its settings.
 * @return The reason; empty when they are not.
 */
template <typename Kind>
std::string refused(const std::string & name, const Parameters & parameters)
{
  try {
    Kind().configure(node(parameters), name);
  } catch (const std::exception & error) {
    return error.what();
  }
  return "";
}

TEST(WaypointsTest, SaysWhichCommandIsWrong)
{
  const Parameters times{{"home.times", Values{2.0}}};
  const Parameters knee{{"home.commands", Names{"knee/position"}}};
  EXPECT_EQ(
    refused<Waypoints>("home", with(times, knee)),
    "knee/position needs points or a value, and not both");
  EXPECT_EQ(
    refused<Waypoints>("home", homeward({{"home.right_knee/position.value", 1.0}})),
    "right_knee/position needs points or a value, and not both");
  EXPECT_EQ(
    refused<Waypoints>(
      "home", with(with(times, knee), {{"home.knee/position.points", Values{1.0, 2.0}}})),
    "knee/position needs one point per time");
  EXPECT_EQ(
    refused<Waypoints>(
      "home", with(times, {{"home.commands", Names{"knee"}}, {"home.knee.value", 1.0}})),
    "knee: a command is <name>/<interface>");
  for (const auto & wrong : {Values{0.0}, Values{2.0, 1.0}}) { /* also without a position */
    EXPECT_NE(
      refused<Waypoints>(
        "home", {{"home.commands", Names{"channel/current"}},
                 {"home.times", wrong},
                 {"home.channel/current.value", 1.0}}),
      "");
  }
}

TEST(SettingsTest, JointsAreNoSettingOfWaypointsAndPattern)
{
  const std::string text = "is no setting of this generator: it needs `commands`";
  EXPECT_NE(
    refused<Waypoints>(
      "home", {{"home.joints", Names{"knee"}},
               {"home.times", Values{2.0}},
               {"home.knee.positions", Values{0.0}}})
      .find("home.joints " + text),
    std::string::npos);
  EXPECT_NE(
    refused<Pattern>("walk", with(walk(), {{"walk.joints", Names{"right_knee"}}}))
      .find("walk.joints " + text),
    std::string::npos);
}

TEST(PatternTest, StartsWhereTheJointsAreWithoutAJump)
{
  Pattern pattern;
  pattern.configure(node(walk()), "walk");
  pattern.start(kNow);
  auto last = pattern.update({}, 0.0);
  EXPECT_DOUBLE_EQ(last[0].value, 0.5);
  EXPECT_DOUBLE_EQ(last[1].value, 0.1);
  for (int i = 0; i < 1000; ++i) {
    const auto next = pattern.update({}, 0.01);
    for (std::size_t j = 0; j < next.size(); ++j) {
      EXPECT_LT(std::abs(next[j].value - last[j].value), 0.02);
    }
    last = next;
  }
}

TEST(PatternTest, RepeatsTheCurveWithThePhaseOfEachLeg)
{
  Pattern pattern;
  pattern.configure(node(walk()), "walk");
  pattern.start(kNow);
  pattern.update({}, 2.0); /* one cycle */
  auto command = pattern.update({}, 1.0);
  EXPECT_EQ(command[0].joint, "right_knee");
  EXPECT_EQ(command[0].quantity, "position");
  EXPECT_NEAR(command[0].value, 0.8, 1e-9); /* half a cycle */
  EXPECT_NEAR(command[1].value, 0.0, 1e-9); /* the other half */
  command = pattern.update({}, 2.0);
  EXPECT_NEAR(command[0].value, 0.8, 1e-9);
  EXPECT_FALSE(pattern.finished());
}

TEST(PatternTest, AnyOtherCommandFollowsItsCurveOrValueFromTheFirstMoment)
{
  Pattern pattern;
  pattern.configure(
    node(
      {{"walk.commands", Names{"right_knee/position", "right_knee/stiffness", "channel/current"}},
       {"walk.period", 2.0},
       {"walk.start_duration", 1.0},
       {"walk.curves", Names{"pull"}},
       {"walk.pull.values", Values{1.0, 2.0, 3.0, 2.0}},
       {"walk.right_knee/position.value", 0.2},
       {"walk.right_knee/stiffness.value", 60.0},
       {"walk.channel/current.curve", "pull"},
       {"walk.channel/current.phase", 0.5},
       {"walk.channel/current.scale", 10.0}}),
    "walk");
  pattern.start(kNow);
  auto command = pattern.update({}, 0.0);
  ASSERT_EQ(command.size(), 3U);
  EXPECT_DOUBLE_EQ(command[0].value, 0.5); /* a position that is one value joins it too */
  EXPECT_EQ(command[1].quantity, "stiffness");
  EXPECT_DOUBLE_EQ(command[1].value, 60.0);
  EXPECT_DOUBLE_EQ(command[2].value, 30.0);
  command = pattern.update({}, 1.0);
  EXPECT_DOUBLE_EQ(command[0].value, 0.2);
  EXPECT_DOUBLE_EQ(command[1].value, 60.0);
  EXPECT_NEAR(command[2].value, 10.0, 1e-9);
}

TEST(PatternTest, EndsAfterItsCyclesOrWithTheOneThatRuns)
{
  Pattern pattern;
  pattern.configure(node(walk()), "walk");
  EXPECT_EQ(pattern.inputs(), (Names{"cycles"}));
  pattern.start(kNow);
  pattern.set("cycles", 2.0, 0.0);
  pattern.update({}, 3.9);
  EXPECT_FALSE(pattern.finished());
  EXPECT_NEAR(pattern.update({}, 0.2)[0].value, 0.0, 1e-9); /* the end of the curve, not more */
  EXPECT_TRUE(pattern.finished());
  pattern.start(kNow); /* the next run has no end */
  pattern.update({}, 6.5);
  EXPECT_FALSE(pattern.finished());
  EXPECT_TRUE(pattern.finish());
  EXPECT_FALSE(pattern.finished());
  pattern.update({}, 1.5);
  EXPECT_TRUE(pattern.finished());
  EXPECT_THROW(pattern.set("cycles", 1.5, 0.0), std::invalid_argument);
  EXPECT_THROW(pattern.check("cycles", -1.0), std::invalid_argument);
  EXPECT_THROW(pattern.check("level", 1.0), std::invalid_argument);
}

TEST(PatternTest, SaysWhichCommandIsWrong)
{
  EXPECT_EQ(
    refused<Pattern>("walk", walk("hip")), "left_knee/position follows an unknown curve: 'hip'");
  EXPECT_EQ(
    refused<Pattern>("walk", walk("")),
    "left_knee/position needs a curve or a value, and not both");
  EXPECT_EQ(
    refused<Pattern>("walk", with(walk(), {{"walk.left_knee/position.value", 1.0}})),
    "left_knee/position needs a curve or a value, and not both");
}

TEST(PatternTest, RefusesAJointThatIsNotThere)
{
  Pattern pattern;
  pattern.configure(node(walk()), "walk");
  EXPECT_THROW(pattern.start({{"right_knee", {0.0, 0.0}}}), std::invalid_argument);
}

/** A movement by hand of a knee and of a channel. @return The generator, started at kNow. */
Manual manual()
{
  Manual hand;
  hand.configure(
    node(
      {{"hand.commands", Names{"right_knee/position", "channel/current"}},
       {"hand.speed", 0.5},
       {"hand.channel/current.rate", 100.0}}),
    "hand");
  hand.start(kNow);
  return hand;
}

TEST(ManualTest, HoldsThePositionsAndSendsNothingElseUntilItIsSet)
{
  auto hand = manual();
  EXPECT_EQ(hand.inputs(), (Names{"right_knee/position", "channel/current"}));
  const auto command = hand.update({}, 0.01);
  ASSERT_EQ(command.size(), 1U);
  EXPECT_EQ(command[0].joint, "right_knee");
  EXPECT_DOUBLE_EQ(command[0].value, 0.5);
  EXPECT_FALSE(hand.finished());
}

TEST(ManualTest, GoesToAValueInTheDurationAndHoldsIt)
{
  auto hand = manual();
  hand.set("channel/current", 20.0, 2.0); /* from zero, slower than its rate */
  auto command = hand.update({}, 1.0);
  ASSERT_EQ(command.size(), 2U);
  EXPECT_EQ(command[1].quantity, "current");
  EXPECT_NEAR(command[1].value, 10.0, 1e-9);
  command = hand.update({}, 5.0);
  EXPECT_NEAR(command[1].value, 20.0, 1e-9);
}

TEST(ManualTest, ACommandThatIsNoPositionGoesNoFasterThanItsRate)
{
  auto hand = manual();
  hand.set("channel/current", 30.0, 0.0); /* as fast as allowed: 0.45 s at 100 per second, eased */
  double last = 0.0;
  double fastest = 0.0;
  for (int step = 0; step < 50; ++step) {
    const double value = hand.update({}, 0.01)[1].value;
    fastest = std::max(fastest, std::abs(value - last) / 0.01);
    last = value;
  }
  EXPECT_LE(fastest, 100.0 + 1e-6);
  EXPECT_NEAR(last, 30.0, 1e-9);
}

TEST(ManualTest, APositionGoesNoFasterThanTheSpeed)
{
  auto hand = manual();
  hand.set("right_knee/position", 1.5, 0.0); /* 1 rad at once: 3 s at 0.5 rad/s, eased */
  double last = 0.5;
  double fastest = 0.0;
  for (int step = 0; step < 300; ++step) {
    const double value = hand.update({}, 0.01)[0].value;
    fastest = std::max(fastest, std::abs(value - last) / 0.01);
    last = value;
  }
  EXPECT_LE(fastest, 0.5 + 1e-6);
  EXPECT_NEAR(last, 1.5, 1e-9);
}

TEST(ManualTest, ANewValueGoesOnFromWhereItIs)
{
  auto hand = manual();
  hand.set("right_knee/position", 1.5, 0.0);
  const double half = hand.update({}, 1.5)[0].value;
  hand.set("right_knee/position", 0.0, 0.0);
  EXPECT_NEAR(hand.update({}, 0.0)[0].value, half, 1e-9); /* no jump */
}

TEST(ManualTest, RefusesWhatItCannotDo)
{
  auto hand = manual();
  EXPECT_THROW(hand.set("left_knee/position", 0.1, 0.0), std::invalid_argument);
  EXPECT_THROW(hand.set("channel/current", std::nan(""), 0.0), std::invalid_argument);
  EXPECT_THROW(hand.set("channel/current", 1.0, -1.0), std::invalid_argument);
  Manual wrong;
  EXPECT_THROW(
    wrong.configure(node({{"hand.commands", Names{"channel"}}}), "hand"), std::invalid_argument);
  Manual missing;
  missing.configure(node({{"hand.commands", Names{"hip/position"}}}), "hand");
  EXPECT_THROW(missing.start(kNow), std::invalid_argument);
  Manual no_rate;
  EXPECT_THROW(
    no_rate.configure(node({{"hand.commands", Names{"channel/current"}}}), "hand"),
    std::invalid_argument);
  Manual stuck;
  EXPECT_THROW(
    stuck.configure(
      node({{"hand.commands", Names{"channel/current"}}, {"hand.channel/current.rate", 0.0}}),
      "hand"),
    std::invalid_argument);
}

/** Settings of a guided walk. @param more Next to the usual ones. @return The parameters. */
Parameters guided(const Parameters & more = {})
{
  return with(
    {{"walk.joints", Names{"right_knee", "left_knee"}},
     {"walk.period", 2.0},
     {"walk.start_duration", 1.0},
     {"walk.curves", Names{"knee"}},
     {"walk.knee.values", Values{0.0, 0.4, 0.8, 0.4}},
     {"walk.right_knee.curve", "knee"},
     {"walk.right_knee.stiffness", 20.0},
     {"walk.right_knee.damping", 2.0},
     {"walk.left_knee.curve", "knee"},
     {"walk.left_knee.phase", 0.5},
     {"walk.left_knee.stiffness", 20.0}},
    more);
}

TEST(GuideTest, PullsTowardsTheCycle)
{
  Guide guide;
  guide.configure(node(guided()), "walk");
  guide.start(kNow);
  Measurements now{kNow, {}};
  auto torque = guide.update(now, 0.0);
  ASSERT_EQ(torque.size(), 2U);
  EXPECT_EQ(torque[0].quantity, "effort");
  EXPECT_DOUBLE_EQ(torque[0].value, 0.0); /* it begins where the joints are, without a torque */
  /* half a cycle later the right knee should be at 0.8, and the person holds it at 0.5 */
  torque = guide.update(now, 1.0);
  EXPECT_NEAR(torque[0].value, 20.0 * (0.8 - 0.5), 1e-9);
  now.joints["right_knee"] = {0.8, 1.0, 0.0};
  EXPECT_NEAR(guide.update(now, 0.0)[0].value, -2.0, 1e-9); /* only the damping is left */
}

TEST(GuideTest, TheLevelSaysHowMuch)
{
  Guide guide;
  guide.configure(node(guided({{"walk.level", 0.5}})), "walk");
  guide.start(kNow);
  const Measurements now{kNow, {}};
  EXPECT_NEAR(guide.update(now, 1.0)[0].value, 0.5 * 6.0, 1e-9);
  guide.set("level", 1.0, 2.0);
  EXPECT_NEAR(guide.update(now, 0.0)[0].value, 0.5 * 6.0, 1e-9);
  EXPECT_NEAR(guide.update(now, 2.0)[0].value, 6.0, 1e-9); /* one cycle later, at the same place */
  guide.set("level", 0.0, 0.0);
  EXPECT_DOUBLE_EQ(guide.update(now, 0.0)[0].value, 0.0);
  EXPECT_THROW(guide.set("level", 1.1, 0.0), std::invalid_argument);
  EXPECT_THROW(
    guide.check("level", 1.1), std::invalid_argument); /* the same, before anything is set */
  EXPECT_NO_THROW(guide.check("level", 1.0));
  EXPECT_DOUBLE_EQ(guide.update(now, 0.0)[0].value, 0.0);
  EXPECT_THROW(guide.set("level", 0.5, -1.0), std::invalid_argument);
  EXPECT_THROW(guide.set("speed", 0.5, 0.0), std::invalid_argument);
  guide.start(kNow); /* the next time it starts with its setting again */
  EXPECT_NEAR(guide.update(now, 1.0)[0].value, 0.5 * 6.0, 1e-9);
}

TEST(GuideTest, NobodyPullsAJointThatHeDoesNotSee)
{
  Guide guide;
  guide.configure(node(guided()), "walk");
  guide.start(kNow);
  EXPECT_THROW(guide.update({{{"right_knee", {0.5, 0.0, 0.0}}}, {}}, 0.01), std::runtime_error);
}

TEST(GuideTest, EndsAfterItsCyclesOrWithTheOneThatRuns)
{
  Guide guide;
  guide.configure(node(guided()), "walk");
  EXPECT_EQ(guide.inputs(), (Names{"level", "cycles"}));
  guide.start(kNow);
  const Measurements now{kNow, {}};
  guide.set("cycles", 1.0, 0.0);
  EXPECT_NO_THROW(guide.check("cycles", 3.0)); /* the level alone is a share */
  EXPECT_THROW(guide.check("cycles", 0.5), std::invalid_argument);
  guide.update(now, 1.9);
  EXPECT_FALSE(guide.finished());
  guide.update(now, 0.1);
  EXPECT_TRUE(guide.finished());
  guide.start(kNow);
  guide.update(now, 2.5);
  EXPECT_FALSE(guide.finished());
  EXPECT_TRUE(guide.finish());
  guide.update(now, 1.5);
  EXPECT_TRUE(guide.finished());
}

TEST(GuideTest, SaysWhichJointIsWrong)
{
  auto settings = guided({{"walk.hip.stiffness", 20.0}, {"walk.hip.curve", "hips"}});
  settings.front() = {"walk.joints", Names{"hip"}};
  EXPECT_EQ(refused<Guide>("walk", settings), "hip follows an unknown curve: 'hips'");
}

/** Start ROS for the nodes of the tests. @param argc Of main. @param argv Of main. @return 0 when all pass. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
