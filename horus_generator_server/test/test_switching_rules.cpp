/**
 * @file test_switching_rules.cpp
 * @brief How a device counts as switched on, what each order does to it, and when a stop switches its actuators off.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <utility>
#include <vector>

#include "horus_generator_server/switching_rules.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using horus_generator_server::Components;
using horus_generator_server::Controllers;
using horus_generator_server::judge;
using horus_generator_server::openLinks;
using horus_generator_server::StopTimer;
using horus_generator_server::SwitchOrder;
using horus_generator_server::SwitchState;
using horus_generator_server::SwitchStatus;
using horus_generator_server::targetOf;
using horus_generator_server::toActivate;
using horus_generator_server::toDeactivate;
using lifecycle_msgs::msg::State;
using Names = std::vector<std::string>;

constexpr std::uint8_t kClosed = State::PRIMARY_STATE_UNCONFIGURED; /**< without a link */
constexpr std::uint8_t kInactive = State::PRIMARY_STATE_INACTIVE;   /**< without power */
constexpr std::uint8_t kActive = State::PRIMARY_STATE_ACTIVE;       /**< with power */

/** Hardware. @param states Of the knee, the hip and the pelvis, which is a sensor. @return The list. */
Components device(const std::vector<std::uint8_t> & states)
{
  const std::vector<std::pair<std::string, std::string>> kinds{
    {"knee", "system"}, {"hip", "actuator"}, {"pelvis", "sensor"}};
  Components components;
  for (std::size_t i = 0; i < states.size(); ++i) {
    controller_manager_msgs::msg::HardwareComponentState component;
    component.name = kinds.at(i).first;
    component.type = kinds.at(i).second;
    component.state.id = states[i];
    component.state.label = states[i] == kActive     ? "active"
                            : states[i] == kInactive ? "inactive"
                            : states[i] == kClosed   ? "unconfigured"
                                                     : "finalized";
    components.push_back(component);
  }
  return components;
}

/** A judgement to compare. @param seen It. @return `power: problem`. */
std::string text(const SwitchStatus & seen)
{
  const Names names{"unknown", "off", "actuators off", "on"};
  return names.at(static_cast<std::size_t>(seen.state)) + ": " + seen.problem;
}

TEST(SwitchStateTest, WhatNobodySawIsAsItWasLeft)
{
  const auto left = [](const Components & components) {
    return text(judge(SwitchState::UNKNOWN, components));
  };
  EXPECT_EQ(left(device({kActive, kActive, kActive})), "on: ");
  EXPECT_EQ(left(device({kInactive, kInactive, kActive})), "actuators off: ");
  EXPECT_EQ(left(device({kClosed, kClosed, kActive})), "off: ");
  EXPECT_EQ(left(device({kClosed, kClosed, kClosed})), "off: ");
  /* a part has power: the other part did not lose its own by a request */
  EXPECT_EQ(left(device({kActive, kInactive, kActive})), "on: the hardware 'hip' is inactive");
  EXPECT_EQ(
    left(device({State::PRIMARY_STATE_FINALIZED, kInactive, kActive})),
    "on: the hardware 'knee' is finalized, 'hip' is inactive");
  /* connected in part: that is not off, and not as it should be */
  EXPECT_EQ(
    left(device({kInactive, kClosed, kActive})),
    "actuators off: the hardware 'hip' is unconfigured");
}

TEST(SwitchStateTest, WhatWasActiveAndIsNotHasFailed)
{
  EXPECT_EQ(
    text(judge(SwitchState::ON, device({kInactive, kActive, kActive}))),
    "on: the hardware 'knee' is inactive");
  EXPECT_EQ(
    text(judge(SwitchState::ON, device({kClosed, kClosed, kClosed}))),
    "on: the hardware 'knee' is unconfigured, 'hip' is unconfigured, 'pelvis' is unconfigured");
}

TEST(SwitchStateTest, ALinkThatIsLostWithTheActuatorsOffHasFailedToo)
{
  EXPECT_EQ(
    text(judge(SwitchState::ACTUATORS_OFF, device({kClosed, kInactive, kActive}))),
    "actuators off: the hardware 'knee' is unconfigured");
  EXPECT_EQ(
    text(judge(SwitchState::ACTUATORS_OFF, device({kActive, kInactive, kActive}))),
    "actuators off: the hardware 'knee' is active");
  EXPECT_EQ(
    text(judge(SwitchState::ACTUATORS_OFF, device({kInactive, kInactive, kActive}))),
    "actuators off: ");
}

TEST(SwitchStateTest, WhatSomebodyElseSwitchedCounts)
{
  EXPECT_EQ(text(judge(SwitchState::ACTUATORS_OFF, device({kActive, kActive, kActive}))), "on: ");
  EXPECT_EQ(
    text(judge(SwitchState::OFF, device({kInactive, kInactive, kActive}))), "actuators off: ");
}

TEST(SwitchStateTest, OnlyTwoOrdersGivePower)
{
  const SwitchStatus on{SwitchState::ON, ""};
  const SwitchStatus failed{SwitchState::ON, "the hardware 'knee' is inactive"};
  const SwitchStatus without{SwitchState::ACTUATORS_OFF, ""};
  const SwitchStatus off{SwitchState::OFF, ""};
  for (const bool power_at_start : {false, true}) {
    EXPECT_EQ(targetOf(SwitchOrder::RECOVER, failed, power_at_start), SwitchState::ON);
    EXPECT_EQ(targetOf(SwitchOrder::RECOVER, without, power_at_start), SwitchState::ACTUATORS_OFF);
    EXPECT_EQ(targetOf(SwitchOrder::RECOVER, off, power_at_start), SwitchState::OFF);
    const auto start = power_at_start ? SwitchState::ON : SwitchState::ACTUATORS_OFF;
    EXPECT_EQ(targetOf(SwitchOrder::ON, off, power_at_start), start);
    EXPECT_EQ(targetOf(SwitchOrder::ON, failed, power_at_start), start);
    EXPECT_EQ(targetOf(SwitchOrder::ON, without, power_at_start), SwitchState::ACTUATORS_OFF);
    EXPECT_EQ(
      targetOf(SwitchOrder::ON, on, power_at_start), SwitchState::ON); /* there is nothing to do */
    EXPECT_EQ(targetOf(SwitchOrder::ACTUATORS_ON, without, power_at_start), SwitchState::ON);
    EXPECT_EQ(
      targetOf(SwitchOrder::ACTUATORS_ON, off, power_at_start),
      SwitchState::OFF); /* its link first */
    EXPECT_EQ(targetOf(SwitchOrder::ACTUATORS_OFF, on, power_at_start), SwitchState::ACTUATORS_OFF);
    EXPECT_EQ(targetOf(SwitchOrder::ACTUATORS_OFF, off, power_at_start), SwitchState::OFF);
    EXPECT_EQ(targetOf(SwitchOrder::OFF, on, power_at_start), SwitchState::OFF);
  }
}

/** Steps to compare. @param steps They. @return `name state` of each. */
Names text(const std::vector<horus_generator_server::SwitchStep> & steps)
{
  Names names;
  for (const auto & step : steps) {
    names.push_back(
      step.name + (step.state == kActive     ? " active"
                   : step.state == kInactive ? " inactive"
                                             : " unconfigured"));
  }
  return names;
}

TEST(SwitchStateTest, TheHardwareGoesStepByStep)
{
  auto components = device({kActive, kInactive, kActive});
  EXPECT_EQ(text(stepsTo(SwitchState::ACTUATORS_OFF, components)), Names{"knee inactive"});
  EXPECT_EQ(text(stepsTo(SwitchState::ON, components)), Names{"hip active"});
  EXPECT_EQ(
    text(stepsTo(SwitchState::OFF, components)),
    (Names{
      "knee inactive", "knee unconfigured", "hip unconfigured", "pelvis inactive",
      "pelvis unconfigured"}));
  EXPECT_TRUE(openLinks(components).empty());
  components = device({kClosed, kInactive, kClosed});
  EXPECT_TRUE(
    stepsTo(SwitchState::ACTUATORS_OFF, components).empty()); /* no link is opened for that */
  EXPECT_EQ(text(openLinks(components)), (Names{"knee inactive", "pelvis inactive"}));
  EXPECT_EQ(text(stepsTo(SwitchState::ACTUATORS_OFF, components)), Names{"pelvis active"});
}

/** A controller. @param name Its name. @param state Of it. @param writes Commands it needs. @return It. */
controller_manager_msgs::msg::ControllerState controller(
  const std::string & name, const std::string & state, const Names & writes)
{
  controller_manager_msgs::msg::ControllerState entry;
  entry.name = name;
  entry.state = state;
  entry.required_command_interfaces = writes;
  return entry;
}

TEST(SwitchStateTest, WhatCommandsGoesOffAndWhatMeasuresGoesOn)
{
  Controllers controllers{
    controller("imu", "active", {}), controller("safety", "active", {"knee/effort"}),
    controller("pid", "active", {"safety/knee/effort"}), controller("spare", "inactive", {"x/y"})};
  controllers.push_back(controller("odd", "active", {}));
  controllers.back().claimed_interfaces = {"hip/effort"};
  EXPECT_EQ(toDeactivate(SwitchState::ACTUATORS_OFF, controllers), (Names{"safety", "pid", "odd"}));
  EXPECT_EQ(toDeactivate(SwitchState::OFF, controllers), (Names{"imu", "safety", "pid", "odd"}));
}

TEST(SwitchStateTest, TheControllersStartInTheirOrder)
{
  const Controllers controllers{
    controller("joints", "inactive", {}), controller("imu", "active", {}),
    controller("tool", "inactive", {"tool/x"}), controller("safety", "inactive", {"knee/effort"}),
    controller("late", "unconfigured", {})};
  const Names start{"safety", "imu", "joints"};
  EXPECT_EQ(toActivate(SwitchState::ON, controllers, start), (Names{"safety", "joints"}));
  EXPECT_EQ(toActivate(SwitchState::ON, controllers, {"safety"}), (Names{"safety", "joints"}));
  EXPECT_EQ(toActivate(SwitchState::ACTUATORS_OFF, controllers, start), Names{"joints"});
}

TEST(StopTimerTest, SaysWhenAStopLastedLongEnough)
{
  using std::chrono::milliseconds;
  const StopTimer::Time start{};
  const auto at = [&start](int ms) { return start + milliseconds(10000 + ms); };
  StopTimer timer(2.0);
  EXPECT_FALSE(timer.over(true, at(0)));
  EXPECT_FALSE(timer.over(true, at(1900)));
  EXPECT_FALSE(timer.over(false, at(1950))); /* a break: it begins again */
  EXPECT_FALSE(timer.over(true, at(2000)));
  EXPECT_FALSE(timer.over(true, at(3900)));
  EXPECT_TRUE(timer.over(true, at(4000)));
  EXPECT_FALSE(StopTimer().over(true, at(0)));
  EXPECT_FALSE(StopTimer(-1.0).over(true, at(90000)));
}

TEST(StopTimerTest, AStopFromBeforeTheActuatorsWentOnGetsAMoment)
{
  const StopTimer::Time start{};
  StopTimer timer(0.0);
  timer.restart(start);
  EXPECT_FALSE(timer.over(true, start + std::chrono::milliseconds(500)));
  EXPECT_FALSE(timer.over(false, start + std::chrono::milliseconds(600))); /* it was reset */
  EXPECT_TRUE(timer.over(true, start + std::chrono::milliseconds(700)));   /* this is another one */
  timer.restart(start);
  EXPECT_FALSE(timer.over(true, start + std::chrono::milliseconds(900)));
  EXPECT_TRUE(timer.over(true, start + std::chrono::milliseconds(1100))); /* it was not reset */
  timer.restart(start);
  EXPECT_FALSE(
    timer.over(std::nullopt, start + std::chrono::milliseconds(100))); /* silent at first */
  EXPECT_FALSE(timer.over(true, start + std::chrono::milliseconds(200)));
}
