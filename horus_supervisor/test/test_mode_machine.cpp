/**
 * @file test_mode_machine.cpp
 * @brief Every mode with every event: where it leads, or that it is refused.
 */

#include <gtest/gtest.h>

#include <map>
#include <optional>
#include <vector>

#include "horus_msgs/msg/supervisor_state.hpp"
#include "horus_supervisor/mode_machine.hpp"

using horus_supervisor::Event;
using horus_supervisor::Mode;
using horus_supervisor::ModeMachine;

/** How to get to a mode from the beginning. */
const std::map<Mode, std::vector<Event>> kWay{
  {Mode::INIT, {}},
  {Mode::STANDBY, {Event::READY}},
  {Mode::RUN, {Event::READY, Event::START}},
  {Mode::RECOVERY, {Event::READY, Event::START, Event::TREE_FAILED}}, /* of a protocol with one */
  {Mode::EMERGENCY_STOP, {Event::EMERGENCY_STOP}}};

/** Every event. */
const std::vector<Event> kEvents{Event::EMERGENCY_STOP, Event::FAULT,          Event::OPERATOR_LOST,
                                 Event::TREE_FAILED,    Event::TREE_SUCCEEDED, Event::READY,
                                 Event::START,          Event::STOP,           Event::RESET};

/** The whole table, for a protocol with a recovery. What is not here is refused. */
const std::map<Mode, std::map<Event, Mode>> kTable{
  {Mode::INIT, {{Event::READY, Mode::STANDBY}}},
  {Mode::STANDBY, {{Event::START, Mode::RUN}}},
  {Mode::RUN,
   {{Event::STOP, Mode::STANDBY},
    {Event::TREE_SUCCEEDED, Mode::STANDBY},
    {Event::TREE_FAILED, Mode::RECOVERY},
    {Event::OPERATOR_LOST, Mode::EMERGENCY_STOP}}},
  {Mode::RECOVERY,
   {{Event::STOP, Mode::STANDBY},
    {Event::TREE_SUCCEEDED, Mode::STANDBY},
    {Event::TREE_FAILED, Mode::EMERGENCY_STOP},
    {Event::OPERATOR_LOST, Mode::EMERGENCY_STOP}}},
  {Mode::EMERGENCY_STOP, {{Event::RESET, Mode::INIT}}}};

TEST(ModeMachineTest, EveryModeWithEveryEvent)
{
  for (const auto & [from, way] : kWay) {
    for (const auto event : kEvents) {
      ModeMachine machine;
      for (const auto step : way) {
        ASSERT_TRUE(machine.handle(step, true));
      }
      ASSERT_EQ(machine.mode(), from);

      std::optional<Mode> expected;
      if (event == Event::EMERGENCY_STOP || event == Event::FAULT) {
        expected = Mode::EMERGENCY_STOP; /* from everywhere */
      } else if (kTable.at(from).count(event) > 0) {
        expected = kTable.at(from).at(event);
      }
      const auto text = ModeMachine::name(from) + " with event " + std::to_string(int(event));
      EXPECT_EQ(machine.handle(event, true), expected.has_value()) << text;
      EXPECT_EQ(machine.mode(), expected.value_or(from)) << text;
    }
  }
}

TEST(ModeMachineTest, AProtocolWithoutARecoveryEndsInStandby)
{
  ModeMachine machine;
  for (const auto step : kWay.at(Mode::RUN)) {
    ASSERT_TRUE(machine.handle(step));
  }
  EXPECT_TRUE(machine.handle(Event::TREE_FAILED));
  EXPECT_EQ(machine.mode(), Mode::STANDBY);
}

TEST(ModeMachineTest, OnlyRunAndRecoveryAllowMotion)
{
  for (const auto & [mode, way] : kWay) {
    ModeMachine machine;
    for (const auto step : way) {
      machine.handle(step, true);
    }
    const bool expected = mode == Mode::RUN || mode == Mode::RECOVERY;
    EXPECT_EQ(machine.motion(), expected) << ModeMachine::name(mode);
  }
}

TEST(ModeMachineTest, ModesAndEventsHaveTheNumbersOfTheMessage)
{
  /* the supervisor publishes them as numbers: a mode as MODE_*, the event that led to it as CAUSE_* */
  using State = horus_msgs::msg::SupervisorState;
  EXPECT_EQ(static_cast<int>(Mode::INIT), State::MODE_INIT);
  EXPECT_EQ(static_cast<int>(Mode::STANDBY), State::MODE_STANDBY);
  EXPECT_EQ(static_cast<int>(Mode::RUN), State::MODE_RUN);
  EXPECT_EQ(static_cast<int>(Mode::RECOVERY), State::MODE_RECOVERY);
  EXPECT_EQ(static_cast<int>(Mode::EMERGENCY_STOP), State::MODE_EMERGENCY_STOP);
  EXPECT_EQ(static_cast<int>(Event::EMERGENCY_STOP), State::CAUSE_EMERGENCY_STOP);
  EXPECT_EQ(static_cast<int>(Event::FAULT), State::CAUSE_FAULT);
  EXPECT_EQ(static_cast<int>(Event::OPERATOR_LOST), State::CAUSE_OPERATOR_LOST);
  EXPECT_EQ(static_cast<int>(Event::TREE_FAILED), State::CAUSE_TREE_FAILED);
  EXPECT_EQ(static_cast<int>(Event::TREE_SUCCEEDED), State::CAUSE_TREE_DONE);
  EXPECT_EQ(static_cast<int>(Event::READY), State::CAUSE_READY);
  EXPECT_EQ(static_cast<int>(Event::START), State::CAUSE_START);
  EXPECT_EQ(static_cast<int>(Event::STOP), State::CAUSE_STOP);
  EXPECT_EQ(static_cast<int>(Event::RESET), State::CAUSE_RESET);
}
