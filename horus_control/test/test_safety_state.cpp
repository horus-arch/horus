/**
 * @file test_safety_state.cpp
 * @brief Every rule of SafetyState, without a robot.
 */

#include <gtest/gtest.h>

#include "horus_control/safety_controller/safety_state.hpp"

using horus_control::Reason;
using horus_control::Reference;
using horus_control::SafetyState;
using horus_control::Supervisor;
using State = SafetyState::State;

/** @brief A safety state that lives at 100 Hz, with a supervisor and a behavior. */
class SafetyStateTest : public ::testing::Test
{
protected:
  void SetUp() override { safety.configure(0.1, 0.5); }

  /** One cycle. @param r Reference. @param s Supervisor. @param e Emergency stop. @return State. */
  State step(Reference r = Reference::NONE, Supervisor s = Supervisor::NONE, bool e = false)
  {
    return safety.update({0.01, r, s, e});
  }

  /** Several equal cycles. @param n How many. @param r Reference. @param s Supervisor. @return State. */
  State steps(int n, Reference r, Supervisor s)
  {
    for (int i = 0; i < n; ++i) {
      step(r, s);
    }
    return safety.state();
  }

  /** Bring it to PASS. */
  void run()
  {
    step(Reference::VALUE, Supervisor::MOTION);
    ASSERT_EQ(safety.state(), State::PASS);
  }

  SafetyState safety;
};

TEST_F(SafetyStateTest, IsIdleWhenNothingArrives)
{
  EXPECT_EQ(steps(1000, Reference::NONE, Supervisor::NONE), State::IDLE);
}

TEST_F(SafetyStateTest, IsIdleWithoutASupervisor)
{
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::NONE), State::IDLE);
}

TEST_F(SafetyStateTest, IsIdleInAModeWithoutMotion)
{
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::NO_MOTION), State::IDLE);
}

TEST_F(SafetyStateTest, PassesInAModeWithMotion)
{
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::MOTION), State::PASS);
}

TEST_F(SafetyStateTest, StartsWhenTheReferenceArrivesBeforeTheMode)
{
  steps(5, Reference::VALUE, Supervisor::NO_MOTION);
  EXPECT_EQ(step(Reference::VALUE, Supervisor::MOTION), State::PASS);
}

TEST_F(SafetyStateTest, ABehaviorLeftBehindDoesNotStartWithTheMode)
{
  steps(20, Reference::VALUE, Supervisor::NO_MOTION);
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::MOTION), State::IDLE);
  step(Reference::END);
  EXPECT_EQ(step(Reference::VALUE), State::PASS);
}

TEST_F(SafetyStateTest, ActivationDoesNotContinueTheOldBehavior)
{
  run();
  safety.activate(false);
  EXPECT_EQ(safety.state(), State::IDLE);
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::MOTION), State::IDLE);
  step(Reference::END);
  EXPECT_EQ(step(Reference::VALUE), State::PASS);
}

TEST_F(SafetyStateTest, ActivationNeedsNewsOfTheSupervisor)
{
  run();
  step(Reference::END);
  safety.activate(false);
  EXPECT_EQ(step(Reference::VALUE), State::IDLE);
  EXPECT_EQ(step(Reference::VALUE, Supervisor::MOTION), State::PASS);
}

TEST_F(SafetyStateTest, ActivationKeepsAStop)
{
  step(Reference::NONE, Supervisor::NONE, true);
  safety.activate(false);
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::MOTION), State::STOP);
}

TEST_F(SafetyStateTest, EndOfABehaviorIsNotAStop)
{
  run();
  EXPECT_EQ(step(Reference::END), State::IDLE);
  EXPECT_EQ(steps(100, Reference::NONE, Supervisor::MOTION), State::IDLE);
  EXPECT_EQ(step(Reference::VALUE), State::PASS);
}

TEST_F(SafetyStateTest, LostReferenceStops)
{
  run();
  EXPECT_EQ(steps(9, Reference::NONE, Supervisor::MOTION), State::PASS);
  EXPECT_EQ(steps(3, Reference::NONE, Supervisor::MOTION), State::STOP);
  EXPECT_EQ(safety.reason(), Reason::REFERENCE_LOST);
}

TEST_F(SafetyStateTest, LostSupervisorStops)
{
  run();
  EXPECT_EQ(steps(48, Reference::VALUE, Supervisor::NONE), State::PASS);
  EXPECT_EQ(steps(4, Reference::VALUE, Supervisor::NONE), State::STOP);
  EXPECT_EQ(safety.reason(), Reason::SUPERVISOR_LOST);
}

TEST_F(SafetyStateTest, LostSupervisorDoesNotStopADeviceThatIsIdle)
{
  steps(10, Reference::NONE, Supervisor::NO_MOTION);
  EXPECT_EQ(steps(1000, Reference::NONE, Supervisor::NONE), State::IDLE);
}

TEST_F(SafetyStateTest, EmergencyStopActsInTheSameCycle)
{
  run();
  EXPECT_EQ(step(Reference::VALUE, Supervisor::MOTION, true), State::STOP);
  EXPECT_EQ(safety.reason(), Reason::EMERGENCY_STOP);
}

TEST_F(SafetyStateTest, EmergencyStopAlsoWorksWhileIdle)
{
  EXPECT_EQ(step(Reference::NONE, Supervisor::NONE, true), State::STOP);
}

TEST_F(SafetyStateTest, EmergencyStopOfTheSupervisorStops)
{
  run();
  EXPECT_EQ(step(Reference::VALUE, Supervisor::EMERGENCY_STOP), State::STOP);
  EXPECT_TRUE(safety.acknowledged());
}

TEST_F(SafetyStateTest, StopStaysUntilTheSupervisorIsReset)
{
  run();
  step(Reference::VALUE, Supervisor::MOTION, true);
  /* the supervisor has not seen the stop yet: its old mode does not release it */
  EXPECT_EQ(steps(100, Reference::VALUE, Supervisor::MOTION), State::STOP);
  EXPECT_FALSE(safety.acknowledged());
  EXPECT_EQ(steps(100, Reference::NONE, Supervisor::EMERGENCY_STOP), State::STOP);
  EXPECT_TRUE(safety.acknowledged());
  EXPECT_EQ(step(Reference::NONE, Supervisor::NO_MOTION), State::IDLE);
  EXPECT_EQ(safety.reason(), Reason::NONE);
}

TEST_F(SafetyStateTest, TheOldBehaviorDoesNotContinueAfterAReset)
{
  run();
  steps(20, Reference::NONE, Supervisor::MOTION); /* lost, then it comes back */
  ASSERT_EQ(safety.state(), State::STOP);
  steps(20, Reference::VALUE, Supervisor::EMERGENCY_STOP);
  steps(20, Reference::VALUE, Supervisor::NO_MOTION);
  EXPECT_EQ(steps(20, Reference::VALUE, Supervisor::MOTION), State::IDLE);
  step(Reference::END);
  EXPECT_EQ(step(Reference::VALUE), State::PASS);
}

TEST_F(SafetyStateTest, TheOldBehaviorDoesNotContinueWhenTheNextModeComesWithTheReset)
{
  run();
  steps(20, Reference::VALUE, Supervisor::EMERGENCY_STOP);
  EXPECT_EQ(steps(20, Reference::VALUE, Supervisor::MOTION), State::IDLE);
}

TEST_F(SafetyStateTest, ABehaviorThatStartsInTheCycleOfTheResetRuns)
{
  run();
  step(Reference::END, Supervisor::EMERGENCY_STOP);
  steps(20, Reference::NONE, Supervisor::EMERGENCY_STOP);
  ASSERT_EQ(safety.state(), State::STOP);
  /* a program resets and starts at once: the mode and the first reference come in one cycle */
  EXPECT_EQ(step(Reference::VALUE, Supervisor::MOTION), State::IDLE);
  EXPECT_EQ(step(Reference::VALUE), State::PASS);
}

TEST_F(SafetyStateTest, TheOldBehaviorDoesNotContinueAfterTheModeChanged)
{
  run();
  EXPECT_EQ(steps(20, Reference::VALUE, Supervisor::NO_MOTION), State::IDLE);
  EXPECT_EQ(steps(20, Reference::VALUE, Supervisor::MOTION), State::IDLE);
  steps(20, Reference::NONE, Supervisor::MOTION); /* it died without an end: silence also ends it */
  EXPECT_EQ(step(Reference::VALUE), State::PASS);
}

TEST_F(SafetyStateTest, AJointThatBreaksARuleStopsAMovingDevice)
{
  run();
  safety.update({0.01, Reference::VALUE, Supervisor::MOTION, false, Reason::OUT_OF_RANGE});
  EXPECT_EQ(safety.state(), State::STOP);
  EXPECT_EQ(safety.reason(), Reason::OUT_OF_RANGE);
  /* it needs the reset of the supervisor, as every stop */
  EXPECT_EQ(steps(10, Reference::VALUE, Supervisor::MOTION), State::STOP);
  steps(10, Reference::NONE, Supervisor::EMERGENCY_STOP);
  EXPECT_EQ(step(Reference::NONE, Supervisor::NO_MOTION), State::IDLE);
}

TEST_F(SafetyStateTest, APersonMayMoveADeviceThatIsIdle)
{
  safety.update({0.01, Reference::NONE, Supervisor::NO_MOTION, false, Reason::TOO_FAST});
  EXPECT_EQ(safety.state(), State::IDLE);
}

TEST_F(SafetyStateTest, ActivationWithoutTheControllerThatMovedItStops)
{
  run();
  safety.activate(true);
  EXPECT_EQ(safety.state(), State::STOP);
  EXPECT_EQ(safety.reason(), Reason::COMMAND_LOST);
  EXPECT_EQ(steps(10, Reference::VALUE, Supervisor::MOTION), State::STOP);
  steps(10, Reference::NONE, Supervisor::EMERGENCY_STOP);
  EXPECT_EQ(step(Reference::NONE, Supervisor::NO_MOTION), State::IDLE);
  /* a device that does not move needs none */
  safety.activate(true);
  EXPECT_EQ(safety.state(), State::IDLE);
}

TEST_F(SafetyStateTest, KeepsTheFirstReason)
{
  run();
  steps(20, Reference::NONE, Supervisor::MOTION);
  step(Reference::NONE, Supervisor::NONE, true);
  EXPECT_EQ(safety.reason(), Reason::REFERENCE_LOST);
}

TEST_F(SafetyStateTest, ASupervisorThatStartsAgainDoesNotReleaseAStop)
{
  run();
  step(Reference::NONE, Supervisor::NONE, true);
  steps(10, Reference::NONE, Supervisor::EMERGENCY_STOP);
  EXPECT_TRUE(safety.acknowledged());
  safety.update({0.01, Reference::NONE, Supervisor::NO_MOTION, false, Reason::NONE, true});
  EXPECT_EQ(safety.state(), State::STOP); /* its first mode is no reset */
  EXPECT_FALSE(safety.acknowledged()); /* so it is an error for the new one, which then stops too */
  EXPECT_EQ(steps(10, Reference::VALUE, Supervisor::MOTION), State::STOP);
  steps(10, Reference::NONE, Supervisor::EMERGENCY_STOP);
  EXPECT_EQ(step(Reference::NONE, Supervisor::NO_MOTION), State::IDLE);
}

TEST_F(SafetyStateTest, WhatIsNotKnownStopsAMovingDevice)
{
  run();
  safety.update({0.01, Reference::VALUE, Supervisor::MOTION, false, Reason::UNKNOWN});
  EXPECT_EQ(safety.reason(), Reason::UNKNOWN);
}

TEST_F(SafetyStateTest, AControllerAboveThatGoesSilentStopsAMovingDevice)
{
  run();
  safety.update({0.01, Reference::VALUE, Supervisor::MOTION, false, Reason::COMMAND_LOST});
  EXPECT_EQ(safety.state(), State::STOP);
  EXPECT_EQ(safety.reason(), Reason::COMMAND_LOST);
}
