/**
 * @file test_actuators.cpp
 * @brief A device with its actuators off is no fault, nothing waits for it, and nothing moves it. A reset never gives
 *        power to a device that is off or has its actuators off, and one that took too long gives no power later. A
 *        device that fails stops all of them, and says why.
 */

#include <utility>

#include "supervisor_test.hpp"

namespace
{
constexpr char kTrees[] = R"(
  <BehaviorTree ID="Home"><ExecuteBehavior behavior="home"/></BehaviorTree>
  <BehaviorTree ID="Waits"><Sleep msec="60000"/></BehaviorTree>
  <BehaviorTree ID="WaitsAndGoesHome"><Sleep msec="60000"/></BehaviorTree>
)"; /**< the protocols */
constexpr char kEnded[] =
  "its program (ros2_control_node) ended: start the setup again"; /**< a crash of a driver */
}  // namespace

/** @brief A supervisor whose device can have its actuators off. */
class ActuatorsTest : public SupervisorTest
{
protected:
  /** @brief Start it all. */
  void begin()
  {
    SupervisorTest::begin(
      kTrees, {{"protocols", Names{"Home", "Waits", "WaitsAndGoesHome"}},
               {"WaitsAndGoesHome.recovery", "Home"},
               {"recovery_timeout", 1.5}});
  }

  Device & exo_{devices_.at("exo")}; /**< the device */
};

TEST_F(ActuatorsTest, NothingWaitsForADeviceWithItsActuatorsOffAndNothingMovesIt)
{
  exo_.state = DeviceState::STATE_ACTUATORS_OFF; /* as it starts */
  begin();
  EXPECT_TRUE(wait([this]() { return last_.actuators_off == Names{"exo"}; }));
  EXPECT_TRUE(last_.faults.empty());
  EXPECT_TRUE(last_.waiting.empty());
  EXPECT_TRUE(last_.switched_off.empty());

  EXPECT_EQ(start("Home"), "exo: the actuators are off");
  EXPECT_EQ(start("WaitsAndGoesHome"), "exo: the actuators are off"); /* its recovery moves it */
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "exo"), "exo: the actuators are off");
  EXPECT_EQ(start("Waits"), ""); /* this one moves nothing */
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_ON, "exo"), "not while a protocol runs");
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_OFF, "exo"), "not while a protocol runs");
  EXPECT_EQ(ask(Command::Request::COMMAND_STOP), "");
  EXPECT_TRUE(exo_.asked.empty());
}

TEST_F(ActuatorsTest, TheOperatorSwitchesTheActuatorsOnAndOff)
{
  begin();
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_ON, "nothing"), "there is no device 'nothing'");
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_OFF, "exo"), "");
  EXPECT_TRUE(wait([this]() { return last_.actuators_off == Names{"exo"}; }));
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_OFF, "exo"), ""); /* it is: nothing is asked */
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_ON, "exo"), "");
  EXPECT_TRUE(wait([this]() { return last_.actuators_off.empty(); }));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  play([this]() {
    EXPECT_EQ(
      modes_, std::vector<std::uint8_t>{State::MODE_STANDBY}); /* the switching is no fault */
    EXPECT_EQ(
      exo_.asked,
      (std::vector<int>{
        Switch::Request::COMMAND_ACTUATORS_OFF, Switch::Request::COMMAND_ACTUATORS_ON}));
  });
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "exo"), "");
}

TEST_F(ActuatorsTest, ActuatorsThatDoNotComeOnAreOffAndSayWhy)
{
  exo_.state = DeviceState::STATE_ACTUATORS_OFF;
  exo_.refuses = "the hardware 'exo' cannot be activated";
  begin();
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_ON, "exo"), ""); /* under way */
  EXPECT_TRUE(wait([this]() {
    return last_.reason ==
           "the actuators of exo could not be switched on: the hardware 'exo' cannot be "
           "activated";
  }))
    << last_.reason;
  EXPECT_TRUE(wait([this]() { return last_.actuators_off == Names{"exo"}; }));
  EXPECT_EQ(last_.mode, State::MODE_STANDBY);
}

TEST_F(ActuatorsTest, ActuatorsThatWentOffAfterAStopStayOffAfterTheReset)
{
  begin();
  emergencyStop();
  play([this]() {
    exo_.state = DeviceState::STATE_ACTUATORS_OFF;
    exo_.reason = "the actuators went off 2.0 s after the stop";
  });
  EXPECT_TRUE(wait([this]() { return last_.actuators_off == Names{"exo"}; }));
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_ON, "exo"), "not possible in EMERGENCY_STOP");
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "");
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
  EXPECT_EQ(last_.actuators_off, Names{"exo"});
  EXPECT_TRUE(exo_.asked.empty());
}

TEST_F(ActuatorsTest, TheOperatorSwitchesTheActuatorsOffDuringAnEmergencyStop)
{
  begin();
  emergencyStop();
  EXPECT_EQ(ask(Command::Request::COMMAND_ACTUATORS_OFF, "exo"), "");
  EXPECT_TRUE(wait([this]() { return last_.actuators_off == Names{"exo"}; }));
  EXPECT_EQ(last_.mode, State::MODE_EMERGENCY_STOP);
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "");
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
  EXPECT_EQ(last_.actuators_off, Names{"exo"});
  EXPECT_EQ(exo_.asked, std::vector<int>{Switch::Request::COMMAND_ACTUATORS_OFF});
}

TEST_F(ActuatorsTest, NoWayGivesPowerInAnEmergencyStopBeforeTheReset)
{
  begin();
  emergencyStop();
  EXPECT_EQ(ask(Command::Request::COMMAND_SWITCH_OFF, "exo"), "");
  EXPECT_TRUE(wait([this]() { return last_.switched_off == Names{"exo"}; }));
  EXPECT_EQ(ask(Command::Request::COMMAND_SWITCH_ON, "exo"), "not possible in EMERGENCY_STOP");
  EXPECT_EQ(exo_.asked, std::vector<int>{Switch::Request::COMMAND_OFF});
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "");
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
  EXPECT_EQ(ask(Command::Request::COMMAND_SWITCH_ON, "exo"), "");
  EXPECT_TRUE(wait([this]() { return exo_.asked.size() == 2U; }));
  EXPECT_EQ(exo_.asked.back(), Switch::Request::COMMAND_ON);
}

TEST_F(ActuatorsTest, AResetNeverGivesPowerAlsoWhenTheGeneratorServerStartedAgain)
{
  begin();
  using Off = std::pair<std::uint8_t, Names State::*>;
  for (const auto & [command, list] :
       {Off{Command::Request::COMMAND_SWITCH_OFF, &State::switched_off},
        Off{Command::Request::COMMAND_ACTUATORS_OFF, &State::actuators_off}}) {
    EXPECT_EQ(ask(command, "exo"), "");
    ASSERT_TRUE(wait([&]() { return last_.*list == Names{"exo"}; }));
    play([this]() {
      exo_.asked.clear();
      exo_.state = DeviceState::STATE_STARTING; /* another one, which does not know yet */
      exo_.reason = "its hardware is not active yet";
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    EXPECT_EQ(last_.mode, State::MODE_STANDBY) << last_.reason;
    emergencyStop();
    std::this_thread::sleep_for(std::chrono::milliseconds(1100)); /* the button is released */
    EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "");
    EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
    EXPECT_EQ(last_.*list, Names{"exo"});
    EXPECT_TRUE(exo_.asked.empty());

    /* and on again, for the next round */
    EXPECT_EQ(ask(Command::Request::COMMAND_SWITCH_ON, "exo"), "");
    EXPECT_EQ(
      ask(Command::Request::COMMAND_ACTUATORS_ON, "exo").find("no answer"), std::string::npos);
    EXPECT_TRUE(
      wait([this]() { return last_.switched_off.empty() && last_.actuators_off.empty(); }));
  }
}

TEST_F(ActuatorsTest, AResetThatTookTooLongIsGivenUpAndCanBeRepeated)
{
  begin();
  play([this]() {
    exo_.state = DeviceState::STATE_FAILED;
    exo_.reason = "the hardware 'exo' is inactive";
    exo_.slow = true;
  });
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_EMERGENCY_STOP; }));
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "exo: its generator server does not answer");
  EXPECT_TRUE(wait([this]() { return exo_.asked.size() == 2; }));
  play([this]() {
    EXPECT_EQ(
      exo_.asked,
      (std::vector<int>{Switch::Request::COMMAND_RECOVER, Switch::Request::COMMAND_GIVE_UP}));
    exo_.slow = false;
  });
  EXPECT_EQ(last_.mode, State::MODE_EMERGENCY_STOP);
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "");
  EXPECT_TRUE(last_.actuators_off.empty());
}

TEST_F(ActuatorsTest, TheCrashOfOneDriverStopsAllDevicesAndNamesItsProgram)
{
  auto & arm = devices_["arm"];
  SupervisorTest::begin(
    R"(<BehaviorTree ID="Waits"><Sleep msec="60000"/></BehaviorTree>)",
    {{"protocols", Names{"Waits"}}});
  EXPECT_EQ(start("Waits"), "");
  play([&arm]() {
    arm.state = DeviceState::STATE_FAILED;
    arm.reason = arm.refuses = kEnded;
  });
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_EMERGENCY_STOP; }));
  EXPECT_TRUE(wait([this]() { return last_.reason == std::string("arm: ") + kEnded; }))
    << last_.reason;
  EXPECT_EQ(last_.cause, State::CAUSE_FAULT);
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), std::string("arm: ") + kEnded);
  EXPECT_EQ(last_.mode, State::MODE_EMERGENCY_STOP);
}

/** Start ROS. @param argc Of main. @param argv Of main. @return 0 when all pass. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
