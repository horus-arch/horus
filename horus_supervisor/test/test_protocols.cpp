/**
 * @file test_protocols.cpp
 * @brief A protocol with a name that does not exist cannot start, and the others can. What follows a protocol
 *        that fails is its own setting. A step that only warns stops nothing, and the operator sees it. An error
 *        stops what runs, however short it is.
 */

#include <algorithm>

#include "supervisor_test.hpp"

namespace
{
constexpr char kTrees[] = R"(
  <BehaviorTree ID="Good"><AlwaysSuccess/></BehaviorTree>
  <BehaviorTree ID="Lasts"><Sleep msec="60000"/></BehaviorTree>
  <BehaviorTree ID="Fails"><AlwaysFailure/></BehaviorTree>
  <BehaviorTree ID="FailsAndRecovers"><AlwaysFailure/></BehaviorTree>
  <BehaviorTree ID="WrongBehavior"><ExecuteBehavior behavior="wlak"/></BehaviorTree>
  <BehaviorTree ID="WrongRecovery"><AlwaysSuccess/></BehaviorTree>
  <BehaviorTree ID="WrongDevice"><ExecuteBehavior device="other" behavior="home"/></BehaviorTree>
  <BehaviorTree ID="WrongCalibration"><Calibrate node="/human/emg" calibration="mcv"/></BehaviorTree>
  <BehaviorTree ID="Triggers"><SendTrigger/></BehaviorTree>
  <BehaviorTree ID="NoNode"><Calibrate node="/human/gme" calibration="mvc"/></BehaviorTree>
)"; /**< the protocols */
}  // namespace

/** @brief A supervisor with a device that works, and has the behavior `home`. */
class ProtocolsTest : public SupervisorTest
{
protected:
  /** @brief Start it all, and wait until a protocol can start. */
  void SetUp() override
  {
    calibrations_["/human/emg"].names = {"mvc"};
    begin(
      kTrees, {{"protocols",
                Names{
                  "Good", "Lasts", "Fails", "FailsAndRecovers", "WrongBehavior", "WrongRecovery",
                  "WrongDevice", "WrongCalibration", "NoNode", "Triggers"}},
               {"triggers", Names{"/sensors/nobody/send_trigger"}},
               {"FailsAndRecovers.recovery", "Good"},
               {"WrongRecovery.recovery", "WrongBehavior"}});
  }
};

TEST_F(ProtocolsTest, AWrongNameStopsOnlyItsOwnProtocol)
{
  EXPECT_EQ(start("WrongBehavior"), "exo has no behavior 'wlak'");
  EXPECT_EQ(start("WrongRecovery"), "exo has no behavior 'wlak'"); /* before it is needed */
  EXPECT_NE(start("WrongDevice").find("there is no device other"), std::string::npos);
  EXPECT_EQ(start("WrongCalibration"), "/human/emg has no calibration 'mcv'");
  EXPECT_EQ(start("NoNode"), "/human/gme does not say its calibrations");
  /* and the operator sees it before the start */
  EXPECT_TRUE(wait([this]() { return last_.warnings.size() == 5U; }));
  EXPECT_EQ(last_.warnings.front(), "WrongBehavior cannot start: exo has no behavior 'wlak'");
  EXPECT_EQ(last_.mode, State::MODE_STANDBY);

  EXPECT_EQ(start("Good"), "");
  EXPECT_TRUE(wait([this]() { return last_.reason == "Good is done"; }));
}

TEST_F(ProtocolsTest, AProtocolThatFailsStaysOrRecoversAsItSays)
{
  EXPECT_EQ(start("Fails"), "");
  EXPECT_TRUE(wait([this]() { return last_.cause == State::CAUSE_TREE_FAILED; }));
  EXPECT_EQ(last_.reason.find("Fails failed"), 0U) << last_.reason;
  EXPECT_EQ(modes_, (std::vector<std::uint8_t>{State::MODE_RUN, State::MODE_STANDBY}));

  EXPECT_EQ(start("FailsAndRecovers"), "");
  EXPECT_TRUE(wait([this]() { return last_.reason == "Good is done"; }));
  EXPECT_EQ(
    modes_,
    (std::vector<std::uint8_t>{State::MODE_RUN, State::MODE_RECOVERY, State::MODE_STANDBY}));
}

TEST_F(ProtocolsTest, AnErrorStopsWhatRunsAlsoWhenItIsGoneBeforeTheNextCheck)
{
  const std::string part = "/devices/exo/safety_controller";
  EXPECT_EQ(start("Lasts"), "");
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_RUN; }));
  blink("/sensors/other"); /* nobody needs it */
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  play([this]() { EXPECT_EQ(last_.mode, State::MODE_RUN); });
  blink(part);
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_EMERGENCY_STOP; }));
  EXPECT_EQ(last_.cause, State::CAUSE_FAULT);
  EXPECT_EQ(last_.reason, part + ": for a moment");
}

TEST_F(ProtocolsTest, AStepThatOnlyWarnsIsSaidUntilTheNextProtocol)
{
  const std::string warning =
    "trigger: none from /sensors/nobody/send_trigger: there is no such service";
  const auto said = [&]() {
    return std::count(last_.warnings.begin(), last_.warnings.end(), warning) == 1;
  };
  play([this]() { session_.recording = true; });
  std::this_thread::sleep_for(std::chrono::milliseconds(200)); /* until the supervisor knows it */
  EXPECT_EQ(start("Triggers"), "");
  EXPECT_TRUE(wait([&]() { return last_.reason == "Triggers is done" && said(); }));
  EXPECT_EQ(start("Good"), "");
  EXPECT_TRUE(wait([&]() { return last_.reason == "Good is done" && !said(); }));
}

TEST_F(ProtocolsTest, ATrialIsNotRecordedBecauseTheOneBeforeWas)
{
  play([this]() { session_.recording = true; });
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  play([this]() { session_speaks_ = false; }); /* it says nothing yet about the next trial */
  EXPECT_EQ(start("Triggers"), "");
  EXPECT_TRUE(wait([this]() { return last_.reason == "Triggers is done"; }));
  EXPECT_EQ(
    std::count(
      last_.warnings.begin(), last_.warnings.end(),
      "trigger: no trial is recorded: it is sent all the same"),
    1);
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
