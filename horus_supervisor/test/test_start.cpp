/**
 * @file test_start.cpp
 * @brief What only the start asks for: the limits of the subject in every device that it moves, and a session that is
 *        ready to record a trial. A recovery asks for nothing.
 */

#include "supervisor_test.hpp"

namespace
{
constexpr char kTrees[] = R"(
  <BehaviorTree ID="Home"><ExecuteBehavior behavior="home"/></BehaviorTree>
  <BehaviorTree ID="Still"><Sleep msec="60000"/></BehaviorTree>
  <BehaviorTree ID="FailsAndGoesHome">
    <Sequence><Sleep msec="400"/><AlwaysFailure/></Sequence></BehaviorTree>
)";                                                  /**< the protocols */
constexpr char kNode[] = "/devices/exo/calibration"; /**< calibrates the device */
}  // namespace

/** @brief A supervisor with a device that keeps a limit of the subject S01. */
class StartTest : public SupervisorTest
{
protected:
  /**
   * @brief Start it all.
   * @param needs_recording  Whether a trial needs the session.
   */
  void begin(bool needs_recording = true)
  {
    session_.subject = "S01";
    if (devices_.at("exo").calibrates) {
      auto & node = calibrations_[kNode];
      node.subject = "S01";
      node.names = {"knee_range"};
      node.calibrations.resize(1);
      auto & knee = node.calibrations.front();
      knee.calibration = "knee_range";
      knee.unit = "right_knee_sagittal";
      knee.calibrated = knee.limits = knee.applied = true;
    }
    SupervisorTest::begin(
      kTrees, {{"protocols", Names{"Home", "Still", "FailsAndGoesHome"}},
               {"FailsAndGoesHome.recovery", "Home"},
               {"Still.record", false},
               {"needs_recording", needs_recording}});
  }

  /** @brief The limit of the knee. @return Its state, as the test plays it. */
  horus_msgs::msg::Calibration & knee() { return calibrations_.at(kNode).calibrations.front(); }

  /** @brief Let everybody hear what changed. */
  static void settle() { std::this_thread::sleep_for(std::chrono::milliseconds(200)); }

  /** @brief Stop what runs, and wait for the end. */
  void stop()
  {
    EXPECT_EQ(ask(Command::Request::COMMAND_STOP), "");
    EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
  }
};

TEST_F(StartTest, AnEmptyNameInAListIsNobodyToWaitFor)
{
  SupervisorTest::begin(kTrees, {{"protocols", Names{"Home"}}, {"critical", Names{""}}});
  EXPECT_TRUE(wait([this]() { return last_.waiting.empty(); }));
}

TEST_F(StartTest, ALimitThatIsNotAppliedRefusesEveryStartThatMovesTheDevice)
{
  begin();
  play([this]() { knee().applied = knee().calibrated = false; });
  settle();
  const std::string why =
    "exo: its safety controller has not taken the limits of the subject: right_knee_sagittal "
    "(knee_range)";
  EXPECT_EQ(start("Home"), why);
  EXPECT_EQ(start("FailsAndGoesHome"), why); /* its recovery would move it */
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "exo"), why);
  EXPECT_EQ(start("Still"), ""); /* this one moves nothing */
  stop();

  play([this]() {
    knee().applied = true;
    session_.subject = "S02";
  });
  settle();
  EXPECT_EQ(start("Home"), "exo: it still has the calibrations and limits of S01, not of S02");
  play([this]() { calibrations_.at(kNode).subject = "S02"; });
  settle();
  EXPECT_EQ(start("Home"), "");
}

TEST_F(StartTest, ACalibrationNodeThatWentSilentRefusesTheStart)
{
  begin();
  play([this]() {
    calibrations_.clear();
    devices_.at("exo").calibrates = false;
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(3300));
  EXPECT_EQ(
    start("Home"),
    "exo: its calibration node is silent: nobody knows which limits of the subject it keeps");
}

TEST_F(StartTest, ACalibrationNodeThatNeverCameRefusesTheStart)
{
  devices_.at("exo").calibrates = false;
  begin();
  const std::string why = "exo: its calibration node says nothing: the subject may have limits";
  EXPECT_EQ(start("Home"), why);
  play([this]() { devices_.at("exo").calibrates = true; });
  settle();
  EXPECT_EQ(start("Home"), "");
}

TEST_F(StartTest, ALimitThatWasNeverMeasuredIsAWarning)
{
  begin();
  EXPECT_TRUE(last_.warnings.empty());
  play([this]() { knee().calibrated = false; });
  const std::string line =
    "exo: the subject has no measured limit for right_knee_sagittal (knee_range): a normal one "
    "counts, or the full range of the device";
  EXPECT_TRUE(wait([&]() { return last_.warnings == Names{line}; }));
  EXPECT_EQ(start("Home"), "");
}

TEST_F(StartTest, LimitsOfTheBodyThatAreNotInTheSafetyControllerRefuseTheStart)
{
  begin();
  const std::string why = "the joint limits of the body of S01 are not known yet";
  play([this, &why]() { calibrations_.begin()->second.unkept = why; });
  settle();
  EXPECT_EQ(start("Home"), "exo: " + why);
  play([this]() { calibrations_.begin()->second.unkept.clear(); });
  settle();
  EXPECT_EQ(start("Home"), "");
}

TEST_F(StartTest, ARecoveryIsNeverRefused)
{
  begin();
  EXPECT_EQ(start("FailsAndGoesHome"), "");
  play([this]() {
    knee().applied = false;
    session_.ready = false;
  });
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_RECOVERY; }));
}

TEST_F(StartTest, ATrialWaitsForTheRecorder)
{
  begin();
  play([this]() { session_.ready = false; });
  settle();
  EXPECT_EQ(start("Home"), "the recorder is not ready");
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "exo"), "the recorder is not ready");
  EXPECT_TRUE(last_.waiting.empty()); /* only a start asks for it */
  EXPECT_EQ(last_.not_recorded, Names{"Still"});
  EXPECT_EQ(start("Still"), "");                   /* it leaves no trial */
  EXPECT_EQ(start("Home"), "not possible in RUN"); /* and the mode says more than the recorder */
  EXPECT_EQ(last_.not_recorded, Names{"Still"});
  stop();
  /* a program is always recorded, also one with the name of a protocol that is not */
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "Still"), "the recorder is not ready");
  play([this]() { session_.ready = true; });
  settle();
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "Still"), "");
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_RUN; }));
  EXPECT_TRUE(last_.not_recorded.empty());
  stop();
  EXPECT_EQ(last_.not_recorded, Names{"Still"});

  play([this]() { session_speaks_ = false; });
  std::this_thread::sleep_for(std::chrono::milliseconds(3300));
  EXPECT_EQ(start("Home"), "the session is silent");
  EXPECT_EQ(start("Still"), "");
}

TEST_F(StartTest, ASessionThatNeverSpokeRefusesTheStart)
{
  session_speaks_ = false;
  begin();
  EXPECT_EQ(start("Home"), "the session is silent");
  EXPECT_EQ(start("Still"), "");
}

TEST_F(StartTest, ASetupCanDoWithoutARecording)
{
  session_speaks_ = false;
  begin(false);
  EXPECT_EQ(start("Home"), "");
}

TEST_F(StartTest, NothingStartsWithoutTheEmergencyStopThatTheSetupNames)
{
  bool waited = false;
  std::thread wall([&]() {
    waited = wait(
      [this]() { return last_.waiting == Names{"the emergency stop 'wall' has not spoken yet"}; });
    play([this]() { wall_speaks_ = true; });
  });
  SupervisorTest::begin(
    kTrees, {{"protocols", Names{"Home"}}, {"buttons", Names{"wall"}}, {"source_timeout", 1.0}});
  wall.join();
  EXPECT_TRUE(waited);
  EXPECT_EQ(start("Home"), "");

  play([this]() { wall_speaks_ = false; }); /* somebody pulls its plug */
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_EMERGENCY_STOP; }));
  EXPECT_EQ(last_.faults, Names{"the emergency stop 'wall' is silent"});
  EXPECT_NE(ask(Command::Request::COMMAND_RESET), "");
  play([this]() { wall_speaks_ = true; });
  settle();
  EXPECT_EQ(ask(Command::Request::COMMAND_RESET), "");
  EXPECT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
}

TEST_F(StartTest, ASetupCanAllowNoPrograms)
{
  SupervisorTest::begin(kTrees, {{"protocols", Names{"Home"}}, {"programs", false}});
  EXPECT_EQ(ask(Command::Request::COMMAND_PROGRAM, "exo"), "this setup allows no programs");
  EXPECT_EQ(start("Home"), "");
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
