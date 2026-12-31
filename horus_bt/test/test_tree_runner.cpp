/**
 * @file test_tree_runner.cpp
 * @brief Trees with a generator server and a node with calibrations, both played by the test.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "horus_bt/tree_runner.hpp"
#include "horus_common/executor.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

using Action = horus_msgs::action::ExecuteBehavior;
using Goal = rclcpp_action::ServerGoalHandle<Action>;
using Calibrate = horus_msgs::action::Calibrate;
using Calibration = rclcpp_action::ServerGoalHandle<Calibrate>;
using Finish = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

/** Trees of the test. */
const char kTrees[] = R"(
<root BTCPP_format="4">
  <BehaviorTree ID="Once"><ExecuteBehavior behavior="home"/></BehaviorTree>
  <BehaviorTree ID="Nested"><SubTree ID="Once"/></BehaviorTree>
  <BehaviorTree ID="Fails"><ExecuteBehavior behavior="broken"/></BehaviorTree>
  <BehaviorTree ID="Refused"><ExecuteBehavior behavior="unknown"/></BehaviorTree>
  <BehaviorTree ID="Walk"><ExecuteBehavior behavior="walk"/></BehaviorTree>
  <BehaviorTree ID="ShortWalk"><ExecuteBehavior behavior="walk" duration="0.3"/></BehaviorTree>
  <BehaviorTree ID="Slow"><ExecuteBehavior behavior="home" speed="0.5" inputs="level=0.4 a/b=-1"/></BehaviorTree>
  <BehaviorTree ID="NoSpeed"><ExecuteBehavior behavior="home" speed="0"/></BehaviorTree>
  <BehaviorTree ID="NoInputs"><ExecuteBehavior behavior="home" inputs="level"/></BehaviorTree>
  <BehaviorTree ID="Trial">
    <Sequence>
      <ExecuteBehavior behavior="home"/>
      <ExecuteBehavior behavior="walk" duration="0.2" device="exo"/>
      <ExecuteBehavior behavior="home"/>
    </Sequence>
  </BehaviorTree>
  <BehaviorTree ID="NoBehavior"><ExecuteBehavior/></BehaviorTree>
  <BehaviorTree ID="NoNumber"><ExecuteBehavior behavior="walk" duration="long"/></BehaviorTree>
  <BehaviorTree ID="NoTime"><ExecuteBehavior behavior="walk" duration="0"/></BehaviorTree>
  <BehaviorTree ID="NoDevice"><ExecuteBehavior behavior="home" device="other"/></BehaviorTree>
  <BehaviorTree ID="Waits"><Sleep msec="10"/></BehaviorTree>
  <BehaviorTree ID="Arm"><ExecuteBehavior behavior="home" device="arm"/></BehaviorTree>
  <BehaviorTree ID="Both">
    <Sequence>
      <ExecuteBehavior behavior="home" device="exo"/>
      <ExecuteBehavior behavior="home" device="arm"/>
    </Sequence>
  </BehaviorTree>
  <BehaviorTree ID="BothNested">
    <Sequence>
      <SubTree ID="Arm"/>
      <ExecuteBehavior behavior="home" device="exo"/>
    </Sequence>
  </BehaviorTree>
  <BehaviorTree ID="AtHome"><AtPose pose="right_knee_sagittal=0.1 left_knee_sagittal=0.1"/></BehaviorTree>
  <BehaviorTree ID="AtHip"><AtPose pose="right_hip_sagittal=0.0" tolerance="0.2"/></BehaviorTree>
  <BehaviorTree ID="WaitForHome">
    <RetryUntilSuccessful num_attempts="-1"><SubTree ID="AtHome"/></RetryUntilSuccessful></BehaviorTree>
  <BehaviorTree ID="NoPose"><AtPose pose="right_knee_sagittal"/></BehaviorTree>
  <BehaviorTree ID="TwicePose"><AtPose pose="right_knee_sagittal=0.1 right_knee_sagittal=0.2"/></BehaviorTree>
  <BehaviorTree ID="NoTolerance"><AtPose pose="right_knee_sagittal=0.1" tolerance="-1"/></BehaviorTree>
  <BehaviorTree ID="Rest"><Calibrate node="/test/sensor" calibration="rest" unit="left"/></BehaviorTree>
  <BehaviorTree ID="Weak"><Calibrate node="/test/sensor" calibration="weak"/></BehaviorTree>
  <BehaviorTree ID="NoCalibration"><Calibrate node="/test/sensor"/></BehaviorTree>
  <BehaviorTree ID="Triggers">
    <Sequence>
      <SendTrigger/>
      <ExecuteBehavior behavior="home"/>
    </Sequence>
  </BehaviorTree>
  <BehaviorTree ID="Chosen">
    <Sequence>
      <Script code="which:='arm'"/>
      <ExecuteBehavior behavior="home" device="{which}"/>
    </Sequence>
  </BehaviorTree>
</root>)";

/** @brief What the generator server says when it is asked to finish the walk. */
enum class Answer
{
  YES,
  NO,
  NOTHING
};

/**
 * @brief A generator server: home ends at once, walk only when it is asked to finish and its stride is over, broken
 *        fails. A node with calibrations: rest collects until the test says that it is done, weak fails.
 */
class TreeRunnerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_tree_runner");
    server = rclcpp_action::create_server<Action>(
      node, "/devices/exo/generator_server/execute_behavior",
      [](const auto &, const std::shared_ptr<const Action::Goal> & goal) {
        return goal->behavior == "unknown" ? rclcpp_action::GoalResponse::REJECT
                                           : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const auto &) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](const std::shared_ptr<Goal> & goal) {
        const auto behavior = goal->get_goal()->behavior;
        const auto result = std::make_shared<Action::Result>();
        started += behavior + " ";
        last = *goal->get_goal();
        if (behavior == "home") {
          goal->succeed(result);
        } else if (behavior == "broken") {
          result->message = "the knee does not follow";
          goal->abort(result);
        } else {
          walking = goal;
        }
      });
    finisher = node->create_service<Finish>(
      "/devices/exo/generator_server/finish",
      [this](const std::shared_ptr<rmw_request_id_t> header, const Finish::Request::SharedPtr) {
        ++asked_to_finish;
        if (answer == Answer::NOTHING) {
          return;
        }
        Finish::Response response;
        response.success = answer == Answer::YES;
        if (response.success) {
          stride_ends = std::chrono::steady_clock::now() + stride.load();
        }
        finisher->send_response(*header, response);
      });
    calibrations = rclcpp_action::create_server<Calibrate>(
      node, "/test/sensor/calibrate",
      [](const auto &, const auto &) { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
      [](const auto &) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](const std::shared_ptr<Calibration> & goal) {
        asked = goal->get_goal()->calibration + " " + goal->get_goal()->unit;
        if (goal->get_goal()->calibration == "weak") {
          auto result = std::make_shared<Calibrate::Result>();
          result->message = "the signal is too weak";
          goal->abort(result);
        } else {
          collecting = goal;
        }
      });
    timer = node->create_wall_timer(5ms, [this]() {
      if (collecting && finish) {
        collecting->succeed(std::make_shared<Calibrate::Result>());
        collecting.reset();
      }
      if (collecting && collecting->is_canceling()) {
        collecting->canceled(std::make_shared<Calibrate::Result>());
        collecting.reset();
        ++canceled;
      }
      if (walking && stride_ends && std::chrono::steady_clock::now() >= *stride_ends) {
        walking->succeed(std::make_shared<Action::Result>());
        walking.reset();
        stride_ends.reset();
        ++finished;
      }
      if (walking && walking->is_canceling()) {
        walking->canceled(std::make_shared<Action::Result>());
        walking.reset();
        ++canceled;
      }
    });
    executor.add_node(node);
    thread = std::thread([this]() { executor.spin(); });

    file = std::filesystem::temp_directory_path() / ("trees_" + std::to_string(getpid()) + ".xml");
    std::ofstream(file) << kTrees;
    context = std::make_shared<horus_bt::Context>(node);
    context->devices["exo"] = std::make_shared<horus_bt::DeviceClient>(node, "exo", 0.3);
    runner = std::make_unique<horus_bt::TreeRunner>(
      context, std::vector<std::string>{}, std::vector<std::string>{file.string()});
  }

  void TearDown() override
  {
    runner.reset();
    executor.cancel();
    thread.join();
    std::filesystem::remove(file);
  }

  /** Wait. @param done For this. @return Whether it happened. */
  static bool wait(const std::function<bool()> & done)
  {
    for (int i = 0; i < 1000 && !done(); ++i) {
      std::this_thread::sleep_for(5ms);
    }
    return done();
  }

  /** Run a tree to its end. @param tree Its name. @return "ok", or why it failed. */
  std::string run(const std::string & tree)
  {
    std::atomic<bool> ended{false};
    std::string result;
    runner->start(tree, [&](bool succeeded, const std::string & problem) {
      result = succeeded ? "ok" : problem;
      ended = true;
    });
    EXPECT_TRUE(wait([&]() { return ended.load(); })) << tree;
    return result;
  }

  rclcpp::Node::SharedPtr node;
  rclcpp_action::Server<Action>::SharedPtr server;
  rclcpp_action::Server<Calibrate>::SharedPtr calibrations;
  rclcpp::Service<Finish>::SharedPtr finisher;
  rclcpp::TimerBase::SharedPtr timer;
  std::shared_ptr<Goal> walking;
  std::atomic<Answer> answer{Answer::YES};
  std::atomic<std::chrono::milliseconds> stride{0ms}; /**< from the request to the end of a walk */
  std::optional<std::chrono::steady_clock::time_point> stride_ends; /* only the executor uses it */
  std::atomic<int> asked_to_finish{0};
  std::atomic<int> finished{0};
  std::shared_ptr<Calibration> collecting; /* only the executor uses it */
  std::string started;
  Action::Goal last;               /**< the last goal of the generator server */
  std::string asked;               /* the last calibration and unit */
  std::atomic<bool> finish{false}; /* ends the calibration that collects */
  std::atomic<int> canceled{0};
  horus_common::Executor executor;
  std::thread thread;
  std::filesystem::path file;
  std::shared_ptr<horus_bt::Context> context;
  std::unique_ptr<horus_bt::TreeRunner> runner;
};

TEST_F(TreeRunnerTest, RunsATrial)
{
  EXPECT_EQ(run("Trial"), "ok");
  EXPECT_EQ(started, "home walk home ");
  EXPECT_EQ(finished, 1);
  EXPECT_EQ(canceled, 0);
}

TEST_F(TreeRunnerTest, RunsASubtree)
{
  EXPECT_EQ(run("Nested"), "ok");
}

TEST_F(TreeRunnerTest, SaysWhyItFailed)
{
  EXPECT_EQ(run("Fails"), "broken: the knee does not follow");
  EXPECT_EQ(run("Refused"), "unknown: the generator server refused unknown");
}

TEST_F(TreeRunnerTest, AfterItsDurationAWalkCompletesItsStride)
{
  stride = 2300ms; /* longer than any wait for an answer */
  const auto before = std::chrono::steady_clock::now();
  EXPECT_EQ(run("ShortWalk"), "ok");
  EXPECT_GE(std::chrono::steady_clock::now() - before, 300ms + 2300ms);
  EXPECT_EQ(asked_to_finish, 1);
  EXPECT_EQ(finished, 1);
  EXPECT_EQ(canceled, 0);
}

TEST_F(TreeRunnerTest, AWalkThatCannotBeFinishedIsCanceled)
{
  const auto lasts = [this]() {
    const auto before = std::chrono::steady_clock::now();
    EXPECT_EQ(run("ShortWalk"), "ok");
    return std::chrono::steady_clock::now() - before;
  };
  answer = Answer::NO;
  EXPECT_LT(lasts(), 1250ms); /* it does not wait for a second */
  EXPECT_EQ(canceled, 1);
  answer = Answer::NOTHING;
  EXPECT_GE(lasts(), 1300ms);
  EXPECT_EQ(canceled, 2);
  EXPECT_EQ(asked_to_finish, 2);
  finisher.reset();
  lasts();
  EXPECT_EQ(canceled, 3);
  EXPECT_EQ(finished, 0);
}

TEST_F(TreeRunnerTest, HaltCancelsAWalkThatFinishes)
{
  stride = 60000ms;
  std::atomic<bool> called{false};
  runner->start("ShortWalk", [&](bool, const std::string &) { called = true; });
  ASSERT_TRUE(wait([this]() { return asked_to_finish == 1; }));
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(canceled, 0);
  runner->halt();
  EXPECT_TRUE(wait([this]() { return canceled == 1; }));
  EXPECT_FALSE(called);
}

TEST_F(TreeRunnerTest, HaltCancelsTheBehaviorAndDoesNotCallBack)
{
  std::atomic<bool> called{false};
  runner->start("Walk", [&](bool, const std::string &) { called = true; });
  ASSERT_TRUE(wait([this]() { return !started.empty(); }));
  std::this_thread::sleep_for(50ms);
  runner->halt();
  EXPECT_TRUE(wait([this]() { return canceled == 1; }));
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(called);
}

TEST_F(TreeRunnerTest, HaltBeforeTheAnswerAlsoCancels)
{
  ASSERT_EQ(run("Once"), "ok"); /* now the client knows the server */
  for (int i = 0; i < 20; ++i) {
    const int before = canceled;
    const auto starts = started.size();
    runner->start("Walk", [](bool, const std::string &) {});
    std::this_thread::sleep_for(std::chrono::microseconds(100 * i));
    runner->halt();
    std::this_thread::sleep_for(60ms);
    if (started.size() > starts) {
      EXPECT_TRUE(wait([&]() { return canceled == before + 1; })) << "walk was left behind";
    }
  }
}

TEST_F(TreeRunnerTest, CancelsWhatIsOlderAndNotWhatIsNewer)
{
  ASSERT_EQ(run("Once"), "ok");
  const auto device = context->devices["exo"];
  const auto old = device->run("walk");
  ASSERT_TRUE(wait([&]() { return old->state() == horus_bt::BehaviorRun::State::RUNNING; }));
  device->cancelBefore(node->now());
  EXPECT_TRUE(wait([&]() { return old->state() == horus_bt::BehaviorRun::State::CANCELED; }));
  const auto stop = node->now();
  const auto next = device->run("walk");
  ASSERT_TRUE(wait([&]() { return next->state() == horus_bt::BehaviorRun::State::RUNNING; }));
  device->cancelBefore(stop);
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(next->state(), horus_bt::BehaviorRun::State::RUNNING);
  next->cancel();
  EXPECT_TRUE(wait([&]() { return next->state() == horus_bt::BehaviorRun::State::CANCELED; }));
}

TEST_F(TreeRunnerTest, ANewTreeReplacesTheOldOne)
{
  runner->start("Walk", [](bool, const std::string &) { FAIL() << "it was replaced"; });
  ASSERT_TRUE(wait([this]() { return !started.empty(); }));
  EXPECT_EQ(run("Once"), "ok");
  EXPECT_TRUE(wait([this]() { return canceled == 1; }));
}

TEST_F(TreeRunnerTest, FindsWrongTreesBeforeTheyRun)
{
  EXPECT_NO_THROW(runner->uses("Trial"));
  EXPECT_THROW(runner->uses("Nothing"), std::exception);
  EXPECT_THROW(runner->uses("NoBehavior"), std::exception);
  EXPECT_THROW(runner->uses("NoCalibration"), std::exception);
  EXPECT_THROW(runner->uses("NoDevice"), std::exception);
  EXPECT_THROW(runner->uses("NoNumber"), std::exception);
  EXPECT_THROW(runner->uses("NoTime"), std::exception);
}

TEST_F(TreeRunnerTest, RefusesTwoTreesOfTheSameName)
{
  const auto other = file.string() + ".other.xml";
  const auto load = [&](const std::string & trees, const std::vector<std::string> & files) {
    std::ofstream(other) << R"(<root BTCPP_format="4">)" << trees << "</root>";
    try {
      horus_bt::TreeRunner(context, {}, files);
    } catch (const std::exception & e) {
      return std::string(e.what());
    }
    return std::string();
  };
  const std::string once = R"(<BehaviorTree ID="Once"><AlwaysFailure/></BehaviorTree>)";
  const std::string mine = R"(<BehaviorTree ID="Mine"><SubTree ID="Once"/></BehaviorTree>)";
  EXPECT_EQ(
    load(once, {file.string(), other}),
    "the tree 'Once' is in " + file.string() + " and again in " + other);
  EXPECT_EQ(
    load(mine + mine, {other}), "the tree 'Mine' is in " + other + " and again in " + other);
  EXPECT_EQ(load("<!-- " + once + " -->" + mine, {file.string(), other}), "");
  std::filesystem::remove(other);
}

TEST_F(TreeRunnerTest, SaysWhichDevicesATreeMoves)
{
  using Names = std::vector<std::string>;
  EXPECT_EQ(
    runner->uses("Trial").devices, Names{"exo"}); /* the only one, also when it is not written */
  EXPECT_EQ(runner->uses("Nested").devices, Names{"exo"});
  EXPECT_EQ(runner->uses("Waits").devices, Names{});

  context->devices["arm"] = std::make_shared<horus_bt::DeviceClient>(node, "arm", 0.05);
  EXPECT_EQ(runner->uses("Arm").devices, Names{"arm"});
  EXPECT_EQ(runner->uses("Both").devices, (Names{"arm", "exo"}));
  EXPECT_EQ(runner->uses("BothNested").devices, (Names{"arm", "exo"}));
  EXPECT_EQ(runner->uses("Chosen").devices, (Names{"arm", "exo"})); /* it can be any of them */
  EXPECT_EQ(runner->uses("Waits").devices, Names{});
  EXPECT_THROW(runner->uses("Once"), std::exception); /* which one? */
}

TEST_F(TreeRunnerTest, WithoutADeviceATreeThatMovesOneIsRefused)
{
  context->devices.clear();
  EXPECT_TRUE(runner->uses("Waits").devices.empty());
  EXPECT_EQ(run("Waits"), "ok");
  for (const std::string tree : {"Trial", "AtHome"}) {
    try {
      runner->uses(tree);
      ADD_FAILURE() << tree << " is not refused";
    } catch (const std::exception & problem) {
      EXPECT_NE(std::string(problem.what()).find("the setup has no device"), std::string::npos)
        << problem.what();
    }
  }
}

TEST_F(TreeRunnerTest, SaysWhichBehaviorsAndCalibrationsATreeRuns)
{
  using Behaviors = std::vector<std::pair<std::string, std::string>>;
  EXPECT_EQ(runner->uses("Nested").behaviors, (Behaviors{{"exo", "home"}}));
  EXPECT_TRUE(runner->uses("AtHome").behaviors.empty());
  EXPECT_EQ(runner->uses("Rest").calibrations, std::vector<std::string>{"/test/sensor/rest"});

  context->devices["arm"] = std::make_shared<horus_bt::DeviceClient>(node, "arm", 0.05);
  EXPECT_EQ(runner->uses("Arm").behaviors, (Behaviors{{"arm", "home"}}));
  EXPECT_TRUE(runner->uses("Chosen").behaviors.empty()); /* its device is known only when it runs */
}

TEST_F(TreeRunnerTest, CalibratesAsAStepAndSaysSoWhileItRuns)
{
  using Names = std::vector<std::string>;
  std::atomic<bool> ended{false};
  std::string result;
  runner->start("Rest", [&](bool succeeded, const std::string & problem) {
    result = succeeded ? "ok" : problem;
    ended = true;
  });
  ASSERT_TRUE(wait([this]() { return context->calibrating() == Names{"/test/sensor/rest"}; }));
  ASSERT_TRUE(wait([this]() { return asked == "rest left"; }));
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(ended); /* it waits for the result */
  finish = true;       /* the operator says that it is done */
  ASSERT_TRUE(wait([&]() { return ended.load(); }));
  EXPECT_EQ(result, "ok");
  EXPECT_EQ(context->calibrating(), Names{});
  EXPECT_EQ(runner->uses("Rest").devices, Names{}); /* it moves nothing */
}

TEST_F(TreeRunnerTest, ACalibrationThatFailsOrIsHaltedEnds)
{
  EXPECT_EQ(run("Weak"), "/test/sensor weak: the signal is too weak");
  EXPECT_TRUE(context->calibrating().empty());

  runner->start("Rest", [](bool, const std::string &) {});
  ASSERT_TRUE(wait([this]() { return asked == "rest left"; }));
  std::this_thread::sleep_for(50ms);
  runner->halt();
  EXPECT_TRUE(wait([this]() { return canceled == 1; })); /* without a result */
  EXPECT_TRUE(context->calibrating().empty());
}

/** @brief Drivers with a sync output, played by the test: one gives the pulse, one says why not, one says nothing. */
class TriggerTest : public TreeRunnerTest
{
protected:
  void SetUp() override
  {
    TreeRunnerTest::SetUp();
    const auto give = [this](
                        const std::string & name, const std::string & why,
                        rclcpp::Service<Finish>::SharedPtr & service, bool answers) {
      service = node->create_service<Finish>(
        name, [this, why, &service, answers](
                const std::shared_ptr<rmw_request_id_t> header, const Finish::Request::SharedPtr) {
          before = started; /* what ran before the pulse */
          ++pulses;
          if (answers) {
            Finish::Response response;
            response.success = why.empty();
            response.message = why;
            service->send_response(*header, response);
          }
        });
    };
    give("/test/camera/send_trigger", "", camera, true);
    give("/test/plate/send_trigger", "no cable", plate, true);
    give("/test/silent/send_trigger", "", silent, false);
  }

  /** Name who gets it, and wait until they are found. @param names Their services. */
  void receivers(const std::vector<std::string> & names)
  {
    context->triggers = names;
    runner->uses("Triggers"); /* as the supervisor does at its start */
    std::this_thread::sleep_for(300ms);
  }

  rclcpp::Service<Finish>::SharedPtr camera;
  rclcpp::Service<Finish>::SharedPtr plate;
  rclcpp::Service<Finish>::SharedPtr silent;
  std::atomic<int> pulses{0};
  std::string before; /* only read after a pulse */
};

TEST_F(TriggerTest, ATriggerWaitsUntilTheTrialIsRecorded)
{
  receivers({"/test/camera/send_trigger"});
  std::atomic<bool> ended{false};
  runner->start("Triggers", [&](bool succeeded, const std::string &) { ended = succeeded; });
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(pulses, 0); /* it would be in no recording */
  context->recording = true;
  ASSERT_TRUE(wait([&]() { return ended.load(); }));
  EXPECT_EQ(pulses, 1);
  EXPECT_EQ(before, ""); /* the next step waited for it */
  EXPECT_EQ(started, "home ");
  EXPECT_TRUE(context->warnings().empty());
  EXPECT_TRUE(runner->uses("Triggers").calibrations.empty());
}

TEST_F(TriggerTest, AStopSkipsTheTriggerThatStillWaits)
{
  receivers({"/test/camera/send_trigger"});
  runner->start("Triggers", [](bool, const std::string &) { FAIL() << "it was stopped"; });
  std::this_thread::sleep_for(300ms);
  runner->halt();
  context->recording = true;
  std::this_thread::sleep_for(2500ms); /* longer than it waits for a recording */
  EXPECT_EQ(pulses, 0);
  EXPECT_TRUE(context->warnings().empty());
}

TEST_F(TriggerTest, ATriggerThatFailsIsAWarningAndTheProtocolGoesOn)
{
  using Names = std::vector<std::string>;
  context->recording = true;
  receivers(
    {"/test/plate/send_trigger", "/test/nobody/send_trigger", "/test/camera/send_trigger",
     "/test/silent/send_trigger"});
  const auto begin = std::chrono::steady_clock::now();
  EXPECT_EQ(run("Triggers"), "ok");
  EXPECT_LT(std::chrono::steady_clock::now() - begin, 5s); /* the one that says nothing: 4 s */
  EXPECT_EQ(pulses, 3); /* one that fails takes it from nobody else */
  auto said = context->warnings();
  std::sort(said.begin(), said.end());
  EXPECT_EQ(
    said, (Names{
            "trigger: none from /test/nobody/send_trigger: there is no such service",
            "trigger: none from /test/plate/send_trigger: no cable",
            "trigger: none from /test/silent/send_trigger: it does not answer"}));
  context->forgetWarnings();
  EXPECT_TRUE(context->warnings().empty());
}

TEST_F(TriggerTest, ATriggerWithoutARecordingOrAReceiverIsSaid)
{
  using Names = std::vector<std::string>;
  EXPECT_EQ(run("Triggers"), "ok");
  EXPECT_EQ(
    context->warnings(), Names{"trigger: nobody gets it: `triggers` of the supervisor is empty"});
  context->forgetWarnings();

  receivers({"/test/camera/send_trigger"});
  EXPECT_EQ(run("Triggers"), "ok");
  EXPECT_EQ(pulses, 1);
  EXPECT_EQ(context->warnings(), Names{"trigger: no trial is recorded: it is sent all the same"});

  context->triggers = {"/test/camera/send_trigger", "no name"};
  EXPECT_THROW(runner->uses("Triggers"), std::exception); /* found before the protocol runs */
}

TEST_F(TreeRunnerTest, ChecksThatTheJointsAreAtAPose)
{
  EXPECT_EQ(run("AtHome"), "AtPose: no positions of the joints");
  const auto joints = node->create_publisher<sensor_msgs::msg::JointState>(
    "/devices/exo/joint_states", rclcpp::SensorDataQoS());
  sensor_msgs::msg::JointState msg;
  msg.name = {"right_knee_sagittal", "left_knee_sagittal"};
  const auto at = [&](double right, double left) {
    msg.position = {right, left};
    return wait([&]() {
      joints->publish(msg);
      double age = 0.0;
      const auto positions = context->devices["exo"]->positions(age);
      return positions.count("left_knee_sagittal") > 0 &&
             positions.at("left_knee_sagittal") == left;
    });
  };
  ASSERT_TRUE(at(0.12, 0.3));
  EXPECT_EQ(run("AtHome"), "AtPose: left_knee_sagittal is at 0.300, not at 0.100 within 0.050");
  ASSERT_TRUE(at(0.12, 0.08));
  EXPECT_EQ(run("AtHome"), "ok");
  /* the driver could not read the left knee for one cycle; then it does not come back */
  const auto lost = [&]() {
    msg.position = {0.12, std::nan("")};
    joints->publish(msg);
    std::this_thread::sleep_for(20ms);
    return run("AtHome");
  };
  ASSERT_TRUE(at(0.12, 0.08));
  EXPECT_EQ(lost(), "ok");
  std::this_thread::sleep_for(400ms);
  EXPECT_EQ(lost(), "AtPose: the position of left_knee_sagittal is not known");
  EXPECT_EQ(run("AtHip"), "AtPose: the device has no joint right_hip_sagittal");
  EXPECT_EQ(runner->uses("AtHome").devices, std::vector<std::string>{}); /* it moves nothing */
  for (const char * wrong : {"NoPose", "TwicePose", "NoTolerance"}) {
    EXPECT_THROW(runner->uses(wrong), std::exception) << wrong;
  }
}

TEST_F(TreeRunnerTest, ABehaviorStartsWithASpeedAndValues)
{
  EXPECT_EQ(run("Slow"), "ok");
  EXPECT_DOUBLE_EQ(last.speed, 0.5);
  EXPECT_EQ(last.inputs, (std::vector<std::string>{"a/b", "level"}));
  EXPECT_EQ(last.values, (std::vector<double>{-1.0, 0.4}));
  EXPECT_EQ(run("Once"), "ok");
  EXPECT_DOUBLE_EQ(last.speed, 0.0); /* its own */
  EXPECT_THROW(runner->uses("NoSpeed"), std::exception);
  EXPECT_THROW(runner->uses("NoInputs"), std::exception);
}

TEST_F(TreeRunnerTest, WaitsForAPoseAndCanBeHalted)
{
  const auto joints = node->create_publisher<sensor_msgs::msg::JointState>(
    "/devices/exo/joint_states", rclcpp::SensorDataQoS());
  sensor_msgs::msg::JointState msg;
  msg.name = {"right_knee_sagittal", "left_knee_sagittal"};
  msg.position = {0.9, 0.1};
  std::atomic<bool> ended{false};
  runner->start("WaitForHome", [&](bool succeeded, const std::string &) { ended = succeeded; });
  for (int i = 0; i < 20; ++i) {
    joints->publish(msg);
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_FALSE(ended);
  EXPECT_EQ(
    run("AtHome").find("AtPose: right_knee_sagittal is at 0.900"), 0U); /* it was replaced */

  runner->start("WaitForHome", [&](bool succeeded, const std::string &) { ended = succeeded; });
  std::this_thread::sleep_for(100ms);
  msg.position = {0.1, 0.1};
  EXPECT_TRUE(wait([&]() {
    joints->publish(msg);
    return ended.load();
  }));

  msg.position = {std::nan(""), 0.1}; /* an encoder that failed is no pose */
  ASSERT_TRUE(wait([&]() {
    joints->publish(msg);
    double age = 0.0;
    return std::isnan(context->devices["exo"]->positions(age).at("right_knee_sagittal"));
  }));
  EXPECT_EQ(run("AtHome"), "AtPose: the position of right_knee_sagittal is not known");
}

TEST_F(TreeRunnerTest, RefusesAMissingLibrary)
{
  EXPECT_THROW(horus_bt::TreeRunner(context, {"no_such_leaves"}, {file.string()}), std::exception);
}

TEST_F(TreeRunnerTest, FailsWithoutAServer)
{
  server.reset();
  EXPECT_TRUE(wait([this]() { return !context->devices["exo"]->ready(); }));
  EXPECT_EQ(run("Once"), "home: there is no generator server");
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
