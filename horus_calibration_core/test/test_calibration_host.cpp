/**
 * @file test_calibration_host.cpp
 * @brief The host of the calibrations: when a calibration is done, what it says of a limit, and what it saves.
 */

#include <gtest/gtest.h>
#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "horus_calibration_core/calibration_host.hpp"
#include "horus_common/executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosbag2_cpp/reader.hpp"

using horus_calibration_core::CalibrationHostBase;
using Calibrate = horus_msgs::action::Calibrate;            /**< the action */
using Handle = rclcpp_action::ClientGoalHandle<Calibrate>;  /**< a goal */
using CalibrationState = horus_msgs::msg::CalibrationState; /**< what the host says */
using SessionState = horus_msgs::msg::SessionState;         /**< says the subject */
using Change = CalibrationHostBase::Change;                 /**< of a result */

/** @brief A calibration whose result is always one number. */
class One : public horus_calibration_core::CalibrationBase
{
public:
  /** @brief It has no settings. */
  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr &, const std::string &) override
  {
  }

  /** @brief It keeps no samples. */
  void begin(const std::string &) override {}

  /**
   * @brief Give the result.
   * @return One.
   */
  horus_calibration_core::Result finish(const std::string &) override
  {
    YAML::Node data;
    data["offset"] = 1.0;
    return {true, data, "one"};
  }

  /**
   * @brief Take a result.
   * @return True.
   */
  bool load(const std::string &, const YAML::Node &) override { return true; }
};

/** @brief A host of that calibration. */
class TestHost : public CalibrationHostBase
{
public:
  using CalibrationHostBase::CalibrationHostBase;

  /**
   * @brief Note a sample of a unit.
   * @param unit  Its name.
   */
  void sample(const std::string & unit) { collects(unit); }

private:
  /** @brief Nothing to drop. */
  void clear() override {}

  /**
   * @brief Make the calibration.
   * @return It.
   */
  std::shared_ptr<horus_calibration_core::CalibrationBase> create(const std::string &) override
  {
    return std::make_shared<One>();
  }
};

/** @brief A node with a host of two units, a session with a subject, and somebody who calibrates. */
class CalibrationHostTest : public ::testing::Test
{
protected:
  /** @brief Start ROS. */
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  /** @brief End ROS. */
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  /** @brief Make the node active, with a subject. */
  void SetUp() override
  {
    root_ = std::filesystem::temp_directory_path() /
            ("horus_host_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::remove_all(root_);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "sensor", rclcpp::NodeOptions().parameter_overrides(
                  {{"calibrations", std::vector<std::string>{"zero"}},
                   {"zero.type", "One"},
                   {"zero.duration", 0.5},
                   {"data_root", root_.string()}}));
    host_ = std::make_unique<TestHost>(node_);
    host_->listen([this](const std::vector<Change> & changes) {
      changes_.push_back(changes);
      std::map<CalibrationHostBase::Unit, std::string> units;
      for (const auto & change : changes) {
        units[change.unit] = ""; /* asked of the controller, which did not answer yet */
      }
      if (controller_) {
        host_->unapplied(units);
      }
    });
    host_->configure();
    node_->configure();
    node_->activate();

    user_ = std::make_shared<rclcpp::Node>("user");
    session_ = user_->create_publisher<SessionState>(
      "/horus/session/state", rclcpp::QoS(1).transient_local());
    state_sub_ = user_->create_subscription<CalibrationState>(
      "/horus/calibrations", rclcpp::QoS(10).transient_local(),
      [this](const CalibrationState & msg) { state_ = msg; });
    finish_ = user_->create_client<std_srvs::srv::Trigger>("/sensor/finish");
    client_ = rclcpp_action::create_client<Calibrate>(user_, "/sensor/calibrate");
    executor_.add_node(node_->get_node_base_interface());
    executor_.add_node(user_);
    SessionState session;
    session.subject = "S01";
    session_->publish(session);
    ASSERT_TRUE(
      wait([this]() { return state_.subject == "S01" && client_->action_server_is_ready(); }));
  }

  /** @brief Take everything down, and remove the files. */
  void TearDown() override
  {
    executor_.remove_node(user_);
    executor_.remove_node(node_->get_node_base_interface());
    host_.reset();
    std::filesystem::remove_all(root_);
  }

  /**
   * @brief Run the nodes, with a sensor that sends, until something happened.
   * @param condition  What is waited for.
   * @param longest    How long.
   * @return Whether it happened.
   */
  bool wait(
    const std::function<bool()> & condition,
    std::chrono::milliseconds longest = std::chrono::milliseconds(5000))
  {
    const auto end = std::chrono::steady_clock::now() + longest;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(10));
      if (condition()) {
        return true;
      }
      for (const auto * unit : {"knee", "ankle"}) {
        host_->sample(unit);
      }
      host_->raw("/sensor/data", message_);
      ++sent_;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  /**
   * @brief Ask for the calibration of every unit.
   * @return The goal.
   */
  Handle::SharedPtr calibrate()
  {
    Calibrate::Goal goal;
    goal.calibration = "zero";
    auto future = client_->async_send_goal(goal);
    wait([&future]() {
      return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    });
    const auto handle = future.get();
    if (handle) {
      ended_ = client_->async_get_result(handle);
    }
    return handle;
  }

  /**
   * @brief Whether the calibration ended.
   * @return True with its answer.
   */
  bool ended() const
  {
    return ended_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }

  /**
   * @brief What the host says of a unit.
   * @param unit  Its name.
   * @return Its line of the state.
   */
  horus_msgs::msg::Calibration said(const std::string & unit) const
  {
    for (const auto & one : state_.calibrations) {
      if (one.unit == unit) {
        return one;
      }
    }
    return horus_msgs::msg::Calibration();
  }

  /**
   * @brief The files of the subject.
   * @param extension  Of the files that count.
   * @return Their paths, sorted.
   */
  std::vector<std::filesystem::path> files(const std::string & extension) const
  {
    std::vector<std::filesystem::path> found;
    if (std::filesystem::exists(root_)) {
      for (const auto & entry : std::filesystem::recursive_directory_iterator(root_)) {
        if (
          entry.is_regular_file() && (extension.empty() || entry.path().extension() == extension)) {
          found.push_back(entry.path());
        }
      }
    }
    std::sort(found.begin(), found.end());
    return found;
  }

  std::filesystem::path root_;                            /**< the data folder */
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_; /**< with the host */
  std::unique_ptr<TestHost> host_;                        /**< what is tested */
  bool controller_{false};                                /**< the results go to a controller */
  std::vector<std::vector<Change>> changes_;              /**< what the listener was told */
  SessionState message_;                                  /**< of the sensor: any type will do */
  int sent_{0};                                           /**< how often it was sent */
  std::shared_ptr<rclcpp::Node> user_;                    /**< who calibrates */
  rclcpp::Publisher<SessionState>::SharedPtr session_;    /**< the subject */
  rclcpp::Subscription<CalibrationState>::SharedPtr state_sub_; /**< hears the host */
  CalibrationState state_;                                      /**< what it said last */
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr finish_;    /**< the operator says done */
  rclcpp_action::Client<Calibrate>::SharedPtr client_;          /**< asks */
  std::shared_future<Handle::WrappedResult> ended_;             /**< the answer */
  horus_common::Executor executor_;                             /**< runs both nodes */
};

TEST_F(CalibrationHostTest, ItIsDoneOnlyWhenEveryResultIsApplied)
{
  host_->unit("knee");
  host_->unit("ankle");
  controller_ = true;
  changes_.clear();
  const auto handle = calibrate();
  ASSERT_TRUE(handle);
  ASSERT_TRUE(wait([this]() { return !changes_.empty(); }));
  /* told once, with both units */
  ASSERT_EQ(changes_.size(), 1U);
  ASSERT_EQ(changes_.front().size(), 2U);
  EXPECT_EQ(changes_.front()[0].result["offset"].as<double>(), 1.0);

  /* the controller did not answer: not done, and no other calibration and no older result meanwhile */
  EXPECT_FALSE(wait([this]() { return ended(); }, std::chrono::milliseconds(300)));
  EXPECT_FALSE(said("knee").calibrated);
  const auto first = ended_;
  EXPECT_FALSE(calibrate());
  client_->async_cancel_goal(handle);          /* too late: its result is in use */
  host_->unapplied({{{"zero", "ankle"}, ""}}); /* it has one of them */
  EXPECT_FALSE(wait([this]() { return ended(); }, std::chrono::milliseconds(200)));
  EXPECT_TRUE(said("knee").calibrated);

  host_->unapplied({});
  ASSERT_TRUE(wait([this]() { return ended(); }));
  EXPECT_EQ(first.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(first.get().result->files.size(), 2U);
  ASSERT_TRUE(wait([this]() { return said("ankle").calibrated; }));
}

TEST_F(CalibrationHostTest, WhoSaysDoneHearsThatItCollectsNoMoreAndTheActionSaysWhenItIsApplied)
{
  host_->unit("knee");
  controller_ = true;
  ASSERT_TRUE(calibrate());
  ASSERT_TRUE(finish_->wait_for_service(std::chrono::seconds(5)));
  wait([]() { return false; }, std::chrono::milliseconds(200)); /* enough is collected */
  auto done = finish_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(wait(
    [&done]() { return done.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
  const auto response = done.get();
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->message, "calibration 'zero' collects no more: its action says how it ended");
  EXPECT_FALSE(ended()); /* the controller did not answer yet */
  host_->unapplied({});
  ASSERT_TRUE(wait([this]() { return ended(); }));
  EXPECT_EQ(ended_.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(CalibrationHostTest, AResultThatIsNotTakenFailsWithTheReasonAndStaysInUse)
{
  host_->unit("knee");
  host_->unit("ankle");
  controller_ = true;
  ASSERT_TRUE(calibrate());
  ASSERT_TRUE(wait([this]() { return files(".yaml").size() == 2U; }));
  host_->unapplied({{{"zero", "knee"}, "the controller does not take it: too much"}});
  ASSERT_TRUE(wait([this]() { return ended(); }));
  EXPECT_EQ(ended_.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(ended_.get().result->message, "knee: the controller does not take it: too much");
  EXPECT_EQ(ended_.get().result->files.size(), 2U); /* saved all the same */
  ASSERT_TRUE(wait([this]() { return said("ankle").calibrated; }));
  EXPECT_FALSE(said("knee").calibrated);
  EXPECT_FALSE(said("knee").file.empty());
}

TEST_F(CalibrationHostTest, ALimitSaysWhetherItIsAppliedAlsoWithoutAResult)
{
  host_->limits("zero");
  host_->unapplied({{{"zero", "knee"}, "the subject is not known yet"}});
  host_->unit("knee");
  ASSERT_TRUE(wait([this]() { return said("knee").limits; }));
  EXPECT_FALSE(said("knee").applied);
  EXPECT_FALSE(said("knee").calibrated);

  host_->unapplied({}); /* the controller has none */
  ASSERT_TRUE(wait([this]() { return said("knee").applied; }));
  EXPECT_FALSE(said("knee").calibrated);

  ASSERT_TRUE(calibrate());
  ASSERT_TRUE(wait([this]() { return ended(); }));
  ASSERT_TRUE(wait([this]() { return said("knee").calibrated; }));
  host_->unapplied({{{"zero", "knee"}, "the controller lost it"}});
  ASSERT_TRUE(wait([this]() { return !said("knee").applied; }));
  EXPECT_TRUE(said("knee").calibrated); /* the subject has a limit, and it is not kept */
}

TEST_F(CalibrationHostTest, ASavedLimitThatCannotBeUsedIsNotOneThatWasNeverMeasured)
{
  host_->limits("zero");
  host_->unit("knee");
  ASSERT_TRUE(calibrate());
  ASSERT_TRUE(wait([this]() { return ended(); }));
  ASSERT_TRUE(wait([this]() { return said("knee").calibrated; }));
  EXPECT_EQ(host_->lostLimits(), "");

  const auto select = [this](const std::string & subject) {
    SessionState session;
    session.subject = subject;
    session_->publish(session);
    return wait([this, &subject]() { return state_.subject == subject; });
  };
  ASSERT_TRUE(select("S02"));
  EXPECT_TRUE(said("knee").applied);                        /* this one has none */
  std::filesystem::resize_file(files(".yaml").front(), 40); /* it was cut */
  std::filesystem::create_directories(
    root_ / "subjects" / "S01" / "calibrations" / "sensor" / "swing" / "knee");
  std::ofstream(
    root_ / "subjects" / "S01" / "calibrations" / "sensor" / "swing" / "knee" / "2026.yaml")
    << "{node: /sensor, calibration: swing, unit: knee, plugin: P, time: now, limits: true, "
       "result: 1}";
  ASSERT_TRUE(select("S01"));
  EXPECT_TRUE(said("knee").limits);
  EXPECT_FALSE(said("knee").applied);
  EXPECT_FALSE(said("knee").calibrated);
  const auto lost = host_->lostLimits();
  EXPECT_NE(lost.find("the saved limit knee (zero) cannot be used: "), std::string::npos) << lost;
  EXPECT_NE(
    lost.find("S01 has a saved limit that this setup does not use: swing"), std::string::npos)
    << lost;

  ASSERT_TRUE(calibrate()); /* measured again: all is well */
  ASSERT_TRUE(wait([this]() { return ended(); }));
  ASSERT_TRUE(wait([this]() { return said("knee").applied; }));
  EXPECT_TRUE(said("knee").calibrated);
}

TEST_F(CalibrationHostTest, ACalibrationThatIsNoLimitAlwaysCountsAsApplied)
{
  host_->unit("knee");
  host_->unapplied({{{"zero", "knee"}, "the controller lost it"}});
  ASSERT_TRUE(wait([this]() { return said("knee").unit == "knee"; }));
  EXPECT_FALSE(said("knee").limits);
  EXPECT_TRUE(said("knee").applied);
}

TEST_F(CalibrationHostTest, ACancelledCalibrationSavesNothingAlsoWhenItIsDoneAtTheSameMoment)
{
  host_->unit("knee");
  const auto handle = calibrate();
  ASSERT_TRUE(handle);
  ASSERT_TRUE(finish_->wait_for_service(std::chrono::seconds(5)));
  /* enough is collected; both arrive before the next step of the host */
  wait([]() { return false; }, std::chrono::milliseconds(200));
  auto cancelled = client_->async_cancel_goal(handle);
  auto done = finish_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(wait([this]() { return ended(); }));
  EXPECT_EQ(ended_.get().code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_TRUE(wait(
    [&done]() { return done.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }));
  EXPECT_FALSE(done.get()->success);
  EXPECT_TRUE(files("").empty());
  EXPECT_FALSE(said("knee").calibrated);
}

TEST_F(CalibrationHostTest, TheRawMessagesOfTheCollectionAreNextToEachResult)
{
  host_->unit("knee");
  host_->unit("ankle");
  wait([]() { return false; }, std::chrono::milliseconds(200)); /* it hears data before */
  const int before = sent_;
  ASSERT_TRUE(calibrate());
  ASSERT_TRUE(wait([this]() { return ended(); }));
  const int during = sent_ - before;
  wait([]() { return false; }, std::chrono::milliseconds(200)); /* and after */

  const auto results = files(".yaml");
  const auto raw = files(".mcap");
  ASSERT_EQ(results.size(), 2U);
  ASSERT_EQ(raw.size(), 2U);
  EXPECT_EQ(files("").size(), 4U); /* and nothing else */
  for (std::size_t i = 0; i < raw.size(); ++i) {
    EXPECT_EQ(std::filesystem::path(raw[i]).replace_extension(".yaml"), results[i]);
    rosbag2_cpp::Reader reader;
    reader.open(raw[i].string());
    int count = 0;
    while (reader.has_next()) {
      EXPECT_EQ(reader.read_next()->topic_name, "/sensor/data");
      ++count;
    }
    EXPECT_GT(count, 10);
    EXPECT_LE(count, during);
  }
}

TEST_F(CalibrationHostTest, RawMessagesThatCannotBeWrittenAreAWarningAndTheResultCounts)
{
  host_->unit("knee");
  message_.problem = std::string(10000, 'x');
  /* As a full disk for the large file, and not for the small one. */
  const auto before = std::signal(SIGXFSZ, SIG_IGN);
  rlimit limit{};
  getrlimit(RLIMIT_FSIZE, &limit);
  const rlimit full{100000, limit.rlim_max};
  setrlimit(RLIMIT_FSIZE, &full);
  calibrate();
  wait([this]() { return ended(); });
  setrlimit(RLIMIT_FSIZE, &limit); /* before anything is printed */
  std::signal(SIGXFSZ, before);

  ASSERT_TRUE(ended());
  EXPECT_EQ(ended_.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NE(ended_.get().result->summary.find("the raw data is not saved"), std::string::npos);
  EXPECT_EQ(files(".yaml").size(), 1U);
  EXPECT_EQ(files("").size(), 1U); /* nothing of the other */
  ASSERT_TRUE(wait([this]() { return said("knee").calibrated; }));
}

TEST_F(CalibrationHostTest, WithoutASubjectNothingIsSaved)
{
  session_->publish(SessionState());
  ASSERT_TRUE(wait([this]() { return state_.subject.empty(); }));
  host_->unit("knee");
  ASSERT_TRUE(calibrate());
  ASSERT_TRUE(wait([this]() { return ended(); }));
  EXPECT_EQ(ended_.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(files("").empty());
}
