/**
 * @file test_controller_settings.cpp
 * @brief The numbers that a controller must hold: they count only when it answered, and only as long as it has them.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "horus_common/executor.hpp"
#include "horus_device_calibration/controller_settings.hpp"

using horus_device_calibration::ControllerSettings;
using Missing = std::map<ControllerSettings::Unit, std::string>; /**< why results are not held */

constexpr double kNone = std::numeric_limits<double>::quiet_NaN(); /**< no limit */
const ControllerSettings::Unit kKnee{"range", "knee"};             /**< a result with two numbers */
const ControllerSettings::Unit kAnkle{"range", "ankle"};           /**< another one */
const ControllerSettings::Number kKneeMax{"knee/position", "max"}; /**< of the first */
const ControllerSettings::Number kKneeMin{"knee/position", "min"}; /**< of the first */
const ControllerSettings::Number kAnkleMax{"ankle/position", "max"}; /**< of the second */
const std::string kKneeMaxName{"knee/position.max"};                 /**< the setting of kKneeMax */
const std::string kKneeMinName{"knee/position.min"};                 /**< the setting of kKneeMin */
const std::string kAnkleMaxName{"ankle/position.max"}; /**< the setting of kAnkleMax */

/** @brief A controller that takes no number above two, and who writes to it. */
class ControllerSettingsTest : public ::testing::Test
{
protected:
  /** @brief Start ROS. */
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  /** @brief End ROS. */
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  /** @brief Make who writes. The controller is not there yet. */
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("calibration");
    executor_.add_node(node_->get_node_base_interface());
    settings_ = std::make_unique<ControllerSettings>(
      *node_, "controller", 2.0,
      ControllerSettings::Rules{
        [](const ControllerSettings::Number & number) {
          return number.first + "." + number.second;
        },
        [this](const ControllerSettings::Number &, const ControllerSettings::Unit & unit) {
          return unit == kAnkle ? objection_ : "";
        },
        [this]() { ++changed_; }});
  }

  /** @brief Take everything down. */
  void TearDown() override
  {
    if (controller_) {
      executor_.remove_node(controller_);
    }
    settings_.reset();
    executor_.remove_node(node_->get_node_base_interface());
  }

  /** @brief Start the controller, with no limits. */
  void startController()
  {
    controller_ = std::make_shared<rclcpp::Node>("controller");
    for (const auto & name : {kKneeMaxName, kKneeMinName, kAnkleMaxName}) {
      controller_->declare_parameter(name, 9.0);
    }
    judge_ = controller_->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        requests_.push_back(parameters.size());
        for (const auto & one : parameters) {
          if (one.as_double() > 2.0) {
            result.successful = false;
            result.reason = "at most two";
          }
        }
        return result;
      });
    executor_.add_node(controller_);
    const auto names = {"set_parameters_atomically", "get_parameters"};
    for (const auto * name : names) {
      ASSERT_TRUE(wait([this, name]() {
        return node_->get_node_graph_interface()->count_services(
                 std::string("/controller/") + name) > 0;
      }));
    }
    ASSERT_TRUE(run([this]() { return settings_->missing() == Missing{}; }, false));
  }

  /**
   * @brief Run the nodes until something happened.
   * @param condition  What is waited for.
   * @param longest    How long.
   * @return Whether it happened.
   */
  bool wait(
    const std::function<bool()> & condition,
    std::chrono::milliseconds longest = std::chrono::milliseconds(3000))
  {
    const auto end = std::chrono::steady_clock::now() + longest;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(std::chrono::milliseconds(5));
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  /**
   * @brief As wait(), with a step every 50 ms.
   * @param condition  What is waited for.
   * @param must       Whether it must happen; else it only gives it a moment.
   * @return Whether it happened, or did not have to.
   */
  bool run(const std::function<bool()> & condition, bool must = true)
  {
    for (int i = 0; i < (must ? 80 : 4); ++i) {
      settings_->step();
      if (wait(condition, std::chrono::milliseconds(50)) && must) {
        return true;
      }
    }
    return !must;
  }

  /**
   * @brief What the controller has.
   * @param name  Of the setting.
   * @return Its value.
   */
  double held(const std::string & name) const
  {
    return controller_->get_parameter(name).as_double();
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_; /**< who writes */
  std::shared_ptr<rclcpp::Node> controller_;              /**< who holds the numbers */
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr judge_; /**< takes or refuses */
  std::vector<std::size_t> requests_; /**< how many numbers each request had */
  std::string objection_;             /**< why the ankle must not be written */
  int changed_{0};                    /**< how often the writer said that something changed */
  std::unique_ptr<ControllerSettings> settings_; /**< what is tested */
  horus_common::Executor executor_;              /**< runs both nodes */
};

TEST_F(ControllerSettingsTest, ANumberCountsWhenTheControllerAnswered)
{
  startController();
  settings_->want(kKneeMax, 1.5, kKnee);
  settings_->want(kKneeMin, 0.5, kKnee);
  settings_->want(kAnkleMax, kNone, kAnkle);
  settings_->write();
  EXPECT_EQ(settings_->missing(), (Missing{{kKnee, ""}, {kAnkle, ""}})); /* awaited: no reason */
  EXPECT_NE(settings_->problem("the limit of"), "");
  /* one write() is enough for all of them */
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));
  EXPECT_EQ(settings_->problem("the limit of"), "");
  EXPECT_EQ(held(kKneeMaxName), 1.5);
  EXPECT_EQ(held(kKneeMinName), 0.5);
  EXPECT_TRUE(std::isnan(held(kAnkleMaxName)));
  /* both numbers of one value in one request, the other value in its own */
  EXPECT_EQ(requests_, (std::vector<std::size_t>{1, 2}));
  EXPECT_EQ(changed_, 2);
}

TEST_F(ControllerSettingsTest, ARefusedNumberSaysWhyAndDoesNotHoldBackTheOthers)
{
  startController();
  settings_->want(kKneeMax, 1.0, kKnee);
  settings_->want(kAnkleMax, 3.0, kAnkle); /* the first in the order */
  settings_->write();
  const Missing refused{{kAnkle, "controller does not take it: at most two"}};
  ASSERT_TRUE(wait([this, &refused]() { return settings_->missing() == refused; }));
  EXPECT_EQ(
    settings_->problem("the limit of"),
    "the limit of ankle/position is not applied: controller does not take it: at most two");
  EXPECT_EQ(held(kKneeMaxName), 1.0);

  /* the reason stays while it is tried again */
  const auto before = requests_.size();
  ASSERT_TRUE(run([this, before]() { return requests_.size() > before + 2; }));
  EXPECT_EQ(settings_->missing(), refused);

  settings_->want(kAnkleMax, 2.0, kAnkle);
  settings_->write();
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));
  EXPECT_EQ(held(kAnkleMaxName), 2.0);
}

TEST_F(ControllerSettingsTest, ANumberThatTheControllerLostIsWrittenAgain)
{
  startController();
  settings_->want(kKneeMax, 1.5, kKnee);
  settings_->want(kKneeMin, 0.5, kKnee);
  settings_->write();
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));

  controller_->set_parameter({kKneeMaxName, 0.1}); /* as one that started again */
  bool lost = false;
  ASSERT_TRUE(run([this, &lost]() {
    const auto missing = settings_->missing();
    lost = lost || (missing.count(kKnee) > 0 && missing.at(kKnee) == "controller lost it");
    return lost && missing.empty();
  }));
  EXPECT_EQ(held(kKneeMaxName), 1.5);
}

TEST_F(ControllerSettingsTest, AControllerThatIsNotThereHasNothing)
{
  settings_->want(kKneeMax, 1.5, kKnee);
  settings_->write();
  EXPECT_EQ(settings_->missing(), (Missing{{kKnee, ""}}));
  settings_->step();
  EXPECT_EQ(settings_->missing(), (Missing{{kKnee, "controller is not there"}}));
  startController();
  ASSERT_TRUE(run([this]() { return settings_->missing().empty(); }));
  EXPECT_EQ(held(kKneeMaxName), 1.5);

  executor_.remove_node(controller_);
  controller_.reset();
  ASSERT_TRUE(
    run([this]() { return settings_->missing() == Missing{{kKnee, "controller is not there"}}; }));
}

TEST_F(ControllerSettingsTest, AControllerThatDoesNotAnswerHasNothing)
{
  startController();
  settings_->want(kKneeMax, 1.5, kKnee);
  settings_->write();
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));

  executor_.remove_node(controller_); /* it is there, and hangs */
  ASSERT_TRUE(run(
    [this]() { return settings_->missing() == Missing{{kKnee, "controller does not answer"}}; }));
  executor_.add_node(controller_);
  ASSERT_TRUE(run([this]() { return settings_->missing().empty(); }));
}

TEST_F(ControllerSettingsTest, WhatIsNotKnownYetStaysInTheController)
{
  startController();
  settings_->wantLater(kKneeMax, kKnee, "the subject is not known yet");
  EXPECT_TRUE(settings_->wants(kKneeMax));
  EXPECT_FALSE(settings_->wants(kKneeMin));
  run([]() { return false; }, false);
  EXPECT_EQ(settings_->missing(), (Missing{{kKnee, "the subject is not known yet"}}));
  EXPECT_EQ(held(kKneeMaxName), 9.0);
  EXPECT_TRUE(requests_.empty());

  settings_->want(kKneeMax, kNone, kKnee);
  ASSERT_TRUE(run([this]() { return settings_->missing().empty(); }));
  EXPECT_TRUE(std::isnan(held(kKneeMaxName)));
}

TEST_F(ControllerSettingsTest, WhatMustNotBeWrittenWaitsWithTheReason)
{
  startController();
  objection_ = "a protocol runs";
  settings_->want(kAnkleMax, 1.0, kAnkle);
  settings_->want(kKneeMax, 1.0, kKnee);
  settings_->write();
  ASSERT_TRUE(
    wait([this]() { return settings_->missing() == Missing{{kAnkle, "a protocol runs"}}; }));
  EXPECT_EQ(held(kKneeMaxName), 1.0); /* the other value is written */
  EXPECT_EQ(held(kAnkleMaxName), 9.0);
  objection_.clear();
  ASSERT_TRUE(run([this]() { return settings_->missing().empty(); }));
  EXPECT_EQ(held(kAnkleMaxName), 1.0);
}

TEST_F(ControllerSettingsTest, WithoutAResultItsNumbersAreZero)
{
  startController();
  settings_->want(kKneeMax, 1.0, kKnee);
  settings_->want(kAnkleMax, 1.0, kAnkle);
  settings_->write();
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));
  settings_->wantZero(kKnee);
  settings_->write();
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));
  EXPECT_EQ(held(kKneeMaxName), 0.0);
  EXPECT_EQ(held(kAnkleMaxName), 1.0);
}

TEST_F(ControllerSettingsTest, WhatWasHeldIsNotKnownAfterItIsLostFromSight)
{
  startController();
  settings_->want(kKneeMax, 1.0, kKnee);
  settings_->write();
  ASSERT_TRUE(wait([this]() { return settings_->missing().empty(); }));
  settings_->lose("the node is not active");
  EXPECT_EQ(settings_->missing(), (Missing{{kKnee, "the node is not active"}}));
  const auto before = requests_.size();
  ASSERT_TRUE(run([this]() { return settings_->missing().empty(); }));
  EXPECT_EQ(requests_.size(), before); /* read back, and still there: not written again */
}
