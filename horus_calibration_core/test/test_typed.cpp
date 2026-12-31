/**
 * @file test_typed.cpp
 * @brief The calibration of typed values: the settings name the values, typed values become the result, a result
 *        is used only after it was loaded and only when it has every field, and nothing is collected.
 */

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "horus_calibration_core/plugins/typed.hpp"

using horus_calibration_core::Typed;

/** @brief A node with the settings of one calibration of typed values, `stimulation`. */
class TypedTest : public ::testing::Test
{
protected:
  /** @brief Start ROS. */
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  /** @brief End ROS. */
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  /** @brief Make the calibration with its settings. */
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("stimulation.fields", std::vector<std::string>{"threshold", "maximum"})});
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("calibration", options);
    typed_.configure(node_, "stimulation");
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_; /**< hosts it */
  Typed typed_;                                     /**< under test */
};

TEST_F(TypedTest, TheSettingsNameTheValues)
{
  EXPECT_EQ(typed_.fields(), (std::vector<std::string>{"threshold", "maximum"}));
}

TEST_F(TypedTest, TypedValuesBecomeTheResultAndAreUsedOnlyOnceLoaded)
{
  const auto result = typed_.type("right_biceps_brachii", {0.00012, 0.00028});
  ASSERT_TRUE(result.ok) << result.summary;
  EXPECT_DOUBLE_EQ(result.data["threshold"].as<double>(), 0.00012);
  EXPECT_DOUBLE_EQ(result.data["maximum"].as<double>(), 0.00028);
  EXPECT_EQ(result.summary, "threshold 0.00012, maximum 0.00028");

  double sample = 0.0002;
  EXPECT_TRUE(typed_.typed("right_biceps_brachii").empty()); /* not loaded yet */
  EXPECT_FALSE(typed_.apply("right_biceps_brachii", sample));
  ASSERT_TRUE(typed_.load("right_biceps_brachii", result.data));
  EXPECT_EQ(typed_.typed("right_biceps_brachii"), (std::vector<double>{0.00012, 0.00028}));
  EXPECT_TRUE(typed_.apply("right_biceps_brachii", sample));
  EXPECT_DOUBLE_EQ(sample, 0.0002);                           /* it corrects nothing */
  EXPECT_TRUE(typed_.typed("right_triceps_brachii").empty()); /* every unit has its own */
}

TEST_F(TypedTest, AResultWithoutEveryFieldIsNotUsed)
{
  YAML::Node missing;
  missing["threshold"] = 0.0001;
  EXPECT_FALSE(typed_.load("right_biceps_brachii", missing));
  YAML::Node words;
  words["threshold"] = "low";
  words["maximum"] = 0.0003;
  EXPECT_FALSE(typed_.load("right_biceps_brachii", words));
  EXPECT_FALSE(typed_.load("right_biceps_brachii", YAML::Node(0.0001)));
  EXPECT_TRUE(typed_.typed("right_biceps_brachii").empty());
}

TEST_F(TypedTest, NothingIsCollected)
{
  typed_.begin("right_biceps_brachii");
  typed_.add("right_biceps_brachii", 0.0002);
  EXPECT_FALSE(typed_.finish("right_biceps_brachii").ok);
  EXPECT_FALSE(typed_.type("right_biceps_brachii", {0.0001}).ok); /* one value for two fields */
}
