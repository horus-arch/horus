/**
 * @file test_subject_limit.cpp
 * @brief The limits of the subject: only the calibration of the device sets them, and never so that no range is
 *        left.
 */

#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "horus_control/safety_controller/safety_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace
{

using Names = std::vector<std::string>; /**< of parameters */

/** A device with one joint and one channel. */
const char kRobot[] = R"(<robot name="device">
  <link name="upper"/>
  <link name="lower"/>
  <joint name="right_knee_sagittal" type="revolute">
    <parent link="upper"/>
    <child link="lower"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="5.0" velocity="2.0" effort="50.0"/>
  </joint>
  <ros2_control name="device" type="system">
    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="right_knee_sagittal">
      <command_interface name="position"/>
      <state_interface name="position"/>
    </joint>
    <gpio name="right_biceps_brachii">
      <command_interface name="current"/>
    </gpio>
  </ros2_control>
</robot>)";

const char kKnee[] = "right_knee_sagittal/position.subject_max"; /**< keeps its value on a stop */
const char kKneeLeast[] = "right_knee_sagittal/position.subject_min"; /**< the same, the least */
const char kChannel[] = "right_biceps_brachii/current.subject_max";   /**< becomes zero on a stop */
const char kChannelLeast[] = "right_biceps_brachii/current.subject_min"; /**< the same, the least */

/**
 * @brief Start a safety controller as the controller manager does.
 * @param more  Settings next to those of its commands.
 * @return The controller, initialised.
 */
std::unique_ptr<horus_control::SafetyController> start(const std::vector<rclcpp::Parameter> & more)
{
  std::vector<rclcpp::Parameter> given{
    rclcpp::Parameter(
      "commands",
      std::vector<std::string>{"right_knee_sagittal/position", "right_biceps_brachii/current"}),
    rclcpp::Parameter("right_knee_sagittal/position.on_stop", "keep"),
    rclcpp::Parameter("right_knee_sagittal/position.min", -2.0),
    rclcpp::Parameter("right_biceps_brachii/current.on_stop", 0.0),
    rclcpp::Parameter("right_biceps_brachii/current.min", -0.05),
    rclcpp::Parameter("right_biceps_brachii/current.max", 0.1)};
  given.insert(given.end(), more.begin(), more.end());
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "safety_controller";
  params.robot_description = kRobot;
  params.update_rate = 500;
  params.controller_manager_update_rate = 500;
  params.node_options = rclcpp::NodeOptions().parameter_overrides(given);
  auto controller = std::make_unique<horus_control::SafetyController>();
  EXPECT_EQ(controller->init(params), controller_interface::return_type::OK);
  return controller;
}

/**
 * @brief Set a limit of the subject.
 * @param controller  The controller.
 * @param name        The setting.
 * @param value       The limit.
 * @return Whether it was taken.
 */
bool set(horus_control::SafetyController & controller, const std::string & name, double value)
{
  return controller.get_node()->set_parameter(rclcpp::Parameter(name, value)).successful;
}

/**
 * @brief Set both limits of the subject at once, as the calibration of the device does.
 * @param controller  The controller.
 * @param least       The least that the subject takes.
 * @param most        The most.
 * @return Whether they were taken.
 */
bool range(horus_control::SafetyController & controller, double least, double most)
{
  return controller.get_node()
    ->set_parameters_atomically(
      {rclcpp::Parameter(kKneeLeast, least), rclcpp::Parameter(kKnee, most)})
    .successful;
}

}  // namespace

TEST(SubjectLimit, ItIsNoSetting)
{
  EXPECT_EQ(start({})->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    start({rclcpp::Parameter(kChannel, 0.05)})->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(
    start({rclcpp::Parameter(kKneeLeast, 0.5)})->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST(SubjectLimit, ItLeavesARange)
{
  auto controller = start({});
  EXPECT_TRUE(set(*controller, kKnee, 1.0));
  EXPECT_TRUE(set(*controller, kKnee, -2.0));  /* the lowest value is still in the range */
  EXPECT_FALSE(set(*controller, kKnee, -2.1)); /* below it: nothing would be left */
  EXPECT_TRUE(set(*controller, kChannel, 0.0));
  EXPECT_FALSE(set(*controller, kChannel, -0.01)); /* a stop must still be zero */
  EXPECT_FALSE(set(*controller, kChannel, std::numeric_limits<double>::infinity()));
  EXPECT_TRUE(set(*controller, kChannel, std::numeric_limits<double>::quiet_NaN())); /* none */
  EXPECT_TRUE(set(*controller, kChannelLeast, 0.0));
  EXPECT_FALSE(set(*controller, kChannelLeast, 0.01)); /* a stop must still be zero */
  EXPECT_FALSE(
    set(*controller, kChannel, 0.2)); /* more than the channel gives, 0.1: a wrong unit? */
}

TEST(SubjectLimit, ItLeavesTheNumbersOfTheSettings)
{
  auto controller = start(
    {rclcpp::Parameter("right_biceps_brachii/current.on_stop", 0.02),
     rclcpp::Parameter("right_biceps_brachii/current.on_idle", 0.03)});
  EXPECT_FALSE(set(*controller, kChannel, 0.025)); /* between the behaviors it gets more */
  EXPECT_TRUE(set(*controller, kChannel, 0.03));
  EXPECT_FALSE(set(*controller, kChannelLeast, 0.025)); /* after a stop it gets less */
  EXPECT_TRUE(set(*controller, kChannelLeast, 0.02));
}

TEST(SubjectLimit, ItIsInTheRangeOfTheDescription)
{
  /* the settings give the knee no highest position, the description does: 5 rad */
  auto controller = start({});
  EXPECT_TRUE(set(*controller, kKneeLeast, 5.0));
  EXPECT_FALSE(set(*controller, kKneeLeast, 5.1)); /* it would drive the joint to its end */
  EXPECT_FALSE(set(*controller, kKnee, 6.0));
}

TEST(SubjectLimit, TheLeastIsNotAboveTheMost)
{
  const double none = std::numeric_limits<double>::quiet_NaN();
  auto controller = start({});
  EXPECT_TRUE(set(*controller, kKneeLeast, 0.5)); /* no most yet */
  EXPECT_FALSE(set(*controller, kKnee, 0.4));
  EXPECT_TRUE(set(*controller, kKnee, 0.5));
  EXPECT_FALSE(set(*controller, kKneeLeast, 0.6));
  EXPECT_FALSE(set(*controller, kKneeLeast, std::numeric_limits<double>::infinity()));
  /* a new range that does not overlap the old one is taken when both come at once, and refused when it is wrong */
  EXPECT_TRUE(range(*controller, 1.0, 1.2));
  EXPECT_FALSE(range(*controller, 0.3, 0.2));
  EXPECT_TRUE(range(*controller, 0.1, 0.2));
  EXPECT_TRUE(range(*controller, none, none));
  EXPECT_TRUE(set(*controller, kKneeLeast, 3.0));
}

TEST(SubjectLimit, AJointInTorqueHasARangeOfTheSubjectToo)
{
  std::string robot = kRobot;
  const std::string position = "<command_interface name=\"position\"/>";
  robot.replace(robot.find(position), position.size(), "<command_interface name=\"effort\"/>");
  const auto make = [&robot](const std::vector<rclcpp::Parameter> & more) {
    std::vector<rclcpp::Parameter> given{
      rclcpp::Parameter("commands", std::vector<std::string>{"right_knee_sagittal/effort"}),
      rclcpp::Parameter("right_knee_sagittal/effort.on_stop", 0.0)};
    given.insert(given.end(), more.begin(), more.end());
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "safety_controller";
    params.robot_description = robot;
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = rclcpp::NodeOptions().parameter_overrides(given);
    auto controller = std::make_unique<horus_control::SafetyController>();
    EXPECT_EQ(controller->init(params), controller_interface::return_type::OK);
    return controller;
  };
  auto controller = make({});
  EXPECT_EQ(controller->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(range(*controller, 0.1, 1.2));   /* of its position, by the same names */
  EXPECT_FALSE(set(*controller, kKnee, 70.0)); /* degrees */
  EXPECT_FALSE(set(*controller, kKnee, 0.05));
  EXPECT_FALSE(
    controller->get_node()->set_parameter(rclcpp::Parameter("watched", Names{})).successful);
  const auto range_of = [&controller](const std::string & name) {
    return controller->get_node()->get_parameter(name + ".range").as_double_array();
  };
  EXPECT_EQ(range_of("right_knee_sagittal/position"), (std::vector<double>{-2.0, 5.0}));
  EXPECT_EQ(
    make({rclcpp::Parameter(kKnee, 1.0)})->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED); /* no setting */
}

/**
 * @brief Run the tests with ROS.
 * @param argc  Count of arguments.
 * @param argv  Arguments.
 * @return 0 when all pass.
 */
int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
