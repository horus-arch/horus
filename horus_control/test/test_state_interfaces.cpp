/**
 * @file test_state_interfaces.cpp
 * @brief The safety controller reads the position and the torque of each joint that it commands once, however many
 *        commands the joint has.
 */

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "horus_control/safety_controller/safety_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace
{

/** A knee whose actuator takes a position, a velocity, a torque and a gain at once, and a hip without a torque. */
const char kRobot[] = R"(<robot name="device">
  <link name="pelvis"/>
  <link name="thigh"/>
  <link name="shank"/>
  <joint name="right_hip_sagittal" type="revolute">
    <parent link="pelvis"/>
    <child link="thigh"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.5" upper="1.5" velocity="2.0" effort="50.0"/>
  </joint>
  <joint name="right_knee_sagittal" type="revolute">
    <parent link="thigh"/>
    <child link="shank"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.1" upper="2.0" velocity="2.0" effort="50.0"/>
  </joint>
  <ros2_control name="device" type="system">
    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="right_hip_sagittal">
      <command_interface name="position"/>
      <command_interface name="stiffness"/>
      <state_interface name="position"/>
    </joint>
    <joint name="right_knee_sagittal">
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
      <command_interface name="stiffness"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
    </joint>
  </ros2_control>
</robot>)";

using Names = std::vector<std::string>; /**< of commands or states */

/**
 * @brief Start a safety controller as the controller manager does.
 * @param commands  What it commands.
 * @param watched   Gets the positions that it watches without a command.
 * @return What it reads, or nothing when it does not start.
 */
Names reads(const Names & commands, Names & watched)
{
  std::vector<rclcpp::Parameter> given{rclcpp::Parameter("commands", commands)};
  for (const auto & command : commands) {
    given.emplace_back(command + ".on_stop", "keep");
    if (command.find("stiffness") != std::string::npos) {
      given.emplace_back(command + ".min", 0.0);
      given.emplace_back(command + ".max", 100.0);
    }
  }
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "safety_controller";
  params.robot_description = kRobot;
  params.update_rate = 500;
  params.controller_manager_update_rate = 500;
  params.node_options = rclcpp::NodeOptions().parameter_overrides(given);
  horus_control::SafetyController controller;
  EXPECT_EQ(controller.init(params), controller_interface::return_type::OK);
  watched = controller.get_node()->get_parameter("watched").as_string_array();
  if (controller.configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    return {};
  }
  return controller.state_interface_configuration().names;
}

}  // namespace

TEST(StateInterfaces, EachJointIsReadOnce)
{
  const Names all{
    "right_hip_sagittal/position", "right_knee_sagittal/position", "right_knee_sagittal/effort"};
  Names watched;
  EXPECT_EQ(
    reads(
      {"right_hip_sagittal/stiffness", "right_hip_sagittal/position",
       "right_knee_sagittal/stiffness", "right_knee_sagittal/effort",
       "right_knee_sagittal/velocity"},
      watched),
    all);
  EXPECT_EQ(watched, Names{"right_knee_sagittal/position"}); /* once, for two commands */
}

TEST(StateInterfaces, AJointMayHaveAPositionAVelocityAndATorqueAtOnce)
{
  const Names knee{"right_knee_sagittal/position", "right_knee_sagittal/effort"};
  Names watched;
  EXPECT_EQ(
    reads(
      {"right_knee_sagittal/effort", "right_knee_sagittal/position", "right_knee_sagittal/velocity",
       "right_knee_sagittal/stiffness"},
      watched),
    knee);
  EXPECT_TRUE(watched.empty()); /* its position is a command, with settings of its own */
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
