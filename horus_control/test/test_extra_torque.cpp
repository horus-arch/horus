/**
 * @file test_extra_torque.cpp
 * @brief The extra torque of the gravity compensation counts only while somebody sends it.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "horus_control/gravity_compensation/gravity_compensation.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace
{

/** A leg without a mass: its weight is nothing, so the controller commands only the extra torque. */
const char kRobot[] = R"(<robot name="device">
  <link name="pelvis"/>
  <link name="thigh"/>
  <link name="shank"/>
  <joint name="hip" type="revolute">
    <parent link="pelvis"/>
    <child link="thigh"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.5" upper="1.5" velocity="2.0" effort="50.0"/>
  </joint>
  <joint name="knee" type="revolute">
    <parent link="thigh"/>
    <child link="shank"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.1" upper="2.0" velocity="2.0" effort="50.0"/>
  </joint>
</robot>)";

/** Describe an interface. @param joint Its joint. @param name Its name. @return Its description. */
hardware_interface::InterfaceDescription describe(
  const std::string & joint, const std::string & name)
{
  hardware_interface::InterfaceInfo info;
  info.name = name;
  info.data_type = "double";
  return {joint, info};
}

}  // namespace

TEST(ExtraTorque, EndsWithItsMessages)
{
  const std::vector<std::string> joints{"hip", "knee"};
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "gravity_compensation";
  params.robot_description = kRobot;
  params.update_rate = 500;
  params.controller_manager_update_rate = 500;
  params.node_options = rclcpp::NodeOptions().parameter_overrides({{"joints", joints}});
  horus_control::GravityCompensation controller;
  ASSERT_EQ(controller.init(params), controller_interface::return_type::OK);
  ASSERT_EQ(controller.configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  controller.export_reference_interfaces();
  std::vector<hardware_interface::CommandInterface::SharedPtr> efforts;
  std::vector<hardware_interface::StateInterface::SharedPtr> positions;
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  std::vector<hardware_interface::LoanedStateInterface> states;
  for (const auto & joint : joints) {
    efforts.push_back(
      std::make_shared<hardware_interface::CommandInterface>(describe(joint, "effort")));
    commands.emplace_back(efforts.back(), nullptr);
    positions.push_back(
      std::make_shared<hardware_interface::StateInterface>(describe(joint, "position")));
    ASSERT_TRUE(positions.back()->set_value(0.5));
    states.emplace_back(positions.back(), nullptr);
  }
  controller.assign_interfaces(std::move(commands), std::move(states));
  ASSERT_EQ(
    controller.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  const auto test = std::make_shared<rclcpp::Node>("test");
  const auto behavior = test->create_publisher<control_msgs::msg::MultiDOFCommand>(
    "/gravity_compensation/reference", rclcpp::SystemDefaultsQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(controller.get_node()->get_node_base_interface());
  const auto run = [&](const std::vector<std::string> & names, int cycles) {
    control_msgs::msg::MultiDOFCommand msg;
    msg.dof_names = names;
    msg.values.assign(names.size(), 7.0);
    for (int i = 0; i < cycles; ++i) {
      if (!names.empty()) {
        behavior->publish(msg);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      executor.spin_some();
      controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.002));
    }
    return std::vector<double>{
      efforts[0]->get_optional().value(), efforts[1]->get_optional().value()};
  };
  for (int i = 0; i < 1000 && behavior->get_subscription_count() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  using Torques = std::vector<double>;
  EXPECT_EQ(run(joints, 50), (Torques{7.0, 7.0}));
  EXPECT_EQ(run({"hip"}, 50), (Torques{7.0, 7.0})); /* the knee was not named: it keeps its own */
  EXPECT_EQ(run({}, 25), (Torques{7.0, 7.0}));      /* 0.05 s */
  EXPECT_EQ(run({}, 50), (Torques{0.0, 0.0}));
  EXPECT_EQ(run({"hip"}, 50), (Torques{7.0, 0.0})); /* the old one of the knee does not come back */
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
