/**
 * @file test_broadcasters.cpp
 * @brief A broadcaster whose values the device does not give is not activated, and can be tried again.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "horus_control/broadcasters/fault_broadcaster.hpp"
#include "horus_control/broadcasters/inertial_sensor_broadcaster.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using lifecycle_msgs::msg::State;
using Names = std::vector<std::string>; /**< of what a broadcaster reads */

/**
 * @brief Configure a broadcaster, and activate it without any value of the device.
 * @tparam Broadcaster  Its class.
 * @param given  Its settings.
 * @return The state in which it is then.
 */
template <typename Broadcaster>
std::uint8_t withoutValues(const std::vector<rclcpp::Parameter> & given)
{
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "broadcaster";
  params.update_rate = 100;
  params.controller_manager_update_rate = 100;
  params.node_options = rclcpp::NodeOptions().parameter_overrides(given);
  Broadcaster broadcaster;
  EXPECT_EQ(broadcaster.init(params), controller_interface::return_type::OK);
  EXPECT_EQ(broadcaster.configure().id(), State::PRIMARY_STATE_INACTIVE);
  return broadcaster.get_node()->activate().id();
}

/* Inactive, not unconfigured: HORUS activates a controller again after a reset, and configures none. */

TEST(Broadcasters, TheFaultBroadcasterStaysInactive)
{
  EXPECT_EQ(
    withoutValues<horus_control::FaultBroadcaster>({{"interfaces", Names{"device/fault"}}}),
    State::PRIMARY_STATE_INACTIVE);
}

TEST(Broadcasters, TheInertialSensorBroadcasterStaysInactive)
{
  EXPECT_EQ(
    withoutValues<horus_control::InertialSensorBroadcaster>(
      {{"sensors", Names{"imu"}}, {"imu.segment", "pelvis"}}),
    State::PRIMARY_STATE_INACTIVE);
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
