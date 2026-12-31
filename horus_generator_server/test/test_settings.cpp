/**
 * @file test_settings.cpp
 * @brief Wrong settings are found when the server is configured, before anything moves. After an error nothing is open.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "horus_generator_server/generator_server.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using Parameters = std::vector<rclcpp::Parameter>;
using Names = std::vector<std::string>;

/** Configure a server. @param parameters Its settings. @return Whether it accepts them. */
bool configures(const Parameters & parameters)
{
  const auto server = std::make_shared<horus_generator_server::GeneratorServer>(
    rclcpp::NodeOptions().parameter_overrides(parameters));
  return server->configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
}

/** Settings of a home. @param generator Its plugin. @param more Other settings. @return The parameters. */
Parameters home(const std::string & generator, const Parameters & more = {})
{
  Parameters parameters{
    {"behaviors", Names{"home"}},
    {"home.generator", generator},
    {"home.commands", Names{"knee/position"}},
    {"home.times", std::vector<double>{2.0}},
    {"home.knee/position.points", std::vector<double>{0.1}}};
  parameters.insert(parameters.end(), more.begin(), more.end());
  return parameters;
}

TEST(SettingsTest, AcceptsABehavior)
{
  EXPECT_TRUE(configures(home("horus_generators/Waypoints")));
}

TEST(SettingsTest, RefusesABehaviorWithoutGenerator)
{
  EXPECT_FALSE(configures({{"behaviors", Names{"home"}}}));
}

TEST(SettingsTest, RefusesAnUnknownGenerator)
{
  EXPECT_FALSE(configures(home("horus_generators/Teleport")));
}

TEST(SettingsTest, RefusesABehaviorWithWrongSettings)
{
  auto parameters = home("horus_generators/Waypoints");
  parameters.back() = {"home.knee/position.points", std::vector<double>{0.1, 0.2}};
  EXPECT_FALSE(configures(parameters));
}

TEST(SettingsTest, TheSpeedScaleHasALimit)
{
  const std::string waypoints = "horus_generators/Waypoints";
  EXPECT_FALSE(configures(home(waypoints, {{"speed_scale", 2.5}})));
  const auto server = std::make_shared<horus_generator_server::GeneratorServer>(
    rclcpp::NodeOptions().parameter_overrides(home(waypoints, {{"max_speed_scale", 3.0}})));
  EXPECT_TRUE(server->set_parameter({"speed_scale", 3.0}).successful);
  const auto refused = server->set_parameter({"speed_scale", 3.5});
  EXPECT_FALSE(refused.successful);
  EXPECT_EQ(refused.reason, "the speed 3.50 is above max_speed_scale, 3.00");
  EXPECT_DOUBLE_EQ(server->get_parameter("speed_scale").as_double(), 3.0);
  EXPECT_FALSE(server->set_parameter({"speed_scale", -0.5}).successful);
}

TEST(SettingsTest, AfterAnErrorNothingIsOpenAndItCanBeConfiguredAgain)
{
  const auto server = std::make_shared<horus_generator_server::GeneratorServer>(
    rclcpp::NodeOptions().parameter_overrides(home("horus_generators/Waypoints")));
  ASSERT_EQ(server->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  const auto open = [&server](std::size_t count) {
    const std::string service = std::string(server->get_name()) + "/finish";
    for (int i = 0; i < 500 && server->count_services(service) != count; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return server->count_services(service) == count;
  };
  ASSERT_TRUE(open(1));
  /* no setting breaks a step off here, so the test calls it */
  using CallbackReturn = horus_generator_server::GeneratorServer::CallbackReturn;
  EXPECT_EQ(server->on_error(server->get_current_state()), CallbackReturn::SUCCESS);
  EXPECT_TRUE(open(0));
  EXPECT_EQ(server->on_configure(server->get_current_state()), CallbackReturn::SUCCESS);
}

/** Start ROS for the nodes of the tests. @param argc Of main. @param argv Of main. @return 0 when all pass. */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
