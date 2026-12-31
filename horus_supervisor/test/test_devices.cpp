/**
 * @file test_devices.cpp
 * @brief When several devices fail together, the text for people names all of them: when they are switched, when they
 *        fail by themselves, and after a reset. One that was switched on may keep its actuators off, and an emergency
 *        stop takes back what is coming on.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "horus_msgs/msg/device_state.hpp"
#include "horus_msgs/srv/switch_device.hpp"
#include "horus_supervisor/devices.hpp"

using horus_supervisor::Devices;
using Task = horus_supervisor::DeviceSwitch::Task;
using State = horus_msgs::msg::DeviceState;
using Switch = horus_msgs::srv::SwitchDevice;

namespace
{

const std::vector<std::string> kNames{"exo", "stim"};                    /**< of the devices */
const auto kNothing = [](const std::string &) { return std::string(); }; /**< all report */

}  // namespace

TEST(Devices, NamesEveryDeviceThatCouldNotBeSwitched)
{
  /* the devices have no generator server: nothing answers. The one that goes off is the later one in the alphabet */
  rclcpp::Node node("test");
  Devices devices(node, kNames, 1.0);
  EXPECT_EQ(devices.change("stim", Task::OFF, 0.0), "");
  EXPECT_EQ(devices.change("exo", Task::ON, 0.0), "");
  EXPECT_EQ(
    devices.step(0.1, kNothing),
    "exo could not be switched on: its generator server does not answer; "
    "stim could not be switched off: its generator server does not answer");
}

TEST(Devices, NamesEveryDeviceThatFailed)
{
  rclcpp::Node node("test");
  Devices devices(node, kNames, 1.0);
  std::vector<rclcpp::Publisher<State>::SharedPtr> says;
  for (const auto & name : kNames) {
    says.push_back(node.create_publisher<State>("/devices/" + name + "/generator_server/state", 1));
  }
  EXPECT_EQ(devices.failure(), "");

  const std::string both = "exo: the link was lost; stim: the link was lost";
  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < limit && devices.failure() != both) {
    State state;
    state.state = State::STATE_FAILED;
    state.reason = "the link was lost";
    for (const auto & device : says) {
      device->publish(state);
    }
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    rclcpp::spin_some(node.get_node_base_interface());
  }
  EXPECT_EQ(devices.failure(), both);

  EXPECT_EQ(devices.change("exo", Task::OFF, 0.0), "");
  EXPECT_EQ(devices.failure(), "stim: the link was lost"); /* one that goes off is no fault */
}

TEST(Devices, NamesEveryDeviceThatAResetDoesNotStart)
{
  rclcpp::Node node("test");
  Devices devices(node, kNames, 1.0);
  devices.recover();
  EXPECT_EQ(devices.recovery().busy, "");
  EXPECT_EQ(
    devices.recovery().problem,
    "exo: its generator server does not answer; stim: its generator server does not answer");

  /* now they have one that never answers */
  std::vector<rclcpp::Service<Switch>::SharedPtr> servers;
  for (const auto & name : kNames) {
    servers.push_back(node.create_service<Switch>(
      "/devices/" + name + "/generator_server/switch_device",
      [](const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<Switch::Request>) {}));
  }
  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < limit && devices.recovery().busy != "exo, stim") {
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    devices.recover();
  }
  EXPECT_EQ(devices.recovery().busy, "exo, stim");
}

/** @brief One device whose generator server does what it is asked, and says how it is only when the test lets it. */
class OneDevice : public ::testing::Test
{
protected:
  /** @brief Make the generator server. */
  void SetUp() override
  {
    says_ = node_.create_publisher<State>("/devices/exo/generator_server/state", 1);
    server_ = node_.create_service<Switch>(
      "/devices/exo/generator_server/switch_device",
      [this](
        const std::shared_ptr<Switch::Request> request,
        std::shared_ptr<Switch::Response> response) {
        asked_.push_back(request->command);
        response->success = true;
      });
  }

  /**
   * @brief Let the device say how it is until something is so.
   * @param state  One of State::STATE_*.
   * @param done   What.
   * @param time   The longest wait.
   * @return False when it is not in time.
   */
  bool say(
    std::uint8_t state, const std::function<bool()> & done,
    std::chrono::milliseconds time = std::chrono::seconds(5))
  {
    const auto limit = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < limit && !done()) {
      State msg;
      msg.state = state;
      says_->publish(msg);
      rclcpp::sleep_for(std::chrono::milliseconds(10));
      rclcpp::spin_some(node_.get_node_base_interface());
      devices_.step(0.1, waits_);
    }
    return done();
  }

  rclcpp::Node node_{"test"};                 /**< of everybody */
  Devices devices_{node_, {"exo"}, 1.0};      /**< under test */
  Devices::Waits waits_{kNothing};            /**< what does not report */
  std::vector<int> asked_;                    /**< every command */
  rclcpp::Publisher<State>::SharedPtr says_;  /**< the device */
  rclcpp::Service<Switch>::SharedPtr server_; /**< switches it */
};

TEST_F(OneDevice, OneThatIsSwitchedOnMayKeepItsActuatorsOff)
{
  ASSERT_TRUE(say(State::STATE_OFF, [this]() { return devices_.isOff("exo"); }));
  EXPECT_EQ(devices_.withoutPower("exo"), "exo is switched off");
  EXPECT_EQ(devices_.change("exo", Task::ACTUATORS_ON, 0.0), "exo is switched off");
  EXPECT_EQ(devices_.change("exo", Task::ACTUATORS_OFF, 0.0), "exo is switched off");

  /* its safety controller does not run then: nothing waits for it */
  waits_ = [](const std::string &) { return std::string("the control loop is not running"); };
  EXPECT_EQ(devices_.change("exo", Task::ON, 0.0), "");
  ASSERT_TRUE(
    say(State::STATE_ACTUATORS_OFF, [this]() { return !devices_.actuatorsOff().empty(); }));
  EXPECT_FALSE(devices_.isOff("exo"));
  EXPECT_EQ(devices_.withoutPower("exo"), "exo: the actuators are off");
  EXPECT_EQ(devices_.silenced(), std::vector<std::string>{"/devices/exo/"});
  EXPECT_EQ(devices_.change("exo", Task::ON, 0.0), ""); /* it is on: nothing is asked */

  /* with its actuators on, all of it must report */
  EXPECT_EQ(devices_.change("exo", Task::ACTUATORS_ON, 0.0), "");
  EXPECT_FALSE(say(
    State::STATE_READY, [this]() { return devices_.actuatorsOff().empty(); },
    std::chrono::milliseconds(300)));
  waits_ = kNothing;
  EXPECT_TRUE(say(State::STATE_READY, [this]() { return devices_.actuatorsOff().empty(); }));
  EXPECT_EQ(devices_.withoutPower("exo"), "");
  EXPECT_TRUE(devices_.silenced().empty());
  EXPECT_EQ(
    asked_, (std::vector<int>{Switch::Request::COMMAND_ON, Switch::Request::COMMAND_ACTUATORS_ON}));
}

TEST_F(OneDevice, ActuatorsThatDoNotComeOnAreOffAllTheTime)
{
  const std::vector<std::string> exo{"exo"};
  ASSERT_TRUE(say(State::STATE_ACTUATORS_OFF, [&]() { return devices_.actuatorsOff() == exo; }));
  EXPECT_EQ(devices_.change("exo", Task::ACTUATORS_ON, 0.0), "");
  EXPECT_EQ(devices_.actuatorsOff(), exo);
  devices_.stopSwitchingOn(0.0);
  EXPECT_EQ(devices_.actuatorsOff(), exo); /* also while that is undone: they never worked */

  ASSERT_TRUE(say(State::STATE_READY, [&]() { return devices_.actuatorsOff().empty(); }));
  EXPECT_EQ(devices_.change("exo", Task::ACTUATORS_OFF, 0.0), "");
  EXPECT_TRUE(devices_.actuatorsOff().empty()); /* they are only going off */
  EXPECT_TRUE(say(State::STATE_ACTUATORS_OFF, [&]() { return devices_.actuatorsOff() == exo; }));
}

TEST_F(OneDevice, AnEmergencyStopTakesBackWhatIsComingOn)
{
  ASSERT_TRUE(
    say(State::STATE_ACTUATORS_OFF, [this]() { return !devices_.actuatorsOff().empty(); }));
  EXPECT_EQ(devices_.change("exo", Task::ACTUATORS_ON, 0.0), "");
  devices_.stopSwitchingOn(0.0);
  EXPECT_TRUE(say(State::STATE_ACTUATORS_OFF, [this]() { return asked_.size() == 2U; }));
  EXPECT_EQ(asked_.back(), Switch::Request::COMMAND_ACTUATORS_OFF);
  EXPECT_EQ(devices_.withoutPower("exo"), "exo: the actuators are off");

  /* what goes off is not taken back */
  EXPECT_TRUE(say(State::STATE_ACTUATORS_OFF, [this]() {
    return devices_.change("exo", Task::OFF, 0.0).empty();
  }));
  devices_.stopSwitchingOn(0.0);
  EXPECT_TRUE(say(State::STATE_OFF, [this]() { return asked_.size() == 3U; }));
  EXPECT_EQ(asked_.back(), Switch::Request::COMMAND_OFF);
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
