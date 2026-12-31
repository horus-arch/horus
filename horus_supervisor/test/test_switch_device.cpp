/**
 * @file test_switch_device.cpp
 * @brief A device that cannot be switched off is not listed as off: its faults still count, and it can be tried
 *        again. One that cannot be switched on is switched off again: its actuators may be on already. Nothing is
 *        switched on while an emergency stop is pressed, and no protocol starts whose recovery needs a device that is
 *        off.
 */

#include <gtest/gtest.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "horus_common/executor.hpp"
#include "horus_msgs/msg/device_state.hpp"
#include "horus_msgs/msg/emergency_stop.hpp"
#include "horus_msgs/srv/switch_device.hpp"
#include "horus_supervisor/supervisor_node.hpp"

using Command = horus_msgs::srv::SupervisorCommand;
using State = horus_msgs::msg::SupervisorState;
using Names = std::vector<std::string>;

TEST(SwitchDevice, ADeviceThatDoesNotAnswerStaysOn)
{
  /* the device has no generator server: nothing answers the supervisor */
  const auto file =
    std::filesystem::temp_directory_path() / ("switch_" + std::to_string(getpid()) + ".xml");
  std::ofstream(file)
    << R"(<root BTCPP_format="4"><BehaviorTree ID="T"><AlwaysSuccess/></BehaviorTree></root>)";
  auto node =
    std::make_shared<horus_supervisor::SupervisorNode>(rclcpp::NodeOptions().parameter_overrides(
      {{"devices", Names{"ghost"}},
       {"tree_files", Names{file.string()}},
       {"protocols", Names{"T"}},
       {"heartbeat_timeout", 0.0},
       {"recovery_timeout", 1.0}}));
  const auto test = std::make_shared<rclcpp::Node>("test");
  State last;
  bool heard = false;
  const auto states =
    test->create_subscription<State>("/supervisor/state", 10, [&last, &heard](const State & msg) {
      last = msg;
      heard = true;
    });
  const auto client = test->create_client<Command>("/supervisor/command");
  horus_common::Executor executor;
  executor.add_node(node);
  executor.add_node(test);
  std::thread thread([&executor]() { executor.spin(); });

  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  const auto ask = [&client](std::uint8_t command, const std::string & device) {
    auto request = std::make_shared<Command::Request>();
    request->command = command;
    request->device = device;
    auto answer = client->async_send_request(request);
    return answer.wait_for(std::chrono::seconds(5)) == std::future_status::ready ? answer.get()
                                                                                 : nullptr;
  };
  const auto unknown = ask(Command::Request::COMMAND_SWITCH_OFF, "nothing");
  ASSERT_TRUE(unknown);
  EXPECT_FALSE(unknown->success);
  EXPECT_EQ(unknown->message, "there is no device 'nothing'");

  const auto off = ask(Command::Request::COMMAND_SWITCH_OFF, "ghost");
  ASSERT_TRUE(off);
  EXPECT_TRUE(off->success) << off->message; /* under way */

  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  const std::string said = "ghost could not be switched off: its generator server does not answer";
  while (std::chrono::steady_clock::now() < limit && !(heard && last.reason == said)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_EQ(last.reason, said);
  EXPECT_TRUE(last.switched_off.empty()); /* it is not taken for off */

  using Stop = horus_msgs::msg::EmergencyStop;
  const auto button = test->create_publisher<Stop>("/supervisor/estop", 10);
  Stop press;
  press.source = "test";
  press.pressed = true;
  for (int i = 0; i < 100 && last.mode != State::MODE_EMERGENCY_STOP; ++i) {
    button->publish(press);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  const auto on = ask(Command::Request::COMMAND_SWITCH_ON, "ghost");
  ASSERT_TRUE(on);
  EXPECT_EQ(on->message, "the emergency stop 'test' is still pressed");

  const auto again = ask(Command::Request::COMMAND_SWITCH_OFF, "ghost");
  ASSERT_TRUE(again);
  EXPECT_TRUE(again->success) << again->message; /* it is not busy for ever */

  executor.cancel();
  thread.join();
  std::filesystem::remove(file);
}

TEST(SwitchDevice, ADeviceThatDoesNotComeOnIsSwitchedOffAgain)
{
  /* its generator server does all that is asked, but the parts of the device never report that they work */
  using Switch = horus_msgs::srv::SwitchDevice;
  using Device = horus_msgs::msg::DeviceState;
  const auto server = std::make_shared<rclcpp::Node>("generator_server", "/devices/half");
  std::vector<int> asked;
  std::atomic<std::size_t> times{0};
  Device state;
  state.state = Device::STATE_OFF;
  state.reason = "switched off";
  state.behaviors = {"home"};
  const auto states_pub = server->create_publisher<Device>("~/state", 1);
  const auto timer = server->create_wall_timer(
    std::chrono::milliseconds(50), [&state, &states_pub]() { states_pub->publish(state); });
  const auto change = server->create_service<Switch>(
    "~/switch_device",
    [&](
      const std::shared_ptr<Switch::Request> request, std::shared_ptr<Switch::Response> response) {
      const bool off = request->command == Switch::Request::COMMAND_OFF;
      state.state = off ? Device::STATE_OFF : Device::STATE_STARTING;
      state.reason = "its controllers have not spoken yet";
      asked.push_back(request->command);
      times = asked.size();
      response->success = true;
    });

  const auto file =
    std::filesystem::temp_directory_path() / ("half_" + std::to_string(getpid()) + ".xml");
  std::ofstream(file)
    << R"(<root BTCPP_format="4"><BehaviorTree ID="T"><AlwaysSuccess/></BehaviorTree>)"
    << R"(<BehaviorTree ID="Back"><ExecuteBehavior behavior="home"/></BehaviorTree></root>)";
  auto node =
    std::make_shared<horus_supervisor::SupervisorNode>(rclcpp::NodeOptions().parameter_overrides(
      {{"devices", Names{"half"}},
       {"tree_files", Names{file.string()}},
       {"protocols", Names{"T"}},
       {"T.recovery", "Back"},
       {"heartbeat_timeout", 0.0},
       {"recovery_timeout", 1.0}}));
  const auto test = std::make_shared<rclcpp::Node>("test");
  State last;
  const auto states = test->create_subscription<State>(
    "/supervisor/state", 10, [&last](const State & msg) { last = msg; });
  const auto client = test->create_client<Command>("/supervisor/command");
  horus_common::Executor executor;
  for (const auto & one : {std::static_pointer_cast<rclcpp::Node>(node), test, server}) {
    executor.add_node(one);
  }
  std::thread thread([&executor]() { executor.spin(); });
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  std::this_thread::sleep_for(std::chrono::milliseconds(500)); /* for the server of the device */
  EXPECT_EQ(last.switched_off, Names{"half"}); /* it was off before this supervisor started */
  auto request = std::make_shared<Command::Request>();
  request->command = Command::Request::COMMAND_SWITCH_ON;
  request->device = "half";
  auto answer = client->async_send_request(request);
  ASSERT_EQ(answer.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_TRUE(answer.get()->success);

  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(8);
  while (std::chrono::steady_clock::now() < limit && times < 2) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(last.switched_off, Names{"half"});
  EXPECT_NE(last.reason.find("half could not be switched on"), std::string::npos) << last.reason;

  EXPECT_EQ(last.mode, State::MODE_STANDBY);
  request = std::make_shared<Command::Request>();
  request->command = Command::Request::COMMAND_START;
  request->protocol = "T";
  request->requester = "test";
  answer = client->async_send_request(request);
  ASSERT_EQ(answer.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  EXPECT_EQ(answer.get()->message, "its recovery Back moves half, which is switched off");

  executor.cancel();
  thread.join();
  EXPECT_EQ(asked, (std::vector<int>{Switch::Request::COMMAND_ON, Switch::Request::COMMAND_OFF}));
  std::filesystem::remove(file);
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
