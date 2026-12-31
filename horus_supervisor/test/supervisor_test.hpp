/**
 * @file supervisor_test.hpp
 * @brief A supervisor, and everybody that it listens to, played by the test: the devices with their generator servers
 *        and safety controllers, the nodes with calibrations, the session and the operator.
 */

#ifndef SUPERVISOR_TEST_HPP_
#define SUPERVISOR_TEST_HPP_

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_common/executor.hpp"
#include "horus_msgs/msg/calibration_state.hpp"
#include "horus_msgs/msg/device_state.hpp"
#include "horus_msgs/msg/emergency_stop.hpp"
#include "horus_msgs/msg/session_state.hpp"
#include "horus_msgs/srv/switch_device.hpp"
#include "horus_supervisor/supervisor_node.hpp"

using Command = horus_msgs::srv::SupervisorCommand;
using State = horus_msgs::msg::SupervisorState;
using DeviceState = horus_msgs::msg::DeviceState;
using Switch = horus_msgs::srv::SwitchDevice;
using Names = std::vector<std::string>;

/** @brief A supervisor without an operator that has to be there. Everything that the test plays works at first. */
class SupervisorTest : public ::testing::Test
{
protected:
  /** @brief The session is ready to record. */
  SupervisorTest() { session_.ready = true; }

  /** @brief A device: what its generator server says, and what it was asked. */
  struct Device
  {
    std::uint8_t state{DeviceState::STATE_READY};   /**< how it is */
    std::string reason;                             /**< of that */
    std::string refuses;                            /**< its answer to a switching */
    bool slow{false};                               /**< it answers nothing, and goes on starting */
    bool calibrates{true};                          /**< its calibration node is there */
    std::vector<int> asked;                         /**< every command that it got */
    rclcpp::Publisher<DeviceState>::SharedPtr says; /**< its state */
    rclcpp::Service<Switch>::SharedPtr server;      /**< switches it */
  };

  /**
   * @brief Start it all, and wait until the supervisor is ready.
   * @param trees     The trees, without their root.
   * @param settings  Of the supervisor: `protocols`, and what differs from the default.
   */
  void begin(const std::string & trees, std::vector<rclcpp::Parameter> settings)
  {
    std::ofstream(file_) << R"(<root BTCPP_format="4">)" << trees << "</root>";
    Names names;
    test_ = std::make_shared<rclcpp::Node>("test");
    for (auto & [name, device] : devices_) {
      names.push_back(name);
      connect(name, device);
    }
    settings.emplace_back("devices", names);
    settings.emplace_back("tree_files", Names{file_.string()});
    settings.emplace_back("heartbeat_timeout", 0.0);
    node_ = std::make_shared<horus_supervisor::SupervisorNode>(
      rclcpp::NodeOptions().parameter_overrides(settings));
    states_ =
      test_->create_subscription<State>("/supervisor/state", 100, [this](const State & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (modes_.empty() || modes_.back() != msg.mode) {
          modes_.push_back(msg.mode);
        }
        last_ = msg;
      });
    client_ = test_->create_client<Command>("/supervisor/command");
    calibrations_pub_ = test_->create_publisher<horus_msgs::msg::CalibrationState>(
      "/horus/calibrations", rclcpp::QoS(10).transient_local());
    session_pub_ = test_->create_publisher<horus_msgs::msg::SessionState>(
      "/horus/session/state", rclcpp::QoS(1).transient_local());
    diagnostics_ =
      test_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    button_ = test_->create_publisher<horus_msgs::msg::EmergencyStop>("/supervisor/estop", 10);
    timer_ = test_->create_wall_timer(std::chrono::milliseconds(50), [this]() { speak(); });
    executor_.add_node(node_);
    executor_.add_node(test_);
    thread_ = std::thread([this]() { executor_.spin(); });
    ASSERT_TRUE(client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(wait([this]() { return last_.mode == State::MODE_STANDBY; }));
  }

  /** @brief End it all. */
  void TearDown() override
  {
    executor_.cancel();
    if (thread_.joinable()) {
      thread_.join();
    }
    std::filesystem::remove(file_);
  }

  /**
   * @brief Wait until something is so.
   * @param done  What.
   * @return False when it is not in time.
   */
  bool wait(const std::function<bool()> & done)
  {
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(6);
    while (std::chrono::steady_clock::now() < limit) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (done()) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  /**
   * @brief Change what the test plays.
   * @param change  What to do, while nobody reads it.
   */
  void play(const std::function<void()> & change)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    change();
  }

  /**
   * @brief Ask the supervisor.
   * @param command  One of Command::Request::COMMAND_*.
   * @param name     Of the protocol, the program or the device.
   * @return Why it was refused, or nothing.
   */
  std::string ask(std::uint8_t command, const std::string & name = "")
  {
    play([this]() { modes_.clear(); });
    auto request = std::make_shared<Command::Request>();
    request->command = command;
    request->requester = "test";
    request->protocol = name;
    request->device = name;
    request->devices = {devices_.begin()->first}; /* of a program */
    auto answer = client_->async_send_request(request);
    return answer.wait_for(std::chrono::seconds(8)) == std::future_status::ready
             ? answer.get()->message
             : "no answer";
  }

  /** @brief Start a protocol. @param protocol Its name. @return Why it was refused, or nothing. */
  std::string start(const std::string & protocol)
  {
    return ask(Command::Request::COMMAND_START, protocol);
  }

  /** @brief Press the emergency stop, and release it once the supervisor stopped. */
  void emergencyStop()
  {
    horus_msgs::msg::EmergencyStop button;
    button.source = "test";
    button.pressed = true;
    ASSERT_TRUE(wait([&]() {
      button_->publish(button);
      return last_.mode == State::MODE_EMERGENCY_STOP;
    }));
    button.pressed = false;
    button_->publish(button);
  }

  /** @brief A part of a device has an error, and works again at once. @param name Of the part. */
  void blink(const std::string & name)
  {
    diagnostic_msgs::msg::DiagnosticArray one;
    one.status.resize(1);
    one.status.front().name = name;
    one.status.front().message = "for a moment";
    for (const auto level :
         {diagnostic_msgs::msg::DiagnosticStatus::ERROR,
          diagnostic_msgs::msg::DiagnosticStatus::OK}) {
      one.status.front().level = level;
      diagnostics_->publish(one);
    }
  }

  std::mutex mutex_;                                   /**< guards what follows */
  State last_;                                         /**< what the supervisor said last */
  std::vector<std::uint8_t> modes_;                    /**< every mode since the last request */
  std::map<std::string, Device> devices_{{"exo", {}}}; /**< by name; to add one before begin() */
  std::map<std::string, horus_msgs::msg::CalibrationState>
    calibrations_;                        /**< of each node that says its own, by its name */
  horus_msgs::msg::SessionState session_; /**< of the session */
  bool session_speaks_{true};             /**< the session is there */
  bool wall_speaks_{false};               /**< a second emergency stop, 'wall', is there */

private:
  /**
   * @brief Give a device its generator server, which does what it is asked, unless it `refuses`.
   * @param name    Its name.
   * @param device  The device.
   */
  void connect(const std::string & name, Device & device)
  {
    const std::string server = "/devices/" + name + "/generator_server/";
    device.says = test_->create_publisher<DeviceState>(server + "state", 1);
    device.server = test_->create_service<Switch>(
      server + "switch_device", [this, &device](
                                  const std::shared_ptr<rmw_request_id_t> header,
                                  const std::shared_ptr<Switch::Request> request) {
        std::lock_guard<std::mutex> lock(mutex_);
        device.asked.push_back(request->command);
        if (device.slow) {
          return;
        }
        Switch::Response response;
        response.message = device.refuses;
        response.success = response.changed = response.message.empty();
        if (response.success) {
          device.state = request->command == Switch::Request::COMMAND_OFF ? DeviceState::STATE_OFF
                         : request->command == Switch::Request::COMMAND_ACTUATORS_OFF
                           ? DeviceState::STATE_ACTUATORS_OFF
                           : DeviceState::STATE_READY;
        }
        device.server->send_response(*header, response);
      });
  }

  /** @brief Say how everybody is. */
  void speak()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    diagnostic_msgs::msg::DiagnosticArray all;
    for (const auto & [name, device] : devices_) {
      DeviceState state;
      state.state = device.state;
      state.reason = device.reason;
      state.behaviors = {"home"};
      device.says->publish(state);
      auto & server = all.status.emplace_back();
      server.name = "/devices/" + name + "/generator_server";
      auto & safety = all.status.emplace_back();
      safety.name = "/devices/" + name + "/safety_controller";
      if (device.state != DeviceState::STATE_READY) {
        safety.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        safety.message = "the control loop is not running";
      }
      const std::string calibration = "/devices/" + name + "/calibration";
      if (device.calibrates && calibrations_.count(calibration) == 0) {
        horus_msgs::msg::CalibrationState follows; /* it has none, and follows the session */
        follows.node = calibration;
        follows.subject = session_.subject;
        calibrations_pub_->publish(follows);
      }
    }
    diagnostics_->publish(all);
    for (auto & [node, state] : calibrations_) {
      state.node = node;
      calibrations_pub_->publish(state);
    }
    if (session_speaks_) {
      session_pub_->publish(session_);
    }
    if (wall_speaks_) {
      horus_msgs::msg::EmergencyStop wall;
      wall.source = "wall";
      button_->publish(wall);
    }
  }

  std::filesystem::path file_{
    std::filesystem::temp_directory_path() /
    ("supervisor_" + std::to_string(getpid()) + ".xml")};  /**< the trees */
  std::shared_ptr<horus_supervisor::SupervisorNode> node_; /**< under test */
  rclcpp::Node::SharedPtr test_;                           /**< everybody else */
  rclcpp::Subscription<State>::SharedPtr states_;          /**< of the supervisor */
  rclcpp::Client<Command>::SharedPtr client_;              /**< to the supervisor */
  rclcpp::Publisher<horus_msgs::msg::CalibrationState>::SharedPtr
    calibrations_pub_; /**< of the nodes with calibrations */
  rclcpp::Publisher<horus_msgs::msg::SessionState>::SharedPtr session_pub_; /**< of the session */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_; /**< of the parts of the devices */
  rclcpp::Publisher<horus_msgs::msg::EmergencyStop>::SharedPtr button_; /**< an emergency stop */
  rclcpp::TimerBase::SharedPtr timer_;                                  /**< repeats all that */
  horus_common::Executor executor_;                                     /**< of both nodes */
  std::thread thread_;                                                  /**< runs it */
};

#endif  // SUPERVISOR_TEST_HPP_
