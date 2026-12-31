/**
 * @file test_device_hardware.cpp
 * @brief The order in which a device is switched, and what is left when that fails, is halted or comes late.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "horus_common/executor.hpp"
#include "horus_generator_server/device_hardware.hpp"
#include "lifecycle_msgs/msg/state.hpp"

using horus_generator_server::DeviceHardware;
using horus_generator_server::SwitchOrder;
using horus_generator_server::SwitchState;
using lifecycle_msgs::msg::State;
using ListControllers = controller_manager_msgs::srv::ListControllers;
using ListHardware = controller_manager_msgs::srv::ListHardwareComponents;
using Names = std::vector<std::string>;
using SetState = controller_manager_msgs::srv::SetHardwareComponentState;
using Switch = controller_manager_msgs::srv::SwitchController;

constexpr std::uint8_t kClosed = State::PRIMARY_STATE_UNCONFIGURED; /**< without a link */
constexpr std::uint8_t kInactive = State::PRIMARY_STATE_INACTIVE;   /**< without power */
constexpr std::uint8_t kActive = State::PRIMARY_STATE_ACTIVE;       /**< with power */

/** @brief A device with a fake controller manager, whose hardware changes only when the test lets it. */
class DeviceHardwareTest : public ::testing::Test
{
protected:
  /** @brief Make the node and the services. */
  void SetUp() override
  {
    node_ =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_device_hardware", "/devices/fake");
    list_ = node_->create_service<ListHardware>(
      kManager + "list_hardware_components",
      [this](
        const std::shared_ptr<ListHardware::Request> /*request*/,
        std::shared_ptr<ListHardware::Response> response) {
        controller_manager_msgs::msg::HardwareComponentState component;
        component.type = "system";
        const auto add = [&component, &response](const std::string & name, std::uint8_t state) {
          component.name = name;
          component.state.id = state;
          component.state.label = state == kActive     ? "active"
                                  : state == kInactive ? "inactive"
                                                       : "unconfigured";
          response->component.push_back(component);
        };
        if (stuck_) {
          add("stuck", kActive);
        }
        add("fake", hardware_state_);
      });
    state_ = node_->create_service<SetState>(
      kManager + "set_hardware_component_state",
      [this](
        const std::shared_ptr<rmw_request_id_t> header,
        const std::shared_ptr<SetState::Request> request) {
        if (request->name == "stuck") {
          SetState::Response refused;
          state_->send_response(*header, refused);
          return;
        }
        asked_ = {header, request->target_state.id};
        if (!slow_) {
          answer();
        }
      });
    controllers_ = node_->create_service<ListControllers>(
      kManager + "list_controllers",
      [this](
        const std::shared_ptr<ListControllers::Request> /*request*/,
        std::shared_ptr<ListControllers::Response> response) { response->controller = loaded_; });
    switch_ = node_->create_service<Switch>(
      kManager + "switch_controller", [this](
                                        const std::shared_ptr<Switch::Request> request,
                                        std::shared_ptr<Switch::Response> response) {
        const bool on = !request->activate_controllers.empty();
        response->ok = on ? !refuses_controllers_ : !keeps_controllers_;
        for (const auto & name : request->deactivate_controllers) {
          if (response->ok) {
            set(name, "inactive", "deactivate ");
          }
        }
        for (const auto & name : request->activate_controllers) {
          if (response->ok) {
            set(name, "active", "activate ");
          }
        }
      });
    load("joint_state_broadcaster", "active", {});
    load("safety_controller", "active", {"knee/effort"});
    load("gravity", "active", {"safety_controller/knee/effort"}); /* of the behavior that ran */
    load("tool", "inactive", {"device/tool"});
    executor_.add_node(node_->get_node_base_interface());
  }

  /** @brief Destroy the hardware before the node that it uses. */
  void TearDown() override
  {
    executor_.remove_node(node_->get_node_base_interface());
    hardware_.reset();
  }

  /**
   * @brief A generator server that starts, and looks at the hardware.
   * @param state           Of the hardware.
   * @param power           What it must find.
   * @param power_at_start  See DeviceHardware.
   */
  void start(std::uint8_t state, SwitchState power, bool power_at_start = false)
  {
    hardware_state_ = state;
    if (state != kActive) {
      for (auto & controller : loaded_) {
        if (state == kClosed || !controller.required_command_interfaces.empty()) {
          controller.state = "inactive";
        }
      }
    }
    hardware_ = std::make_unique<DeviceHardware>(
      *node_, Names{"safety_controller"}, power_at_start, 3.0, []() {});
    EXPECT_EQ(hardware_->state(), SwitchState::UNKNOWN);
    ASSERT_TRUE(spinUntil([this, power]() {
      hardware_->watch();
      return hardware_->state() == power;
    }));
  }

  /**
   * @brief Load a controller.
   * @param name      Its name.
   * @param state     active or inactive.
   * @param commands  The interfaces that it writes.
   */
  void load(const std::string & name, const std::string & state, const Names & commands)
  {
    controller_manager_msgs::msg::ControllerState controller;
    controller.name = name;
    controller.state = state;
    controller.required_command_interfaces = commands;
    loaded_.push_back(controller);
  }

  /**
   * @brief Change a controller, and note it.
   * @param name   Its name.
   * @param state  Its new state.
   * @param what   What was asked, for the note.
   */
  void set(const std::string & name, const std::string & state, const std::string & what)
  {
    did_.push_back(what + name);
    for (auto & controller : loaded_) {
      if (controller.name == name) {
        controller.state = state;
      }
    }
  }

  /** @brief Carry out the change of the hardware that was asked last, or refuse it. */
  void answer()
  {
    const auto [header, state] = *asked_;
    asked_.reset();
    SetState::Response response;
    response.ok = !(refuses_ && state == kActive);
    did_.push_back(
      (state == kActive     ? "hardware on"
       : state == kInactive ? "hardware without power"
                            : "hardware off") +
      std::string(response.ok ? "" : ": refused"));
    hardware_state_ = response.ok ? state : hardware_state_;
    state_->send_response(*header, response);
  }

  /**
   * @brief Spin until something is so.
   * @param done  Whether it is.
   * @return Whether it was within 5 s.
   */
  bool spinUntil(const std::function<bool()> & done)
  {
    const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!done() && std::chrono::steady_clock::now() < limit) {
      executor_.spin_some(std::chrono::milliseconds(10));
    }
    return done();
  }

  /** @brief Ask for something. @param order What. */
  void ask(SwitchOrder order)
  {
    did_.clear();
    ended_.reset();
    hardware_->ask(order, [this](const std::string & problem, bool changed) {
      ended_ = problem;
      changed_ = changed;
    });
  }

  /** @brief Ask for something, and wait for the end. @param order What. @return Why it failed, empty if not. */
  std::string result(SwitchOrder order)
  {
    ask(order);
    EXPECT_TRUE(spinUntil([this]() { return ended_.has_value(); }));
    return ended_.value_or("it did not end");
  }

  /** @brief Wait for the look that follows everything. @param power Expected. @param problem Expected. */
  void expect(SwitchState power, const std::string & problem)
  {
    EXPECT_TRUE(spinUntil([this, &power, &problem]() {
      return hardware_->state() == power && hardware_->problem() == problem;
    }))
      << hardware_->problem();
    EXPECT_EQ(hardware_->work(), DeviceHardware::Work::NONE);
  }

  static inline const std::string kManager = "/devices/fake/controller_manager/"; /**< services */
  std::uint8_t hardware_state_{kActive}; /**< of the fake hardware */
  bool slow_{false};                     /**< it changes only by answer() */
  bool refuses_{false};                  /**< it does not become active */
  bool refuses_controllers_{false};      /**< no controller becomes active */
  bool keeps_controllers_{false};        /**< no controller becomes inactive */
  bool stuck_{false};                    /**< there is a second hardware, which never changes */
  std::optional<std::string> ended_;     /**< how the last order ended */
  bool changed_{false};                  /**< whether it changed something */
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_; /**< has the services and the hardware */
  rclcpp::Service<ListHardware>::SharedPtr list_;   /**< lists the hardware */
  rclcpp::Service<SetState>::SharedPtr state_;      /**< changes it */
  std::optional<std::pair<std::shared_ptr<rmw_request_id_t>, std::uint8_t>>
    asked_;                                                 /**< a change that is not done yet */
  rclcpp::Service<ListControllers>::SharedPtr controllers_; /**< lists the controllers */
  rclcpp::Service<Switch>::SharedPtr switch_;               /**< changes them */
  std::vector<controller_manager_msgs::msg::ControllerState> loaded_; /**< its controllers */
  Names did_;                                /**< what was changed, in order */
  std::unique_ptr<DeviceHardware> hardware_; /**< what is tested */
  horus_common::Executor executor_;          /**< spins the node */
};

TEST_F(DeviceHardwareTest, TheActuatorsGoOffAndTheMeasuringGoesOn)
{
  start(kActive, SwitchState::ON);
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_OFF), "");
  EXPECT_TRUE(changed_);
  EXPECT_EQ(
    did_, (Names{"deactivate safety_controller", "deactivate gravity", "hardware without power"}));
  expect(SwitchState::ACTUATORS_OFF, "");
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_OFF), "");
  EXPECT_FALSE(changed_);
}

TEST_F(DeviceHardwareTest, TheActuatorsGoOffAlsoWhenTheControllersDoNot)
{
  start(kActive, SwitchState::ON);
  keeps_controllers_ = true;
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_OFF), "");
  EXPECT_EQ(did_, Names{"hardware without power"});
  expect(SwitchState::ACTUATORS_OFF, "");
  /* and no power comes back while they keep what they commanded before */
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_ON), "its controllers cannot be deactivated: ");
  EXPECT_TRUE(did_.empty() || did_ == Names{"hardware without power"});
  expect(SwitchState::ACTUATORS_OFF, "");
}

TEST_F(DeviceHardwareTest, HardwareThatStaysOnDoesNotKeepTheRestOn)
{
  stuck_ = true;
  start(kActive, SwitchState::ON);
  EXPECT_EQ(result(SwitchOrder::OFF), "the hardware 'stuck' cannot be switched off");
  EXPECT_EQ(did_.back(), "hardware off");
  EXPECT_EQ(hardware_state_, kClosed);
}

TEST_F(DeviceHardwareTest, TheActuatorsGoOnBeforeTheControllers)
{
  start(kInactive, SwitchState::ACTUATORS_OFF);
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_ON), "");
  EXPECT_EQ(did_, (Names{"hardware on", "activate safety_controller"}));
  expect(SwitchState::ON, "");
}

TEST_F(DeviceHardwareTest, WithoutItsControllersNoActuatorGoesOn)
{
  loaded_.erase(loaded_.begin() + 1);
  start(kInactive, SwitchState::ACTUATORS_OFF);
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_ON), "its controller safety_controller is not loaded");
  EXPECT_FALSE(changed_);
  EXPECT_TRUE(did_.empty());
}

TEST_F(DeviceHardwareTest, ActuatorsThatDoNotComeOnAreOffAgain)
{
  start(kInactive, SwitchState::ACTUATORS_OFF);
  refuses_controllers_ = true;
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_ON), "its controllers cannot be activated: ");
  EXPECT_EQ(did_, (Names{"hardware on", "hardware without power"}));
  expect(SwitchState::ACTUATORS_OFF, "");
}

TEST_F(DeviceHardwareTest, AfterAFailureTheControllersReadThePoseAgain)
{
  /* the controllers above the hardware still run, and keep the pose of before */
  start(kActive, SwitchState::ON);
  hardware_state_ = kInactive;
  hardware_->look();
  expect(SwitchState::ON, "the hardware 'fake' is inactive");
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_TRUE(changed_);
  EXPECT_EQ(
    did_, (Names{
            "deactivate safety_controller", "deactivate gravity", "hardware on",
            "activate safety_controller"}));
  expect(SwitchState::ON, "");
}

TEST_F(DeviceHardwareTest, ALostLinkIsOpenedFirst)
{
  start(kActive, SwitchState::ON);
  hardware_state_ = kClosed;
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_EQ(did_.front(), "hardware without power");
  expect(SwitchState::ON, "");
}

TEST_F(DeviceHardwareTest, AResetStartsASafetyControllerThatIsOff)
{
  start(kActive, SwitchState::ON);
  loaded_[1].state = "inactive";
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_EQ(did_, Names{"activate safety_controller"}); /* the hardware works: it is left alone */
}

TEST_F(DeviceHardwareTest, AResetOfADeviceThatWorksChangesNothing)
{
  start(kActive, SwitchState::ON);
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_FALSE(changed_);
  EXPECT_TRUE(did_.empty());
}

TEST_F(DeviceHardwareTest, AResetGivesNoPowerToADeviceWithoutIt)
{
  start(kInactive, SwitchState::ACTUATORS_OFF);
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_FALSE(changed_);
  hardware_state_ = kClosed; /* its link is lost */
  hardware_->look();
  expect(SwitchState::ACTUATORS_OFF, "the hardware 'fake' is unconfigured");
  loaded_[0].state = "inactive";
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_EQ(did_, (Names{"hardware without power", "activate joint_state_broadcaster"}));
  expect(SwitchState::ACTUATORS_OFF, "");
}

TEST_F(DeviceHardwareTest, AResetDoesNotSwitchOnWhatIsOff)
{
  start(kClosed, SwitchState::OFF);
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_OFF), "");
  EXPECT_FALSE(changed_);
  EXPECT_EQ(result(SwitchOrder::ACTUATORS_ON), "the device is switched off");
  EXPECT_TRUE(did_.empty());
  expect(SwitchState::OFF, "");
}

TEST_F(DeviceHardwareTest, SwitchedOnItIsConnectedWithoutPower)
{
  start(kClosed, SwitchState::OFF);
  EXPECT_EQ(result(SwitchOrder::ON), "");
  EXPECT_EQ(did_, (Names{"hardware without power", "activate joint_state_broadcaster"}));
  expect(SwitchState::ACTUATORS_OFF, "");
  EXPECT_EQ(result(SwitchOrder::OFF), "");
  EXPECT_EQ(did_, (Names{"deactivate joint_state_broadcaster", "hardware off"}));
  expect(SwitchState::OFF, "");
}

TEST_F(DeviceHardwareTest, SwitchedOnItGetsPowerWhenTheSetupSaysSo)
{
  start(kClosed, SwitchState::OFF, true);
  EXPECT_EQ(result(SwitchOrder::ON), "");
  EXPECT_EQ(
    did_, (Names{
            "hardware without power", "hardware on", "activate safety_controller",
            "activate joint_state_broadcaster"}));
  expect(SwitchState::ON, "");
}

TEST_F(DeviceHardwareTest, WhatCannotBeSwitchedOnIsOffAgain)
{
  start(kClosed, SwitchState::OFF, true);
  refuses_ = true;
  EXPECT_EQ(result(SwitchOrder::ON), "the hardware 'fake' cannot be activated");
  EXPECT_EQ(did_.back(), "hardware off");
  expect(SwitchState::OFF, "");
}

TEST_F(DeviceHardwareTest, AResetThatFailsLeavesNoActuatorsOnAndCanBeTriedAgain)
{
  start(kActive, SwitchState::ON);
  hardware_state_ = kInactive;
  refuses_controllers_ = true;
  EXPECT_EQ(result(SwitchOrder::RECOVER), "its controllers cannot be activated: ");
  EXPECT_EQ(did_.back(), "hardware without power");
  expect(
    SwitchState::ON, "the hardware 'fake' is inactive"); /* it failed: that is no actuators off */
  refuses_controllers_ = false;
  EXPECT_EQ(result(SwitchOrder::RECOVER), "");
  expect(SwitchState::ON, "");
}

TEST_F(DeviceHardwareTest, ActuatorsThatComeOnAfterTheEmergencyStopGoOffAgain)
{
  for (const auto order : {SwitchOrder::ACTUATORS_ON, SwitchOrder::RECOVER}) {
    slow_ = false;
    hardware_.reset();
    start(kInactive, SwitchState::ACTUATORS_OFF);
    if (order == SwitchOrder::RECOVER) {
      EXPECT_EQ(result(SwitchOrder::ACTUATORS_ON), "");
      hardware_state_ = kInactive;
    }
    slow_ = true;
    ask(order);
    ASSERT_TRUE(spinUntil([this]() { return asked_.has_value(); }));
    hardware_->halt("pressed");
    executor_.spin_some(std::chrono::milliseconds(100));
    EXPECT_FALSE(ended_.has_value()); /* the actuators are on their way: it is not over */
    slow_ = false;
    answer(); /* they are on */
    ASSERT_TRUE(spinUntil([this]() { return ended_.has_value(); }));
    EXPECT_EQ(*ended_, "pressed");
    EXPECT_EQ(did_.back(), "hardware without power");
    EXPECT_EQ(hardware_state_, kInactive);
  }
}

TEST_F(DeviceHardwareTest, TheActuatorsCanBeSwitchedOffWhileTheyStart)
{
  start(kActive, SwitchState::ON);
  hardware_state_ = kInactive;
  slow_ = true;
  ask(SwitchOrder::RECOVER);
  ASSERT_TRUE(spinUntil([this]() { return asked_.has_value(); }));
  std::optional<std::string> off;
  hardware_->ask(
    SwitchOrder::ACTUATORS_OFF, [&off](const std::string & problem, bool) { off = problem; });
  EXPECT_EQ(ended_.value_or("nothing"), "another request took its place");
  slow_ = false;
  answer();
  ASSERT_TRUE(spinUntil([&off]() { return off.has_value(); }));
  EXPECT_EQ(*off, "");
  EXPECT_EQ(hardware_state_, kInactive);
  expect(SwitchState::ACTUATORS_OFF, "");
}

TEST_F(DeviceHardwareTest, AHaltDoesNotTouchActuatorsThatWereOn)
{
  start(kActive, SwitchState::ON);
  ask(SwitchOrder::RECOVER);
  hardware_->halt("pressed");
  EXPECT_EQ(ended_.value_or("nothing"), "pressed");
  executor_.spin_some(std::chrono::milliseconds(200));
  EXPECT_TRUE(did_.empty());
  hardware_->halt("again"); /* there is nothing to halt */
  expect(SwitchState::ON, "");
}

TEST_F(DeviceHardwareTest, SaysThatItsProgramEnded)
{
  start(kActive, SwitchState::ON);
  const std::string ended = "its program (ros2_control_node) ended: start the setup again";
  list_.reset();
  ASSERT_TRUE(spinUntil([this]() {
    hardware_->watch();
    return !hardware_->problem().empty();
  }));
  EXPECT_EQ(hardware_->problem(), ended);
  EXPECT_EQ(result(SwitchOrder::RECOVER), ended);
  EXPECT_FALSE(changed_);
}

TEST_F(DeviceHardwareTest, WhatIsAskedWhenItsProgramEndsIsAnswered)
{
  start(kInactive, SwitchState::ACTUATORS_OFF);
  slow_ = true;
  ask(SwitchOrder::ACTUATORS_ON);
  ASSERT_TRUE(spinUntil([this]() { return asked_.has_value(); }));
  list_.reset();
  ASSERT_TRUE(spinUntil([this]() {
    hardware_->watch();
    return ended_.has_value();
  }));
  EXPECT_EQ(*ended_, "its program (ros2_control_node) ended: start the setup again");
}

TEST_F(DeviceHardwareTest, WithoutAControllerManagerItSaysSo)
{
  list_.reset();
  hardware_ =
    std::make_unique<DeviceHardware>(*node_, Names{"safety_controller"}, false, 3.0, []() {});
  EXPECT_EQ(result(SwitchOrder::ON), "its controller manager does not answer");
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
