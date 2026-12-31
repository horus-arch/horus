/**
 * @file test_loop.cpp
 * @brief The safety controller in its control loop, with a supervisor and a behavior: what each command is at the start,
 *        while the device moves, after a stop and without the controller, what stops the device, and what it says.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <new>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "horus_control/safety_controller/safety_controller.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rcutils/logging.h"

namespace
{

thread_local bool g_counts = false; /**< this thread is in the control loop now */
thread_local int g_allocations = 0; /**< how often it took memory there */

}  // namespace

/**
 * @brief Take memory, and count it in the control loop.
 * @param size  Bytes.
 * @return The memory.
 */
[[gnu::noinline]] void * operator new(std::size_t size)
{
  g_allocations += g_counts ? 1 : 0;
  if (void * memory = std::malloc(size)) {
    return memory;
  }
  throw std::bad_alloc();
}

/** @brief Give memory back. @param memory From operator new. */
[[gnu::noinline]] void operator delete(void * memory) noexcept
{
  std::free(memory);
}

/** @brief Give memory back. @param memory From operator new. @param size Not used. */
[[gnu::noinline]] void operator delete(void * memory, std::size_t /*size*/) noexcept
{
  std::free(memory);
}

namespace
{

using controller_interface::return_type;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using horus_msgs::msg::SafetyState;
using horus_msgs::msg::SupervisorState;
using lifecycle_msgs::msg::State;
using Commands = control_msgs::msg::DynamicJointState; /**< also the reference */
using Values = std::map<std::string, double>;          /**< of commands, by name */

/** A hip with a position, a gain and a torque, and a knee in torque with a gain. */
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
      <command_interface name="effort"/>
      <state_interface name="position"/>
      <state_interface name="effort"/>
    </joint>
    <joint name="right_knee_sagittal">
      <command_interface name="effort"/>
      <command_interface name="stiffness"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
    </joint>
  </ros2_control>
</robot>)";

const char kHip[] = "right_hip_sagittal/position";                /**< a command and a state */
const char kHipGain[] = "right_hip_sagittal/stiffness";           /**< a command */
const char kHipEffort[] = "right_hip_sagittal/effort";            /**< a command and a state */
const char kKnee[] = "right_knee_sagittal/position";              /**< a state */
const char kKneeGain[] = "right_knee_sagittal/stiffness";         /**< a command */
const char kKneeEffort[] = "right_knee_sagittal/effort";          /**< a command and a state */
const char kSpace[] = "/devices/exo";                             /**< where the controller is */
constexpr double kCycle = 0.002;                                  /**< of the control loop [s] */
constexpr double kClose = 1e-9;                                   /**< two values are the same */
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< a sensor says nothing */

/** @brief A device, and the safety controller in command of it. */
class LoopTest : public ::testing::Test
{
protected:
  /** @brief Be the supervisor, the behavior, and who listens. */
  void SetUp() override
  {
    test_ = std::make_shared<rclcpp::Node>("test", kSpace);
    mode_ = test_->create_publisher<SupervisorState>("/horus/supervisor/state", 10);
    reference_ = test_->create_publisher<Commands>("safety_controller/reference", 10);
    said_ = test_->create_subscription<DiagnosticArray>(
      "/diagnostics", 10, [this](const DiagnosticArray & msg) {
        errors_ += msg.status.front().level == DiagnosticStatus::ERROR;
        ++reports_;
      });
    state_sub_ = test_->create_subscription<SafetyState>(
      "safety_controller/state", 10, [this](const SafetyState & msg) { state_ = msg; });
    written_sub_ = test_->create_subscription<Commands>(
      "safety_controller/commands", 10, [this](const Commands & msg) { written_.push_back(msg); });
    executor_.add_node(test_);
  }

  /**
   * @brief Configure the controller, with a gain before the command of its joint.
   * @param more  Settings that replace those here, or come on top.
   */
  void start(const std::map<std::string, rclcpp::ParameterValue> & more = {})
  {
    std::map<std::string, rclcpp::ParameterValue> settings{
      {"commands", rclcpp::ParameterValue(
                     std::vector<std::string>{kKneeGain, kHip, kKneeEffort, kHipGain, kHipEffort})},
      {std::string(kHip) + ".on_stop", rclcpp::ParameterValue("keep")},
      {std::string(kHipGain) + ".on_idle", rclcpp::ParameterValue(80.0)},
      {std::string(kHipGain) + ".on_stop", rclcpp::ParameterValue(20)}, /* as `20` in a file */
      {std::string(kHipGain) + ".min", rclcpp::ParameterValue(10.0)},
      {std::string(kHipGain) + ".max", rclcpp::ParameterValue(100.0)},
      {std::string(kHipEffort) + ".on_stop", rclcpp::ParameterValue(0.0)},
      {std::string(kKneeEffort) + ".on_stop", rclcpp::ParameterValue(0.0)},
      {std::string(kKneeEffort) + ".rate", rclcpp::ParameterValue(1000.0)},
      {std::string(kKneeGain) + ".on_stop", rclcpp::ParameterValue("keep")},
      {std::string(kKneeGain) + ".min", rclcpp::ParameterValue(5.0)},
      {std::string(kKneeGain) + ".max", rclcpp::ParameterValue(100.0)}};
    for (const auto & [name, value] : more) {
      settings[name] = value;
    }
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "safety_controller";
    params.node_namespace = kSpace;
    params.robot_description = robot_;
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    std::vector<rclcpp::Parameter> given;
    for (const auto & [name, value] : settings) {
      given.emplace_back(name, value);
    }
    params.node_options = rclcpp::NodeOptions().parameter_overrides(given);
    ASSERT_EQ(controller_.init(params), return_type::OK);
    ASSERT_EQ(controller_.configure().id(), State::PRIMARY_STATE_INACTIVE);
    above_ = controller_.export_reference_interfaces();
    for (const auto & name : controller_.command_interface_configuration().names) {
      commands_[name] = std::make_shared<hardware_interface::CommandInterface>(describe(name));
    }
    for (const auto & name : controller_.state_interface_configuration().names) {
      states_[name] = std::make_shared<hardware_interface::StateInterface>(describe(name));
      set(name, 0.0);
    }
    executor_.add_node(controller_.get_node()->get_node_base_interface());
  }

  /** Describe an interface. @param name As `<joint>/<interface>`. @return Its description. */
  static hardware_interface::InterfaceDescription describe(const std::string & name)
  {
    const auto slash = name.find('/');
    hardware_interface::InterfaceInfo info;
    info.name = name.substr(slash + 1);
    info.data_type = "double";
    return {name.substr(0, slash), info};
  }

  /** @brief Switch the controller on. @return The state that it is in then. */
  std::uint8_t on()
  {
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (const auto & name : controller_.command_interface_configuration().names) {
      commands.emplace_back(commands_[name], nullptr);
    }
    for (const auto & name : controller_.state_interface_configuration().names) {
      states.emplace_back(states_[name], nullptr);
    }
    controller_.assign_interfaces(std::move(commands), std::move(states));
    const auto state = controller_.get_node()->activate().id();
    if (state != State::PRIMARY_STATE_ACTIVE) {
      controller_.release_interfaces();
    }
    return state;
  }

  /** @brief Switch it off. */
  void off()
  {
    controller_.get_node()->deactivate();
    controller_.release_interfaces();
  }

  /** @brief Run one cycle of the control loop. */
  void cycle()
  {
    const rclcpp::Time time(0);
    const auto period = rclcpp::Duration::from_seconds(kCycle);
    g_counts = true;
    controller_.update(time, period);
    g_counts = false;
  }

  /**
   * @brief Be the supervisor, and a behavior.
   * @param mode    Of the supervisor.
   * @param values  What the behavior wants; none: it says that it ended.
   * @param cycles  How long.
   */
  void play(std::uint8_t mode, const Values & values = {}, int cycles = 60)
  {
    SupervisorState state;
    state.mode = mode;
    state.may_move = {"exo"};
    Commands reference;
    for (const auto & [name, value] : values) {
      const auto slash = name.find('/');
      reference.joint_names.push_back(name.substr(0, slash));
      control_msgs::msg::InterfaceValue given;
      given.interface_names = {name.substr(slash + 1)};
      given.values = {value};
      reference.interface_values.push_back(given);
    }
    for (int i = 0; i < cycles; ++i) {
      mode_->publish(state);
      reference_->publish(reference);
      executor_.spin_some();
      cycle();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

  /**
   * @brief Play until the first cycle in which a command changes.
   * @param name    Of the command.
   * @param mode    Of the supervisor.
   * @param values  What the behavior wants.
   */
  void until(const std::string & name, std::uint8_t mode, const Values & values = {})
  {
    const double before = command(name);
    for (int i = 0; i < 100 && command(name) == before; ++i) {
      play(mode, values, 1);
    }
  }

  /** Move the device. @param values What the behavior wants. */
  void move(const Values & values)
  {
    play(SupervisorState::MODE_RUN);
    play(SupervisorState::MODE_RUN, values);
  }

  /** Be a sensor. @param name Of the state. @param value What it measures. */
  void set(const std::string & name, double value)
  {
    ASSERT_TRUE(states_.at(name)->set_value(value));
  }

  /** Read a command. @param name Its name. @return What the hardware gets. */
  double command(const std::string & name) { return commands_.at(name)->get_optional().value(); }

  /** @brief The last message of ~/commands. @return Its values, by the name of the command. */
  Values written() const
  {
    Values values;
    const auto & msg = written_.back();
    for (std::size_t i = 0; i < msg.joint_names.size(); ++i) {
      const auto & value = msg.interface_values[i];
      values[msg.joint_names[i] + "/" + value.interface_names.at(0)] = value.values.at(0);
    }
    return values;
  }

  std::map<std::string, hardware_interface::CommandInterface::SharedPtr>
    commands_; /**< of the device, by name */
  std::map<std::string, hardware_interface::StateInterface::SharedPtr>
    states_; /**< of the device, by name */
  std::vector<hardware_interface::CommandInterface::SharedPtr>
    above_;                   /**< where a controller above writes, in the order of the commands */
  std::string robot_{kRobot}; /**< the device */
  horus_control::SafetyController controller_;             /**< what is tested */
  rclcpp::executors::SingleThreadedExecutor executor_;     /**< of its node and the test */
  rclcpp::Node::SharedPtr test_;                           /**< the supervisor and the behavior */
  rclcpp::Publisher<SupervisorState>::SharedPtr mode_;     /**< the state of the supervisor */
  rclcpp::Publisher<Commands>::SharedPtr reference_;       /**< what the behavior wants */
  rclcpp::Subscription<DiagnosticArray>::SharedPtr said_;  /**< what the controller reports */
  rclcpp::Subscription<SafetyState>::SharedPtr state_sub_; /**< its state */
  rclcpp::Subscription<Commands>::SharedPtr written_sub_;  /**< what it wrote to the device */
  SafetyState state_;                                      /**< the last one */
  std::vector<Commands> written_;                          /**< all of them */
  int errors_{0};                                          /**< how many reports were errors */
  int reports_{0};                                         /**< how many there were */
};

}  // namespace

TEST_F(LoopTest, AJointWithoutAPositionStopsOnlyThisStart)
{
  start();
  set(kHip, kNaN);
  EXPECT_EQ(on(), State::PRIMARY_STATE_INACTIVE); /* not unconfigured: nobody configures it again */
  set(kHip, 0.3);
  EXPECT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_NEAR(command(kHip), 0.3, kClose);
}

TEST_F(LoopTest, AtTheStartNothingMoves)
{
  start({{std::string(kKneeEffort) + ".on_idle", rclcpp::ParameterValue("keep")}});
  set(kHip, 0.3);
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  for (int i = 0; i < 2; ++i) {
    EXPECT_NEAR(command(kHip), 0.3, kClose);        /* where the joint is */
    EXPECT_NEAR(command(kHipGain), 80.0, kClose);   /* its number */
    EXPECT_NEAR(command(kKneeEffort), 0.0, kClose); /* nothing was commanded yet */
    EXPECT_NEAR(command(kKneeGain), 5.0, kClose);   /* the value of its range closest to zero */
    cycle();
  }
}

TEST_F(LoopTest, EveryCommandOfAJointFollowsAndRestsByItself)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  move({{kHip, 0.1}, {kHipGain, 60.0}, {kHipEffort, 12.0}, {kKneeEffort, 30.0}, {kKneeGain, 40.0}});
  EXPECT_NEAR(command(kHip), 0.1, kClose);
  EXPECT_NEAR(command(kHipGain), 60.0, kClose);
  EXPECT_NEAR(command(kHipEffort), 12.0, kClose);
  EXPECT_NEAR(command(kKneeEffort), 30.0, kClose);
  EXPECT_NEAR(command(kKneeGain), 40.0, kClose);
  set(kHip, 0.1);
  /* the behavior goes on without some of them */
  play(SupervisorState::MODE_RUN, {{kHip, 0.1}});
  EXPECT_NEAR(command(kHipGain), 80.0, kClose);
  EXPECT_NEAR(command(kKneeEffort), 0.0, kClose);
  EXPECT_NEAR(command(kKneeGain), 40.0, kClose);
}

TEST_F(LoopTest, AStopActsInTheSameCycleAlsoWithARate)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  move({{kHip, 0.1}, {kKneeEffort, 40.0}, {kKneeGain, 40.0}});
  EXPECT_NEAR(command(kKneeEffort), 40.0, kClose);
  set(kHip, 0.1);
  until(kHipGain, SupervisorState::MODE_EMERGENCY_STOP, {{kHip, 0.5}, {kKneeEffort, 40.0}});
  EXPECT_NEAR(command(kKneeEffort), 0.0, kClose); /* its rate would leave 38 Nm */
  EXPECT_NEAR(command(kHipGain), 20.0, kClose);
  EXPECT_NEAR(command(kKneeGain), 40.0, kClose);
  EXPECT_NEAR(command(kHip), 0.1, kClose);
  play(SupervisorState::MODE_STANDBY); /* the reset */
  EXPECT_NEAR(command(kHipGain), 80.0, kClose);
}

TEST_F(LoopTest, APositionGoesOnFromWhereItsJointIs)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  move({{kHip, 0.2}});
  EXPECT_NEAR(command(kHip), 0.2, kClose);
  set(kHip, 0.17); /* a little lower, by its weight: the command stays */
  play(SupervisorState::MODE_EMERGENCY_STOP);
  EXPECT_NEAR(command(kHip), 0.2, kClose);

  set(kHip, 0.0); /* with weak gains the leg came down */
  play(SupervisorState::MODE_STANDBY);
  EXPECT_NEAR(command(kHip), 0.0, kClose);
  set(kHip, -0.2); /* and somebody moved it since */
  play(SupervisorState::MODE_RUN);
  EXPECT_NEAR(command(kHip), 0.0, kClose);
  until(kHip, SupervisorState::MODE_RUN, {{kHip, 0.2}});
  EXPECT_LT(command(kHip), -0.18); /* the next behavior begins there, and not where it was */

  move({{kHip, 0.2}});
  set(kHip, 0.1); /* a push at the moment of the stop */
  until(kHipGain, SupervisorState::MODE_EMERGENCY_STOP);
  EXPECT_NEAR(command(kHip), 0.1, kClose);
}

TEST_F(LoopTest, WithoutTheControllerACommandDoesWhatAStopDoes)
{
  start({{std::string(kHipEffort) + ".on_stop", rclcpp::ParameterValue("keep")}});
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  move({{kHip, 0.1}, {kHipGain, 60.0}, {kHipEffort, 12.0}, {kKneeEffort, 40.0}, {kKneeGain, 40.0}});
  set(kHip, 0.1);
  off();
  EXPECT_NEAR(command(kHip), 0.1, kClose);
  EXPECT_NEAR(command(kHipGain), 20.0, kClose);
  EXPECT_NEAR(command(kKneeEffort), 0.0, kClose);
  EXPECT_NEAR(command(kHipEffort), 0.0, kClose); /* `keep` would push a joint that nobody watches */
  EXPECT_NEAR(command(kKneeGain), 40.0, kClose);
  /* later it starts from nothing again */
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  set(kHip, 0.12);
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_NEAR(command(kHip), 0.12, kClose);
  EXPECT_NEAR(command(kHipEffort), 0.0, kClose);
  EXPECT_NEAR(command(kKneeGain), 5.0, kClose);
}

TEST_F(LoopTest, ASwitchOfAControllerAboveChangesNoValueThatIsKept)
{
  start({{std::string(kKneeEffort) + ".on_stop", rclcpp::ParameterValue("keep")}});
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  move({{kHip, 0.1}, {kHipGain, 60.0}, {kKneeEffort, 40.0}, {kKneeGain, 40.0}});
  set(kHip, 0.08);                 /* it hangs a little lower */
  play(SupervisorState::MODE_RUN); /* the behavior ended */
  off();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE); /* in the same cycle */
  for (int i = 0; i < 2; ++i) {
    EXPECT_NEAR(command(kKneeEffort), 40.0, kClose);
    EXPECT_NEAR(command(kKneeGain), 40.0, kClose);
    EXPECT_NEAR(command(kHip), 0.1, kClose); /* it does not go lower with every switch */
    EXPECT_NEAR(command(kHipGain), 80.0, kClose);
    cycle();
  }
}

TEST_F(LoopTest, WithoutTheControllerThatMovedItTheDeviceStops)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  play(SupervisorState::MODE_RUN);
  ASSERT_TRUE(above_[2]->set_value(5.0)); /* the torque of the knee */
  play(SupervisorState::MODE_RUN, {{kKneeGain, 40.0}}, 40);
  EXPECT_NEAR(command(kKneeEffort), 5.0, kClose);
  /* it failed: ros2_control switches both off, and this one on again */
  off();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_NEAR(command(kHipGain), 20.0, kClose); /* on_stop */
  play(SupervisorState::MODE_RUN, {{kKneeEffort, 5.0}, {kKneeGain, 40.0}});
  EXPECT_NEAR(command(kKneeEffort), 0.0, kClose);
  EXPECT_EQ(state_.state, SafetyState::STATE_STOP);
  EXPECT_EQ(
    state_.reason,
    "stopped: the controller above gives no command for right_knee_sagittal any more");
}

TEST_F(LoopTest, ATorqueThatStaysTooHighStopsAlsoAJointInPosition)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  set(kHipEffort, 60.0); /* the limit is 50 Nm */
  play(SupervisorState::MODE_STANDBY);
  EXPECT_EQ(state_.reason, "idle"); /* somebody pushes a device that does not move */
  set(kHipEffort, 54.0);            /* a tenth more is allowed */
  move({{kHip, 0.1}});
  EXPECT_EQ(state_.reason, "following the reference");
  set(kHipEffort, -56.0);
  play(SupervisorState::MODE_RUN, {{kHip, 0.1}});
  EXPECT_EQ(state_.state, SafetyState::STATE_STOP);
  EXPECT_EQ(state_.reason, "stopped: right_hip_sagittal has too much torque");
}

TEST_F(LoopTest, AJointInTorqueStopsBehindTheLimitOfTheSubject)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  const auto limit = controller_.get_node()->set_parameter(
    rclcpp::Parameter(std::string(kKnee) + ".subject_max", 1.0));
  ASSERT_TRUE(limit.successful) << limit.reason;
  set(kKnee, 0.9);
  move({{kKneeEffort, 10.0}});
  set(kKnee, 1.04);
  play(SupervisorState::MODE_RUN, {{kKneeEffort, 10.0}});
  EXPECT_EQ(state_.reason, "following the reference"); /* inside the tolerance */
  set(kKnee, 1.08);
  play(SupervisorState::MODE_RUN, {{kKneeEffort, 10.0}});
  EXPECT_EQ(state_.reason, "stopped: right_knee_sagittal left its range");
  EXPECT_NEAR(command(kKneeEffort), 0.0, kClose);
}

TEST_F(LoopTest, SaysWhatItWroteToTheDeviceInEveryState)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  play(SupervisorState::MODE_STANDBY, {}, 100);
  /* 0.2 s of the control loop: one in five cycles, and one may be left out while another is sent */
  EXPECT_GE(written_.size(), 15U);
  EXPECT_LE(written_.size(), 21U);
  ASSERT_FALSE(written_.empty());
  EXPECT_EQ(
    written(),
    (Values{
      {kKneeGain, 5.0}, {kHip, 0.0}, {kKneeEffort, 0.0}, {kHipGain, 80.0}, {kHipEffort, 0.0}}));

  move({{kKneeEffort, 500.0}, {kKneeGain, 40.0}});
  EXPECT_EQ(written()[kKneeEffort], 50.0); /* what was written, not what was wanted */
  EXPECT_EQ(written()[kKneeGain], 40.0);
  play(SupervisorState::MODE_EMERGENCY_STOP);
  EXPECT_EQ(written()[kKneeEffort], 0.0);
}

TEST_F(LoopTest, AJointWithoutAMeasuredTorqueIsNamedInTheLog)
{
  static std::string said;
  const auto listen = [](
                        const rcutils_log_location_t *, int, const char *,
                        rcutils_time_point_value_t, const char * format, va_list * args) {
    char line[256];
    std::vsnprintf(line, sizeof(line), format, *args);
    said += line;
    said += '\n';
  };
  const std::string torque = R"(<state_interface name="effort"/>)";
  robot_.erase(
    robot_.rfind(torque), torque.size()); /* the one of the knee, which has two commands */
  const auto before = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(listen);
  start();
  rcutils_logging_set_output_handler(before);
  const std::string line =
    "right_knee_sagittal: its torque is not measured, so too much of it stops nothing\n";
  ASSERT_NE(said.find(line), std::string::npos) << said;
  EXPECT_EQ(said.find(line, said.find(line) + 1), std::string::npos) << said; /* once */
  EXPECT_EQ(said.find("right_hip_sagittal: its torque"), std::string::npos) << said;
}

TEST_F(LoopTest, TheControlLoopTakesNoMemory)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  g_allocations = 0;
  move({{kHip, 0.1}, {kHipGain, 60.0}, {kKneeEffort, 40.0}});
  play(SupervisorState::MODE_RUN);
  play(SupervisorState::MODE_EMERGENCY_STOP, {{kHip, 0.1}});
  EXPECT_EQ(g_allocations, 0);
  g_counts = true;
  (void)controller_.state_interface_configuration(); /* it makes a list: that is seen */
  g_counts = false;
  EXPECT_GT(g_allocations, 0);
}

TEST_F(LoopTest, AReportThatComesLateIsNoFault)
{
  start();
  ASSERT_EQ(on(), State::PRIMARY_STATE_ACTIVE);
  /* the timer has 50 ms: called 40 ms late, it comes again 10 ms later, with no cycle between */
  const auto start = std::chrono::steady_clock::now();
  for (int i = 1; i <= 10; ++i) {
    cycle();
    for (const int at : {90, 101}) {
      std::this_thread::sleep_until(start + std::chrono::milliseconds(100 * (i - 1) + at));
      executor_.spin_some();
    }
  }
  EXPECT_GT(reports_, 5);
  EXPECT_EQ(errors_, 0);
  for (int i = 0; i < 4; ++i) { /* the loop stands still */
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    executor_.spin_some();
  }
  EXPECT_GT(errors_, 0);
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
