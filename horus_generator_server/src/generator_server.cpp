/**
 * @file generator_server.cpp
 * @brief Implementation of GeneratorServer.
 */

#include "horus_generator_server/generator_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <utility>
#include <vector>

#include "horus_common/shutdown.hpp"
#include "horus_generator_server/builtin_generators.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace horus_generator_server
{

using control_msgs::msg::DynamicJointState;
using horus_generator_core::JointCommands;
using horus_generator_core::JointStates;
using sensor_msgs::msg::JointState;

namespace
{

constexpr char kRobotIsSilent[] = "the robot does not publish joint_states"; /**< for people */
constexpr std::chrono::milliseconds kReport{100}; /**< between two reports */
constexpr int kEndSteps =
  2; /**< steps without a command after an end, so that the safety controller sees it */
constexpr char kPosition[] = "position"; /**< the quantity that says where a joint must be */

/**
 * @brief How long ago something was, on the real clock: a simulation may stand still.
 * @param then  When it was.
 * @return The time since [s].
 */
double since(std::chrono::steady_clock::time_point then)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - then).count();
}

/**
 * @brief A number for people.
 * @param value     The number.
 * @param decimals  How many digits after the point.
 * @return Its text.
 */
std::string text(double value, int decimals)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(decimals) << value;
  return stream.str();
}

/**
 * @brief Whether a list has a name.
 * @param names  The list.
 * @param name   The name.
 * @return True when it does.
 */
bool has(const std::vector<std::string> & names, const std::string & name)
{
  return std::find(names.begin(), names.end(), name) != names.end();
}

}  // namespace

GeneratorServer::GeneratorServer(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("generator_server", options),
  listener_(std::make_shared<generator_server::ParamListener>(
    get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params()),
  loader_("horus_generator_core", "horus_generator_core::Generator")
{
  speed_check_ =
    add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : parameters) {
        if (
          parameter.get_name() == "speed_scale" &&
          parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.reason = tooFast(parameter.as_double());
          result.successful = result.reason.empty();
        }
      }
      return result;
    });
}

GeneratorServer::~GeneratorServer()
{
  horus_common::awaitShutdown(get_node_base_interface()->get_context());
}

/* -- Lifecycle --------------------------------------------------------------------------------- */

GeneratorServer::CallbackReturn GeneratorServer::on_configure(const rclcpp_lifecycle::State &)
{
  const auto node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
  params_ = listener_->get_params();
  if (const auto problem = tooFast(params_.speed_scale); !problem.empty()) {
    RCLCPP_ERROR(get_logger(), "speed_scale: %s", problem.c_str());
    return CallbackReturn::FAILURE;
  }
  behaviors_.clear();
  for (const auto & name : params_.behaviors) {
    try {
      const auto generator = loader_.createSharedInstance(params_.behaviors_map.at(name).generator);
      generator->configure(node, name);
      behaviors_[name] = generator;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "behavior %s: %s", name.c_str(), e.what());
      behaviors_.clear();
      return CallbackReturn::FAILURE;
    }
  }
  if (!readControllers()) {
    behaviors_.clear();
    return CallbackReturn::FAILURE;
  }
  hardware_ = std::make_unique<DeviceHardware>(
    *this, params_.start_controllers, params_.power_at_start, params_.controller_timeout, [this]() {
      if (controllers_) {
        controllers_->refresh();
      }
    });

  reference_pub_ =
    create_publisher<DynamicJointState>("safety_controller/reference", rclcpp::QoS(10).reliable());
  diagnostics_pub_ =
    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  joints_sub_ = create_subscription<JointState>(
    "joint_states", rclcpp::QoS(1).best_effort(), [this](const JointState & msg) {
      const auto value = [](const std::vector<double> & values, std::size_t i) {
        return i < values.size() && std::isfinite(values[i]) ? values[i] : 0.0;
      };
      joints_at_ = std::chrono::steady_clock::now();
      for (std::size_t i = 0; i < std::min(msg.name.size(), msg.position.size()); ++i) {
        const auto & joint = msg.name[i];
        if (std::isfinite(msg.position[i])) {
          measured_.joints[joint] = {msg.position[i], value(msg.velocity, i), value(msg.effort, i)};
          position_at_[joint] = *joints_at_;
        } else if (
          position_at_.count(joint) == 0 || since(position_at_[joint]) > params_.position_timeout) {
          measured_.joints.erase(joint); /* its encoder failed: nothing may start from there */
        }
      }
    });
  safety_sub_ = create_subscription<SafetyState>(
    "safety_controller/state", rclcpp::QoS(1), [this](const SafetyState & msg) {
      safety_ = msg;
      safety_at_ = std::chrono::steady_clock::now();
    });
  /* everything else that the device reports, for the generators */
  values_sub_ = create_subscription<DynamicJointState>(
    "dynamic_joint_states", rclcpp::QoS(1).best_effort(), [this](const DynamicJointState & msg) {
      for (std::size_t i = 0; i < std::min(msg.joint_names.size(), msg.interface_values.size());
           ++i) {
        const auto & given = msg.interface_values[i];
        for (std::size_t j = 0; j < std::min(given.interface_names.size(), given.values.size());
             ++j) {
          measured_.values[msg.joint_names[i] + "/" + given.interface_names[j]] = given.values[j];
        }
      }
    });

  /* Both actions work the same way: accept while active, and let step() see a cancel. */
  const auto active = [this]() {
    return get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE
             ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
             : rclcpp_action::GoalResponse::REJECT;
  };
  const auto accept_cancel = [](const auto &) { return rclcpp_action::CancelResponse::ACCEPT; };
  behavior_server_ = rclcpp_action::create_server<ExecuteBehavior>(
    this, "~/execute_behavior",
    [this, active](const auto &, const std::shared_ptr<const ExecuteBehavior::Goal> & goal) {
      if (behaviors_.count(goal->behavior) == 0U) {
        RCLCPP_WARN(get_logger(), "there is no behavior '%s'", goal->behavior.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      if (
        !(goal->speed >= 0.0) || !std::isfinite(goal->speed) ||
        goal->inputs.size() != goal->values.size()) {
        RCLCPP_WARN(
          get_logger(), "%s: the speed is negative or no number, or an input has no value",
          goal->behavior.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      if (const auto problem = tooFast(goal->speed); !problem.empty()) {
        RCLCPP_WARN(get_logger(), "%s: %s", goal->behavior.c_str(), problem.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      return active();
    },
    accept_cancel, [this](const std::shared_ptr<BehaviorGoal> & goal) { startBehavior(goal); });
  trajectory_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
    this, "~/follow_joint_trajectory",
    [active](const auto &, const std::shared_ptr<const FollowJointTrajectory::Goal> &) {
      return active();
    },
    accept_cancel, [this](const std::shared_ptr<TrajectoryGoal> & goal) { startTrajectory(goal); });
  inputs_pub_ =
    create_publisher<BehaviorInputs>("~/inputs", rclcpp::QoS(1).reliable().transient_local());
  inputs_server_ = create_service<SetInputs>(
    "~/set_inputs",
    [this](
      const std::shared_ptr<SetInputs::Request> request,
      std::shared_ptr<SetInputs::Response> response) { setInputs(*request, *response); });
  finish_server_ = create_service<Trigger>(
    "~/finish", [this](
                  const std::shared_ptr<Trigger::Request> /*request*/,
                  std::shared_ptr<Trigger::Response> response) { finish(*response); });
  state_pub_ = create_publisher<DeviceState>("~/state", rclcpp::QoS(1));
  /* the answer comes when the switching ended, so the service does not send it by itself */
  switch_server_ = create_service<SwitchDevice>(
    "~/switch_device",
    [this](
      const std::shared_ptr<rmw_request_id_t> header,
      const std::shared_ptr<SwitchDevice::Request> request) { switchDevice(header, *request); });
  /* straight from the button: whoever asked for the switching may be gone */
  estop_sub_ = create_subscription<EmergencyStop>(
    "/horus/supervisor/estop", rclcpp::QoS(10).reliable(), [this](const EmergencyStop & msg) {
      if (msg.pressed) {
        hardware_->halt("the emergency stop was pressed");
      }
    });
  supervisor_sub_ = create_subscription<SupervisorState>(
    "/horus/supervisor/state", rclcpp::QoS(10).reliable(),
    [this](const SupervisorState & msg) { onSupervisor(msg); });
  return CallbackReturn::SUCCESS;
}

GeneratorServer::CallbackReturn GeneratorServer::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  publishInputs();
  stop_timer_ = StopTimer(params_.off_after_stop);
  report_timer_ = create_wall_timer(kReport, [this]() {
    switchOffAfterStop();
    report();
  });
  stepped_at_ = now();
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / params_.rate), [this]() { step(); });
  if (!controllers_->managed().empty()) {
    controllers_->forget();
    releaseControllers(); /* a server that died while a behavior ran left its controllers on */
  }
  controllers_->refresh();
  return CallbackReturn::SUCCESS;
}

GeneratorServer::CallbackReturn GeneratorServer::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  end(Outcome::ABORTED, "the generator server was deactivated");
  timer_.reset();
  report_timer_.reset();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

GeneratorServer::CallbackReturn GeneratorServer::on_cleanup(const rclcpp_lifecycle::State &)
{
  behavior_server_.reset();
  trajectory_server_.reset();
  inputs_server_.reset();
  finish_server_.reset();
  inputs_pub_.reset();
  joints_sub_.reset();
  values_sub_.reset();
  safety_sub_.reset();
  safety_at_.reset();
  reference_pub_.reset();
  diagnostics_pub_.reset();
  behaviors_.clear();
  measured_ = {};
  position_at_.clear();
  state_pub_.reset();
  switch_server_.reset();
  estop_sub_.reset();
  supervisor_sub_.reset();
  allowed_ = false;
  controllers_.reset();
  hardware_.reset();
  actuators_off_.clear();
  joints_at_.reset();
  outputs_.clear();
  return CallbackReturn::SUCCESS;
}

GeneratorServer::CallbackReturn GeneratorServer::on_error(const rclcpp_lifecycle::State & state)
{
  (void)on_deactivate(state);
  return on_cleanup(state);
}

std::string GeneratorServer::tooFast(double speed) const
{
  return speed <= params_.max_speed_scale
           ? ""
           : "the speed " + text(speed, 2) + " is above max_speed_scale, " +
               text(params_.max_speed_scale, 2);
}

bool GeneratorServer::readControllers()
{
  outputs_.clear();
  std::vector<std::string> managed;
  const auto take = [&](const std::string & who, const Cascade & cascade) {
    for (const auto & controller : cascade.controllers) {
      if (!has(managed, controller)) {
        managed.push_back(controller);
      }
    }
    if (cascade.output.empty()) {
      return true;
    }
    if (!has(cascade.controllers, cascade.output)) {
      RCLCPP_ERROR(
        get_logger(), "%s: its output %s is not one of its controllers", who.c_str(),
        cascade.output.c_str());
      return false;
    }
    if (outputs_.count(cascade.output) == 0) {
      outputs_[cascade.output] = create_publisher<control_msgs::msg::MultiDOFCommand>(
        cascade.output + "/reference", rclcpp::QoS(10).reliable());
    }
    return true;
  };
  bool good = take("the device", {params_.controllers, params_.output});
  for (const auto & name : params_.behaviors) {
    good = good && take("behavior " + name, cascadeOf(name));
  }
  controllers_ = std::make_unique<BehaviorControllers>(
    *this, std::move(managed), params_.controller_timeout, [this]() { checkWriters(); });
  controllers_->refresh();
  return good;
}

GeneratorServer::Cascade GeneratorServer::cascadeOf(const std::string & behavior) const
{
  const auto & given = params_.behaviors_map.at(behavior);
  if (given.output == kSafetyController) {
    return {given.controllers, ""};
  }
  if (given.controllers.empty() && given.output.empty()) {
    return {params_.controllers, params_.output};
  }
  return {given.controllers, given.output};
}

/* -- Goals ------------------------------------------------------------------------------------- */

void GeneratorServer::startBehavior(const std::shared_ptr<BehaviorGoal> & goal)
{
  auto movement = std::make_unique<Movement>();
  movement->name = goal->get_goal()->behavior;
  movement->generator = behaviors_.at(movement->name);
  movement->cascade = cascadeOf(movement->name);
  const auto & asked = *goal->get_goal();
  movement->speed = asked.speed > 0.0 ? asked.speed : 1.0;
  for (std::size_t i = 0; i < asked.inputs.size(); ++i) {
    movement->given[asked.inputs[i]] = asked.values[i];
  }
  movement->canceling = [goal]() { return goal->is_canceling(); };
  movement->feedback = [goal, context = get_node_base_interface()->get_context()](double progress) {
    auto feedback = std::make_shared<ExecuteBehavior::Feedback>();
    feedback->progress = static_cast<float>(progress);
    horus_common::sendUnlessShutdown(context, [&]() { goal->publish_feedback(feedback); });
  };
  movement->finish = [goal](Outcome outcome, const std::string & message) {
    auto result = std::make_shared<ExecuteBehavior::Result>();
    result->message = message;
    if (outcome == Outcome::SUCCEEDED) {
      goal->succeed(result);
    } else if (outcome == Outcome::CANCELED) {
      goal->canceled(result);
    } else {
      goal->abort(result);
    }
  };
  start(std::move(movement));
}

void GeneratorServer::startTrajectory(const std::shared_ptr<TrajectoryGoal> & goal)
{
  const auto finish = [goal](Outcome outcome, int code, const std::string & message) {
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = code;
    result->error_string = message;
    if (outcome == Outcome::SUCCEEDED) {
      goal->succeed(result);
    } else if (outcome == Outcome::CANCELED) {
      goal->canceled(result);
    } else {
      goal->abort(result);
    }
  };
  auto movement = std::make_unique<Movement>();
  movement->name = "trajectory";
  movement->cascade = {params_.controllers, params_.output};
  try {
    movement->generator = std::make_shared<Trajectory>(goal->get_goal()->trajectory);
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "trajectory refused: %s", e.what());
    finish(Outcome::ABORTED, FollowJointTrajectory::Result::INVALID_GOAL, e.what());
    return;
  }
  movement->canceling = [goal]() { return goal->is_canceling(); };
  movement->feedback = [](double) {};
  movement->finish = [finish](Outcome outcome, const std::string & message) {
    finish(
      outcome,
      outcome == Outcome::ABORTED ? FollowJointTrajectory::Result::GOAL_TOLERANCE_VIOLATED
                                  : FollowJointTrajectory::Result::SUCCESSFUL,
      message);
  };
  start(std::move(movement));
}

void GeneratorServer::start(std::unique_ptr<Movement> movement)
{
  try {
    const auto work = hardware_->work();
    if (hardware_->state() == SwitchState::OFF || work == DeviceHardware::Work::OFF) {
      throw std::runtime_error("the device is switched off");
    }
    if (
      hardware_->state() == SwitchState::ACTUATORS_OFF ||
      work == DeviceHardware::Work::ACTUATORS_OFF) {
      throw std::runtime_error("the actuators are off");
    }
    if (work == DeviceHardware::Work::START) {
      throw std::runtime_error("the device is being started");
    }
    /* the controllers that the behaviors name are switched by the server itself */
    if (!controllers_->known()) {
      throw std::runtime_error("the controllers of the device are not known yet");
    }
    if (!safety_at_) {
      throw std::runtime_error("the safety controller has not spoken yet");
    }
    const auto writer = controllers_->unnamedWriter(controllers_->managed());
    if (!writer.empty()) {
      throw std::runtime_error(
        "the controller " + writer + " is active and writes into the safety controller, and no " +
        "behavior names it");
    }
    if (!movement->cascade.output.empty()) {
      movement->output =
        CommandOutput(movement->cascade.output, controllers_->takes(movement->cascade.output));
    }
    const auto inputs = movement->generator->inputs();
    for (const auto & [input, value] : movement->given) {
      if (std::find(inputs.begin(), inputs.end(), input) == inputs.end() || !std::isfinite(value)) {
        throw std::invalid_argument(
          input + (std::isfinite(value) ? " is not an input of " + movement->name
                                        : ": its value is not a number"));
      }
      movement->generator->check(input, value);
    }
    /* from here on the movement that runs is changed when it has the same generator */
    movement->generator->start(jointsNow());
    for (const auto & [input, value] : movement->given) {
      movement->generator->set(input, value, 0.0);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "%s did not start: %s", movement->name.c_str(), e.what());
    movement->finish(Outcome::ABORTED, e.what());
    return;
  }
  /* the controllers of the old movement, when the new one needs the same: the same request, or none */
  std::optional<std::uint64_t> same_switch;
  if (movement_) {
    /* No end for the safety controller: the new movement goes on from the last command, and what only the old one
     * gave rests from its first step on. Two cases need an end that is seen before the new one begins: other
     * controllers, because their switch restarts the safety controller, and a rest, which the safety controller
     * may not follow any more. */
    auto before = movement_->cascade.controllers;
    auto after = movement->cascade.controllers;
    std::sort(before.begin(), before.end());
    std::sort(after.begin(), after.end());
    const bool same = before == after && movement_->cascade.output == movement->cascade.output;
    movement_->finish(Outcome::ABORTED, "replaced by " + movement->name);
    if (before == after) {
      same_switch = movement_->switching;
    }
    if (movement_->rest || !same) {
      sendEnd();
      wait_ = kEndSteps;
    }
    if (same) {
      movement->kept = movement_->output.stay(sent_);
    } else {
      commanded_.clear();
      sent_.clear();
    }
  } else {
    commanded_.clear();
    sent_.clear();
  }
  movement_ = std::move(movement);
  movement_->allowed = allowed_;
  movement_->inputs = movement_->generator->inputs();
  movement_->targets.assign(movement_->inputs.size(), std::numeric_limits<double>::quiet_NaN());
  for (std::size_t i = 0; i < movement_->inputs.size(); ++i) {
    const auto value = movement_->given.find(movement_->inputs[i]);
    if (value != movement_->given.end()) {
      movement_->targets[i] = value->second;
    }
  }
  publishInputs();
  RCLCPP_INFO(get_logger(), "%s", movement_->name.c_str());
  if (same_switch) {
    movement_->switching = *same_switch; /* nothing to switch, and no pause in the reference */
  } else if (!controllers_->managed().empty()) {
    movement_->switching = ++switches_;
  }
  if (movement_->switching == 0) {
    /* from the next answer on, a controller that it does not name ends it */
    movement_->checked_from = controllers_->asked() + 1;
    controllers_->refresh();
    return;
  }
  const auto id = movement_->switching;
  if (!same_switch) {
    controllers_->use(movement_->cascade.controllers, [this, id](const std::string & problem) {
      if (!movement_ || movement_->switching != id) {
        return; /* another movement replaced it */
      }
      if (problem.empty()) {
        movement_->switching = 0;
        movement_->checked_from = controllers_->asked() + 1;
        controllers_->refresh();
      } else {
        end(Outcome::ABORTED, problem);
      }
    });
  }
}

/* -- The movement ------------------------------------------------------------------------------ */

void GeneratorServer::step()
{
  const auto time = now();
  /* after a late step the joints do not move the missed distance at once */
  const double period = std::clamp((time - stepped_at_).seconds(), 0.0, 2.0 / params_.rate);
  stepped_at_ = time;
  if (!movement_) {
    return;
  }
  if (movement_->canceling()) {
    end(Outcome::CANCELED, "cancelled");
    return;
  }
  if (wait_ > 0 || movement_->switching != 0) {
    wait_ = std::max(0, wait_ - 1);
    return;
  }
  if (!joints_at_ || since(*joints_at_) > params_.joint_states_timeout) {
    end(Outcome::ABORTED, kRobotIsSilent);
    return;
  }
  const auto refusal = refused();
  if (!refusal.empty()) {
    end(Outcome::ABORTED, refusal);
    return;
  }
  if (movement_->generator->finished()) {
    end(Outcome::SUCCEEDED, "");
    return;
  }

  if (listener_->is_old(params_)) {
    params_ = listener_->get_params(); /* speed_scale changes while it runs */
  }
  JointCommands commands;
  try {
    commands =
      movement_->generator->update(measured_, period * params_.speed_scale * movement_->speed);
  } catch (const std::exception & e) {
    end(Outcome::ABORTED, e.what());
    return;
  }
  sent_ = CommandOutput::values(movement_->kept, commands);
  const auto last = std::exchange(commanded_, {});
  for (const auto * list : {&movement_->kept, &commands}) {
    for (const auto & command : *list) {
      if (command.quantity == kPosition) {
        const auto before = last.find(command.joint);
        const double velocity = before != last.end() && period > 0.0
                                  ? (command.value - before->second.position) / period
                                  : 0.0;
        commanded_[command.joint] = {command.value, velocity};
      }
    }
  }
  const auto missing = movement_->output.missing(sent_);
  if (!missing.empty()) {
    end(
      Outcome::ABORTED, movement_->name + " gives no " + missing + ", which " +
                          movement_->output.controller() + " needs");
    return;
  }
  send(commands);
  movement_->feedback(movement_->generator->progress());
}

void GeneratorServer::onSupervisor(const SupervisorState & msg)
{
  /* the device is the last part of the namespace: `exo` for /devices/exo/generator_server */
  const std::string space = get_namespace();
  const bool motion =
    msg.mode == SupervisorState::MODE_RUN || msg.mode == SupervisorState::MODE_RECOVERY;
  allowed_ = motion && has(msg.may_move, space.substr(space.rfind('/') + 1));
  emergency_stop_ = msg.mode == SupervisorState::MODE_EMERGENCY_STOP;
  if (!movement_ || movement_->rest) {
    return; /* a rest ends when the next movement begins */
  }
  if (allowed_) {
    movement_->allowed = true;
  } else if (movement_->allowed) { /* else it only came a little before its permission */
    const bool cancelled = movement_->canceling();
    end(
      cancelled ? Outcome::CANCELED : Outcome::ABORTED,
      cancelled ? "cancelled" : "the supervisor does not let it move any more");
  }
}

std::string GeneratorServer::refused()
{
  const bool speaks = safetySpeaks();
  if (!movement_->passed_at || (speaks && safety_.state == SafetyState::STATE_PASS)) {
    /* from the first step on: a stop or a mode may come at any time */
    movement_->passed_at = std::chrono::steady_clock::now();
  }
  return since(*movement_->passed_at) > params_.device_timeout
           ? "the safety controller does not let it reach the device: it is " +
               (speaks ? safety_.reason : std::string("silent"))
           : "";
}

void GeneratorServer::end(Outcome outcome, const std::string & message)
{
  if (!movement_) {
    return;
  }
  const auto movement = std::move(movement_);
  if (movement->rest) {
    RCLCPP_DEBUG(get_logger(), "the pose is not kept any more: %s", message.c_str());
  } else if (outcome == Outcome::ABORTED) {
    RCLCPP_WARN(get_logger(), "%s ended: %s", movement->name.c_str(), message.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "%s ended", movement->name.c_str());
  }
  wait_ = 0;
  if (outcome != Outcome::ABORTED && !movement->rest && rest(*movement)) {
    publishInputs();
    movement->finish(outcome, message);
    return;
  }
  sendEnd();
  commanded_.clear();
  sent_.clear();
  publishInputs();
  movement->finish(outcome, message);
  if (!controllers_->managed().empty()) {
    releaseControllers();
  }
}

bool GeneratorServer::rest(const Movement & last)
{
  auto commands = last.output.stay(sent_);
  if (last.switching != 0 || commands.empty()) {
    return false;
  }
  sent_ = CommandOutput::values({}, commands);
  commanded_.clear();
  for (const auto & command : commands) {
    if (command.quantity == kPosition) {
      commanded_[command.joint] = {command.value, 0.0, 0.0};
    }
  }
  movement_ = std::make_unique<Movement>();
  movement_->name = last.name;
  movement_->rest = true;
  movement_->generator = std::make_shared<Stay>(std::move(commands));
  movement_->canceling = []() { return false; };
  movement_->feedback = [](double) {};
  movement_->finish = [](Outcome, const std::string &) {};
  movement_->cascade = last.cascade;
  movement_->output = last.output;
  movement_->checked_from = last.checked_from;
  return true;
}

void GeneratorServer::releaseControllers()
{
  controllers_->use({}, [this](const std::string & problem) {
    if (!problem.empty()) {
      RCLCPP_ERROR(get_logger(), "%s", problem.c_str());
    }
  });
}

/* -- Inputs of the movement that runs ----------------------------------------------------------- */

void GeneratorServer::setInputs(const SetInputs::Request & request, SetInputs::Response & response)
{
  response.success = false;
  if (!movement_ || movement_->inputs.empty()) {
    response.message = "no behavior that takes inputs runs";
    return;
  }
  if (request.inputs.empty() || request.inputs.size() != request.values.size()) {
    response.message = "it needs inputs, and one value for each";
    return;
  }
  if (!std::isfinite(request.duration) || request.duration < 0.0) {
    response.message = "the duration cannot be negative";
    return;
  }
  /* all or none: what the generator would refuse is found before anything is set */
  std::vector<std::size_t> indices;
  for (std::size_t i = 0; i < request.inputs.size(); ++i) {
    const auto & inputs = movement_->inputs;
    const auto found = std::find(inputs.begin(), inputs.end(), request.inputs[i]);
    if (found == inputs.end()) {
      response.message = request.inputs[i] + " is not an input of " + movement_->name;
      return;
    }
    if (!std::isfinite(request.values[i])) {
      response.message = request.inputs[i] + ": its value is not a number";
      return;
    }
    try {
      movement_->generator->check(request.inputs[i], request.values[i]);
    } catch (const std::exception & e) {
      response.message = e.what();
      return;
    }
    indices.push_back(static_cast<std::size_t>(found - inputs.begin()));
  }
  try {
    for (std::size_t i = 0; i < request.inputs.size(); ++i) {
      movement_->generator->set(request.inputs[i], request.values[i], request.duration);
      movement_->targets[indices[i]] = request.values[i];
    }
  } catch (const std::exception & e) {
    response.message = e.what();
    publishInputs();
    return;
  }
  publishInputs();
  response.success = true;
}

void GeneratorServer::finish(Trigger::Response & response)
{
  response.success = false;
  if (!movement_ || movement_->rest) {
    response.message = "no behavior runs";
    return;
  }
  try {
    response.success = true;
    if (movement_->generator->finish()) {
      response.message = "it ends by itself";
      return;
    }
  } catch (const std::exception & e) {
    response.success = false;
    response.message = e.what();
    return;
  }
  response.message = "it ended";
  end(Outcome::SUCCEEDED, "");
}

void GeneratorServer::publishInputs()
{
  BehaviorInputs msg;
  if (movement_ && !movement_->inputs.empty()) {
    msg.behavior = movement_->name;
    msg.inputs = movement_->inputs;
    msg.targets = movement_->targets;
  }
  inputs_pub_->publish(msg);
}

/* -- Hardware and controllers of the device ----------------------------------------------------- */

void GeneratorServer::switchDevice(
  const std::shared_ptr<rmw_request_id_t> & header, const SwitchDevice::Request & request)
{
  const auto answer = [this, header](const std::string & problem, bool changed) {
    SwitchDevice::Response response;
    response.success = problem.empty();
    response.message = problem;
    response.changed = changed;
    report(); /* first, so that who asked finds the new state */
    switch_server_->send_response(*header, response);
  };
  static const std::map<std::uint8_t, std::pair<SwitchOrder, std::string>> kOrders{
    {SwitchDevice::Request::COMMAND_OFF, {SwitchOrder::OFF, "the device is switched off"}},
    {SwitchDevice::Request::COMMAND_ON, {SwitchOrder::ON, "the device is started again"}},
    {SwitchDevice::Request::COMMAND_RECOVER, {SwitchOrder::RECOVER, "the device is started again"}},
    {SwitchDevice::Request::COMMAND_ACTUATORS_OFF,
     {SwitchOrder::ACTUATORS_OFF, "the actuators are switched off"}},
    {SwitchDevice::Request::COMMAND_ACTUATORS_ON,
     {SwitchOrder::ACTUATORS_ON, "the actuators are switched on"}}};
  if (request.command == SwitchDevice::Request::COMMAND_GIVE_UP) {
    hardware_->halt("nobody waits for it any more");
    answer("", false);
    return;
  }
  const auto asked = kOrders.find(request.command);
  if (asked == kOrders.end()) {
    answer("there is no such command", false);
    return;
  }
  const auto order = asked->second.first;
  end(Outcome::ABORTED, asked->second.second);
  controllers_->forget(); /* this switches every controller */
  if (order != SwitchOrder::RECOVER) {
    actuators_off_.clear();
  }
  hardware_->ask(order, [this, answer, order](const std::string & problem, bool changed) {
    stop_timer_.restart(std::chrono::steady_clock::now());
    if (
      changed && problem.empty() && order != SwitchOrder::OFF &&
      order != SwitchOrder::ACTUATORS_OFF) {
      /* what its controllers said is of before: they speak again */
      safety_at_.reset();
      joints_at_.reset();
    }
    answer(problem, changed);
  });
}

void GeneratorServer::switchOffAfterStop()
{
  std::optional<bool> stopped;
  if (
    hardware_->state() == SwitchState::ON && hardware_->work() == DeviceHardware::Work::NONE &&
    safetySpeaks()) {
    const bool stop = safety_.state == SafetyState::STATE_STOP;
    if (stop || !emergency_stop_) { /* else it just started, and did not hear of the stop yet */
      stopped = stop;
    }
  }
  if (!stop_timer_.over(stopped, std::chrono::steady_clock::now())) {
    return;
  }
  const auto reason =
    "the actuators went off " + text(params_.off_after_stop, 1) + " s after the stop";
  end(Outcome::ABORTED, reason);
  controllers_->forget();
  hardware_->ask(SwitchOrder::ACTUATORS_OFF, [this, reason](const std::string & problem, bool) {
    if (problem.empty()) {
      RCLCPP_WARN(get_logger(), "%s", reason.c_str());
      actuators_off_ = reason;
    } else {
      RCLCPP_ERROR(get_logger(), "the actuators do not go off after the stop: %s", problem.c_str());
      stop_timer_.restart(std::chrono::steady_clock::now()); /* it tries again */
    }
  });
}

void GeneratorServer::checkWriters()
{
  if (
    !movement_ || movement_->switching != 0 || controllers_->answered() < movement_->checked_from) {
    return;
  }
  const auto writer = controllers_->unnamedWriter(movement_->cascade.controllers);
  if (!writer.empty()) {
    end(
      Outcome::ABORTED, "the controller " + writer + " became active and writes into the safety " +
                          "controller, and " + movement_->name + " does not name it");
  }
}

/* -- Joints ------------------------------------------------------------------------------------ */

bool GeneratorServer::jointsStopped() const
{
  return joints_at_ && since(*joints_at_) > params_.device_timeout;
}

bool GeneratorServer::safetySpeaks() const
{
  return safety_at_ && since(*safety_at_) < params_.device_timeout;
}

JointStates GeneratorServer::jointsNow() const
{
  if (!joints_at_ || jointsStopped()) {
    throw std::runtime_error(kRobotIsSilent);
  }
  auto joints = measured_.joints;
  for (const auto & [joint, command] : commanded_) {
    joints[joint] = command;
  }
  return joints;
}

GeneratorServer::DeviceState GeneratorServer::state() const
{
  DeviceState msg;
  msg.header.stamp = now();
  msg.behaviors = params_.behaviors;
  const auto say = [&msg](std::uint8_t state, const std::string & reason) {
    msg.state = state;
    msg.reason = reason;
    return msg;
  };
  switch (hardware_->work()) {
    case DeviceHardware::Work::OFF:
      return say(DeviceState::STATE_OFF, "it is being switched off");
    case DeviceHardware::Work::ACTUATORS_OFF:
      return say(DeviceState::STATE_STARTING, "its actuators are being switched off");
    case DeviceHardware::Work::START:
      return say(DeviceState::STATE_STARTING, "it is being started");
    case DeviceHardware::Work::NONE:
      break;
  }
  if (hardware_->state() == SwitchState::OFF) {
    return say(DeviceState::STATE_OFF, "switched off");
  }
  if (!hardware_->problem().empty()) {
    return say(DeviceState::STATE_FAILED, hardware_->problem());
  }
  if (hardware_->state() == SwitchState::UNKNOWN) {
    return say(DeviceState::STATE_STARTING, "its hardware is not known yet");
  }
  /* joint_states come also from a device without joints, empty: they say that its state is published */
  if (!controllers_->known() || !joints_at_) {
    return say(DeviceState::STATE_STARTING, "its controllers have not spoken yet");
  }
  if (jointsStopped()) {
    return say(DeviceState::STATE_FAILED, kRobotIsSilent);
  }
  /* also with the actuators off: they could not go on yet */
  for (const auto * names : {&params_.start_controllers, &params_.controllers}) {
    for (const auto & controller : *names) {
      if (!controllers_->loaded(controller)) {
        return say(
          DeviceState::STATE_STARTING, "its controller " + controller + " is not loaded yet");
      }
    }
  }
  if (hardware_->state() == SwitchState::ACTUATORS_OFF) {
    return say(
      DeviceState::STATE_ACTUATORS_OFF,
      actuators_off_.empty() ? "the actuators are off" : actuators_off_);
  }
  if (!safety_at_) {
    return say(DeviceState::STATE_STARTING, "its safety controller has not spoken yet");
  }
  if (!safetySpeaks()) {
    return say(DeviceState::STATE_FAILED, "its safety controller is silent");
  }
  if (safety_.state == SafetyState::STATE_STOP) {
    return say(DeviceState::STATE_STOPPED, safety_.reason);
  }
  if (movement_ && !movement_->rest) {
    msg.behavior = movement_->name;
    return say(DeviceState::STATE_MOVING, movement_->name);
  }
  return say(
    DeviceState::STATE_READY, movement_ ? "it stays where " + movement_->name + " ended" : "ready");
}

void GeneratorServer::report()
{
  hardware_->watch();
  const auto msg = state();
  state_pub_->publish(msg);
  if (msg.state == DeviceState::STATE_FAILED && hardware_->problem().empty()) {
    hardware_->look(); /* something is silent: a driver that failed by itself says nothing */
  }
  if (msg.state == DeviceState::STATE_STARTING) {
    controllers_->refresh(); /* one may be loaded without a message */
    return;                  /* it did not speak yet: that is no error */
  }
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  status.level = msg.state == DeviceState::STATE_FAILED
                   ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                   : diagnostic_msgs::msg::DiagnosticStatus::OK;
  status.message = msg.reason;
  diagnostic_msgs::msg::DiagnosticArray diagnostics;
  diagnostics.header.stamp = msg.header.stamp;
  diagnostics.status.push_back(status);
  diagnostics_pub_->publish(diagnostics);
}

void GeneratorServer::sendEnd()
{
  DynamicJointState msg;
  msg.header.stamp = now();
  reference_pub_->publish(msg);
  controllers_->settle(); /* no switch before it is seen */
}

void GeneratorServer::send(const JointCommands & commands)
{
  DynamicJointState msg;
  msg.header.stamp = now();
  const bool cascade = !movement_->output.isDirect() && !commands.empty();
  for (const auto & command : commands) {
    if (cascade && movement_->output.takes(command.joint, command.quantity)) {
      continue;
    }
    control_msgs::msg::InterfaceValue value;
    value.interface_names.push_back(command.quantity);
    value.values.push_back(command.value);
    msg.joint_names.push_back(command.joint);
    msg.interface_values.push_back(value);
  }
  if (commands.empty()) {
    /* a behavior whose values are set by hand, before the first is set: the names say that it lives */
    for (const auto & input : movement_->inputs) {
      msg.joint_names.push_back(input.substr(0, input.rfind('/')));
      msg.interface_values.emplace_back();
    }
  }
  if (cascade) {
    outputs_.at(movement_->output.controller())->publish(movement_->output.message(sent_));
    if (msg.joint_names.empty()) {
      /* names without values: the safety controller hears that the behavior lives, and an empty message
       * would be its end */
      for (const auto & dof : movement_->output.dofs()) {
        msg.joint_names.push_back(dof);
        msg.interface_values.emplace_back();
      }
    }
  }
  reference_pub_->publish(msg);
}

}  // namespace horus_generator_server

RCLCPP_COMPONENTS_REGISTER_NODE(horus_generator_server::GeneratorServer)
