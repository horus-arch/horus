/**
 * @file safety_controller.cpp
 * @brief The ros2_control side of the safety controller.
 */

#include "horus_control/safety_controller/safety_controller.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/component_parser.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace horus_control
{

using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;
using diagnostic_msgs::msg::DiagnosticStatus;
using horus_msgs::msg::SupervisorState;

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< no value */
constexpr int kWarnPeriod = 1000;               /**< between equal warnings [ms] */
constexpr double kPublish = 0.01;               /**< between two messages of ~/commands [s] */
constexpr std::chrono::milliseconds kJudge{40}; /**< a control loop is late after this time */
constexpr double kRestart =
  0.02; /**< a controller above is switched: this one is off for a cycle, not for longer [s] */
static_assert(
  static_cast<int>(SafetyState::State::IDLE) == horus_msgs::msg::SafetyState::STATE_IDLE &&
    static_cast<int>(SafetyState::State::PASS) == horus_msgs::msg::SafetyState::STATE_PASS &&
    static_cast<int>(SafetyState::State::STOP) == horus_msgs::msg::SafetyState::STATE_STOP,
  "the numbers of horus_msgs/SafetyState");

/**
 * @brief What the state of the supervisor allows a device.
 * @param state   From the supervisor.
 * @param device  Name of the device.
 * @return The meaning for that device. It may move in a mode with motion, when the supervisor lists it. An
 *   unknown mode allows no motion.
 */
Supervisor meaning(const SupervisorState & state, const std::string & device)
{
  switch (state.mode) {
    case SupervisorState::MODE_RUN:
    case SupervisorState::MODE_RECOVERY:
      return std::find(state.may_move.begin(), state.may_move.end(), device) != state.may_move.end()
               ? Supervisor::MOTION
               : Supervisor::NO_MOTION;
    case SupervisorState::MODE_EMERGENCY_STOP:
      return Supervisor::EMERGENCY_STOP;
    default:
      return Supervisor::NO_MOTION;
  }
}

const std::string kRange = ".range"; /**< the parameter of a command that says its range */

/**
 * @brief The positions that nobody commands, but that have a range all the same.
 * @param commands  Of the settings, each `<name>/<interface>`.
 * @return `<joint>/position`, once for each joint that has a velocity or an effort and no position among them.
 */
std::vector<std::string> watchedOf(const std::vector<std::string> & commands)
{
  std::vector<std::string> watched;
  const auto has = [](const std::vector<std::string> & names, const std::string & name) {
    return std::find(names.begin(), names.end(), name) != names.end();
  };
  for (const auto & command : commands) {
    const auto slash = command.rfind('/');
    const std::string interface = slash == std::string::npos ? "" : command.substr(slash + 1);
    const std::string position = command.substr(0, slash) + "/position";
    if (
      (interface == "velocity" || interface == "effort") && !has(commands, position) &&
      !has(watched, position)) {
      watched.push_back(position);
    }
  }
  return watched;
}

/**
 * @brief Text of a number, from which the same number is read again.
 * @param value  A parameter.
 * @return The text, none when the parameter is not a number.
 */
std::optional<std::string> numberText(const rclcpp::ParameterValue & value)
{
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return std::to_string(value.get<std::int64_t>());
  }
  if (value.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return std::nullopt;
  }
  std::array<char, 32> text{};
  const auto end = std::to_chars(text.data(), text.data() + text.size(), value.get<double>()).ptr;
  return std::string(text.data(), end);
}

/**
 * @brief Text of a state, for people.
 * @param state   What the device does.
 * @param reason  Why it stopped.
 * @param joint   The joint that broke a rule, for such a reason.
 * @return For example "stopped: the reference was lost".
 */
std::string text(SafetyState::State state, Reason reason, const std::string & joint)
{
  if (state == SafetyState::State::IDLE) {
    return "idle";
  }
  if (state == SafetyState::State::PASS) {
    return "following the reference";
  }
  switch (reason) {
    case Reason::REFERENCE_LOST:
      return "stopped: the reference was lost";
    case Reason::SUPERVISOR_LOST:
      return "stopped: the supervisor was lost";
    case Reason::OUT_OF_RANGE:
      return "stopped: " + joint + " left its range";
    case Reason::TOO_FAST:
      return "stopped: " + joint + " moved too fast";
    case Reason::TOO_MUCH_TORQUE:
      return "stopped: " + joint + " has too much torque";
    case Reason::UNKNOWN:
      return "stopped: the position of " + joint + " is not known any more";
    case Reason::COMMAND_LOST:
      return "stopped: the controller above gives no command for " + joint + " any more";
    default:
      return "stopped: emergency stop";
  }
}

}  // namespace

CallbackReturn SafetyController::on_init()
{
  try {
    /* `watched` follows from the commands, so nobody writes it, and nobody can forget a joint there. The listener
     * finds it declared, and declares what belongs to each. */
    const auto node = get_node();
    std::vector<std::string> commands;
    const auto & written = node->get_node_parameters_interface()->get_parameter_overrides();
    if (const auto found = written.find("commands"); found != written.end()) {
      commands = found->second.get<std::vector<std::string>>();
    }
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    node->declare_parameter("watched", watchedOf(commands), fixed, true);
    /* on_stop and on_idle are a word or a number, and a parameter has one type: a number is declared as its text */
    for (const auto & command : commands) {
      for (const auto & name : {command + ".on_stop", command + ".on_idle"}) {
        const auto found = written.find(name);
        const auto number = found == written.end() ? std::nullopt : numberText(found->second);
        if (number) {
          node->declare_parameter(name, *number, fixed, true);
        }
      }
    }
    listener_ = std::make_shared<safety_controller::ParamListener>(get_node());
    params_ = listener_->get_params();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  /* It runs in every cycle of the control loop, so no controller is faster. A controller that is given no rate
   * has the rate of the loop; the loop rate itself is not known here, so any rate is refused. */
  const auto & given = get_node()->get_node_parameters_interface()->get_parameter_overrides();
  const auto rate = given.find("update_rate");
  if (rate != given.end() && rate->second.get<std::int64_t>() != 0) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "the safety controller runs in every cycle of the control loop: leave out its update_rate");
    return CallbackReturn::ERROR;
  }
  const auto async = given.find("is_async");
  if (async != given.end() && async->second.get<bool>()) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "the safety controller runs in every cycle of the control loop: it cannot be is_async");
    return CallbackReturn::ERROR;
  }
  /* The commands and the description are read only, so the limits of the subject have one place each, and one
   * range, from here on. A joint may be measured a little outside its range, and a calibration may find that. */
  Described described;
  try {
    described = describe();
  } catch (const std::exception &) {
    described = Described{}; /* on_configure says it, and refuses to go on */
  }
  const auto & commands = described.commands;
  std::vector<SubjectLimits::Place> places;
  std::vector<rclcpp::Parameter> ranges; /* for who gives limits: nobody else knows them all */
  const auto known = [&ranges](const std::string & name, double least, double most) {
    ranges.emplace_back(name + kRange, std::vector<double>{least, most});
  };
  for (std::size_t i = 0; i < params_.commands.size(); ++i) {
    const auto & row = params_.commands_map.at(params_.commands[i]);
    SubjectLimits::Place place{params_.commands[i], 0.0, 0.0, row.subject_min, row.subject_max};
    if (i < commands.size()) {
      const auto & command = commands[i];
      const double more = command.position ? params_.range_tolerance : 0.0;
      place.lowest = command.range.min - more;
      place.highest = command.range.max + more;
      known(place.name, command.range.min, command.range.max);
      for (const auto & number : {command.on_idle, command.on_stop}) {
        if (number && !command.position) { /* a position only goes as far as the subject takes */
          place.numbers.push_back(*number);
        }
      }
    }
    places.push_back(place);
  }
  /* after them the positions of the joints that are commanded otherwise */
  for (const auto & name : params_.watched) {
    const auto & row = params_.watched_map.at(name);
    SubjectLimits::Place place{name, 0.0, 0.0, row.subject_min, row.subject_max};
    const auto joint = described.limits.find(name.substr(0, name.rfind('/')));
    if (joint != described.limits.end() && joint->second.has_position_limits) {
      place.lowest = joint->second.min_position - params_.range_tolerance;
      place.highest = joint->second.max_position + params_.range_tolerance;
      known(name, joint->second.min_position, joint->second.max_position);
    }
    places.push_back(place);
  }
  subject_.configure(places);
  get_node()->set_parameters(ranges);
  const auto parameters = get_node()->get_node_parameters_interface();
  check_limits_ = parameters->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changed) {
      rcl_interfaces::msg::SetParametersResult result;
      result.reason = subject_.check(changed);
      for (const auto & one : changed) {
        const auto & name = one.get_name();
        if (name.size() > kRange.size() && name.substr(name.size() - kRange.size()) == kRange) {
          result.reason = name + " is no setting: the controller fills it";
        }
      }
      result.successful = result.reason.empty();
      return result;
    });
  take_limits_ = parameters->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & changed) { subject_.take(changed); });
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration SafetyController::command_interface_configuration() const
{
  return InterfaceConfiguration{interface_configuration_type::INDIVIDUAL, params_.commands};
}

InterfaceConfiguration SafetyController::state_interface_configuration() const
{
  /* The positions and torques of the joints: readCommands gives each its place here. */
  return InterfaceConfiguration{interface_configuration_type::INDIVIDUAL, states_};
}

CallbackReturn SafetyController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto node = get_node();
  params_ = listener_->get_params();
  if (!readCommands()) {
    return CallbackReturn::ERROR;
  }
  const std::size_t count = commands_.size();
  command_.assign(count, 0.0);
  left_at_.reset();
  values_.assign(count, kNaN);
  references_.configure(count, params_.reference_timeout);
  reference_.set(ReferenceData{std::vector<double>(count, kNaN), false, received_, ends_received_});
  count_ = received_;
  ends_ = ends_received_;
  supervisor_ = Supervisor::NONE;
  cycles_ = 0;
  shown_cycles_ = 0;
  safety_.configure(params_.reference_timeout, params_.supervisor_timeout);
  /* the device is the last part of the namespace: `exo` for /devices/exo/safety_controller */
  const std::string space = node->get_namespace();
  device_ = space.substr(space.rfind('/') + 1);

  reference_sub_ = node->create_subscription<control_msgs::msg::DynamicJointState>(
    "~/reference", rclcpp::QoS(10).reliable(),
    [this](const control_msgs::msg::DynamicJointState & msg) { onReference(msg); });
  supervisor_sub_ = node->create_subscription<SupervisorState>(
    "/horus/supervisor/state", rclcpp::QoS(10).reliable(), [this](const SupervisorState & msg) {
      const Supervisor meant = meaning(msg, device_);
      if (msg.started != started_) {
        started_ = msg.started;
        new_supervisor_ = true; /* before supervisor_: see readInputs() */
        stop_shown_ = false;
      }
      if (meant == Supervisor::EMERGENCY_STOP) {
        stop_shown_ = true;
      }
      supervisor_ = meant;
    });
  emergency_stop_sub_ = node->create_subscription<horus_msgs::msg::EmergencyStop>(
    "/horus/supervisor/estop", rclcpp::QoS(10).reliable(),
    [this](const horus_msgs::msg::EmergencyStop & msg) {
      if (msg.pressed) {
        stop_shown_ = false;
        emergency_stop_ = true;
      }
    });
  diagnostics_pub_ =
    node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  state_pub_ = node->create_publisher<horus_msgs::msg::SafetyState>("~/state", rclcpp::QoS(10));
  diagnostics_timer_ =
    node->create_wall_timer(std::chrono::milliseconds(50), [this]() { publishDiagnostics(); });
  written_pub_ =
    std::make_unique<realtime_tools::RealtimePublisher<control_msgs::msg::DynamicJointState>>(
      node->create_publisher<control_msgs::msg::DynamicJointState>("~/commands", rclcpp::QoS(10)));
  /* the message gets its size here: the control loop only writes numbers into it */
  written_pub_->lock();
  for (const auto & command : commands_) {
    control_msgs::msg::InterfaceValue value;
    value.interface_names = {command.name.substr(command.owner.size() + 1)};
    value.values = {kNaN};
    written_pub_->msg_.joint_names.push_back(command.owner);
    written_pub_->msg_.interface_values.push_back(value);
  }
  written_pub_->unlock();
  return CallbackReturn::SUCCESS;
}

SafetyController::Described SafetyController::describe()
{
  const auto node = get_node();
  Described result;
  /* A number of a command that the settings may leave out: then it is not a number. */
  const auto given = [](double value) {
    return std::isnan(value) ? std::nullopt : std::optional<double>(value);
  };
  /* get_hard_joint_limits() is empty unless ros2_control enforces the limits itself */
  for (const auto & hardware :
       hardware_interface::parse_control_resources_from_urdf(get_robot_description())) {
    result.limits.insert(hardware.limits.begin(), hardware.limits.end());
    for (const auto & joint : hardware.joints) {
      for (const auto & state : joint.state_interfaces) {
        result.measured.insert(joint.name + "/" + state.name);
      }
    }
  }
  std::vector<CommandSetting> settings;
  for (const auto & name : params_.commands) {
    /* a setting with a wrong name would be left out without a word, and the range would be wider */
    for (const auto & written : node->get_node_parameters_interface()->get_parameter_overrides()) {
      if (written.first.compare(0, name.size() + 1, name + ".") != 0) {
        continue;
      }
      const std::string setting = written.first.substr(name.size() + 1);
      if (setting == kSubjectMax || setting == kSubjectMin) {
        throw std::invalid_argument(
          name + "." + setting +
          " belongs to the subject: the calibration of the device writes it");
      }
      static const std::set<std::string> kKnown{"on_stop", "on_idle", "min", "max", "rate"};
      if (kKnown.count(setting) == 0) {
        throw std::invalid_argument(name + " has no setting " + setting);
      }
    }
    const auto & row = params_.commands_map.at(name);
    settings.push_back(
      {name, row.on_stop, given(row.min), given(row.max), row.on_idle, given(row.rate)});
  }
  for (const auto & name : params_.watched) {
    for (const auto & written : node->get_node_parameters_interface()->get_parameter_overrides()) {
      if (written.first.compare(0, name.size() + 1, name + ".") == 0) {
        throw std::invalid_argument(
          written.first +
          ": the position of this joint is not commanded, and its range belongs to the subject");
      }
    }
  }
  result.commands = makeCommands(settings, result.limits, params_.return_speed);
  return result;
}

bool SafetyController::readCommands()
{
  const auto node = get_node();
  Described described;
  try {
    described = describe();
    commands_ = described.commands;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "commands: %s", e.what());
    commands_.clear();
    return false;
  }
  index_.clear();
  states_.clear();
  positions_.clear();
  efforts_.clear();
  position_.assign(commands_.size(), 0);
  std::vector<MonitoredJoint> joints;
  std::vector<double> torques;
  std::set<std::string> unmeasured; /* joints with a limit of the torque, and no torque */
  /* A joint with more than one command, such as a position and a gain, is read and watched once. */
  const auto reads = [this](const std::string & name) {
    const auto found = std::find(states_.begin(), states_.end(), name);
    const bool first = found == states_.end();
    const auto place = static_cast<std::size_t>(found - states_.begin());
    if (first) {
      states_.push_back(name);
    }
    return std::make_pair(place, first);
  };
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    const auto & command = commands_[i];
    index_[command.name] = i;
    if (const auto warning = command.warning(); !warning.empty()) {
      RCLCPP_WARN(node->get_logger(), "commands: %s", warning.c_str());
    }
    const auto found = described.limits.find(command.owner);
    if (found == described.limits.end()) {
      continue; /* no joint */
    }
    const auto & limit = found->second;
    const std::string position = command.owner + "/position";
    if (command.position || described.measured.count(position) > 0) {
      const auto [place, first] = reads(position);
      position_[i] = place;
      if (first) {
        MonitoredJoint joint;
        if (limit.has_position_limits) {
          joint.min = limit.min_position;
          joint.max = limit.max_position;
        }
        if (limit.has_velocity_limits && limit.max_velocity > 0.0) {
          joint.speed = limit.max_velocity;
        }
        joints.push_back(joint);
        positions_.push_back({i, place, subject_.find(position), {joint.min, joint.max}});
      }
    }
    if (!limit.has_effort_limits || limit.max_effort <= 0.0) {
      continue;
    }
    const std::string effort = command.owner + "/effort";
    if (described.measured.count(effort) > 0) {
      const auto [place, first] = reads(effort);
      if (first) {
        torques.push_back(limit.max_effort);
        efforts_.push_back({i, place, 0, {}});
      }
    } else {
      unmeasured.insert(command.owner);
    }
  }
  for (const auto & joint : unmeasured) {
    RCLCPP_WARN(
      node->get_logger(), "%s: its torque is not measured, so too much of it stops nothing",
      joint.c_str());
  }
  joint_monitor_.configure(
    joints, params_.range_tolerance, params_.speed_tolerance, params_.position_timeout);
  effort_monitor_.configure(torques, params_.effort_tolerance, params_.effort_timeout);
  measured_.assign(positions_.size(), kNaN);
  torques_.assign(efforts_.size(), kNaN);
  return true;
}

double SafetyController::read(std::size_t place) const
{
  return state_interfaces_[place].get_optional().value_or(kNaN);
}

CallbackReturn SafetyController::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  /* When a controller above is switched, or fails, ros2_control switches this one off and on in one cycle. The
   * device goes on as it was, with one exception: without the controller that moved it, it stops. */
  const double away = left_at_ ? (get_node()->now() - *left_at_).seconds() : -1.0;
  const bool restarted = away >= 0.0 && away < kRestart;
  left_at_.reset();
  const auto lost = restarted ? references_.given() : std::nullopt;
  if (lost && safety_.state() == SafetyState::State::PASS) {
    shown_joint_ = *lost;
  }
  safety_.activate(lost.has_value());
  const bool stopped = safety_.state() == SafetyState::State::STOP;
  for (std::size_t i = 0; i < command_.size(); ++i) {
    const auto & command = commands_[i];
    if (command.position) {
      const double measured = read(position_[i]);
      if (!std::isfinite(measured)) {
        RCLCPP_ERROR(
          get_node()->get_logger(), "the position of %s is not known", command.owner.c_str());
        return CallbackReturn::FAILURE; /* not ERROR: then nothing could activate it again */
      }
      command_[i] =
        restarted ? command.from(command_[i], measured, params_.keep_tolerance) : measured;
    } else {
      /* what `keep` keeps: the value from before the switch. Else nothing was commanded yet: the one closest to zero */
      const double last =
        restarted ? command_[i] : std::clamp(0.0, command.range.min, command.range.max);
      command_[i] = (stopped ? command.on_stop : command.on_idle).value_or(last);
    }
    (void)command_interfaces_[i].set_value(command_[i]);
  }
  std::fill(values_.begin(), values_.end(), kNaN);
  references_.start();
  references_.clear();
  due_ = 0.0;

  /* What arrived while the controller was not active is old, except an emergency stop. That one is over too
   * when the supervisor showed it after the press and has left it since: it was reset while this device was
   * switched off. One that the supervisor has not shown stays. */
  const Supervisor last = supervisor_;
  if (last != Supervisor::EMERGENCY_STOP) {
    supervisor_ = Supervisor::NONE;
  }
  if (stop_shown_ && last != Supervisor::EMERGENCY_STOP && last != Supervisor::NONE) {
    emergency_stop_ = false;
  }
  (void)reference_.try_get([this](const ReferenceData & data) {
    count_ = data.count;
    ends_ = data.ends;
  });
  return CallbackReturn::SUCCESS;
}

CallbackReturn SafetyController::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  for (std::size_t i = 0; i < command_.size(); ++i) {
    const auto & command = commands_[i];
    double value = command_[i]; /* it stays in command_, for when this is only a switch above */
    if (command.position) {
      value = command.from(value, read(position_[i]), params_.keep_tolerance);
    } else if (command.on_stop) {
      value = *command.on_stop;
    } else if (command.pushes) {
      value = 0.0; /* from now on nobody watches the joint */
    }
    (void)command_interfaces_[i].set_value(value);
  }
  left_at_ = get_node()->now();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
SafetyController::on_export_reference_interfaces_list()
{
  return references_.offer(get_node()->get_name(), params_.commands);
}

bool SafetyController::on_set_chained_mode(bool /*chained_mode*/)
{
  return true;
}

void SafetyController::onReference(const control_msgs::msg::DynamicJointState & msg)
{
  auto & clock = *get_node()->get_clock();
  const auto logger = get_node()->get_logger();
  ReferenceData data{std::vector<double>(commands_.size(), kNaN), msg.joint_names.empty(), 0, 0};
  if (msg.joint_names.size() != msg.interface_values.size()) {
    RCLCPP_WARN_THROTTLE(logger, clock, kWarnPeriod, "reference ignored: names without values");
    return;
  }
  for (std::size_t i = 0; i < msg.joint_names.size(); ++i) {
    const auto & given = msg.interface_values[i];
    if (given.interface_names.size() != given.values.size()) {
      RCLCPP_WARN_THROTTLE(
        logger, clock, kWarnPeriod, "reference ignored: %s has interfaces without values",
        msg.joint_names[i].c_str());
      return;
    }
    for (std::size_t j = 0; j < given.values.size(); ++j) {
      const std::string name = msg.joint_names[i] + "/" + given.interface_names[j];
      const auto command = index_.find(name);
      if (command == index_.end() || !std::isfinite(given.values[j])) {
        RCLCPP_WARN_THROTTLE(
          logger, clock, kWarnPeriod, "reference ignored: %s",
          (command == index_.end() ? "there is no command " + name
                                   : name + " is not a finite value")
            .c_str());
        return;
      }
      data.values[command->second] = given.values[j];
    }
  }
  data.count = ++received_;
  if (data.end) {
    ++ends_received_;
  }
  data.ends = ends_received_;
  reference_.set(data);
}

SafetyInputs SafetyController::readInputs(double period)
{
  SafetyInputs inputs;
  inputs.period = period;
  inputs.supervisor = supervisor_.exchange(Supervisor::NONE);
  inputs.new_supervisor =
    new_supervisor_.exchange(false); /* after it: its first mode comes with this */
  inputs.emergency_stop = emergency_stop_.exchange(false);
  /* if the box is busy, the message is read in the next cycle */
  (void)reference_.try_get([this, &inputs](const ReferenceData & data) {
    if (data.ends != ends_) {
      /* An end comes first, also when a value arrived right after it and took its place in the box: a
       * command that the next movement leaves out must not keep the value of the movement that ended.
       * That value is read in the next cycle. */
      ends_ = data.ends;
      inputs.reference = Reference::END;
      if (data.end) {
        count_ = data.count;
      }
    } else if (data.count != count_) {
      count_ = data.count;
      inputs.reference = data.end ? Reference::END : Reference::VALUE;
      std::copy(data.values.begin(), data.values.end(), values_.begin());
    }
  });
  return inputs;
}

void SafetyController::look()
{
  for (std::size_t k = 0; k < positions_.size(); ++k) {
    const auto & joint = positions_[k];
    measured_[k] = read(joint.state);
    const auto left = joint.range.within(subject_.min(joint.subject), subject_.max(joint.subject));
    joint_monitor_.range(k, left.min, left.max);
  }
}

void SafetyController::begin(SafetyState::State state)
{
  for (std::size_t i = 0; i < command_.size(); ++i) {
    if (commands_[i].position) {
      command_[i] = commands_[i].from(command_[i], read(position_[i]), params_.keep_tolerance);
    }
  }
  if (state == SafetyState::State::PASS) {
    look();
    joint_monitor_.start(measured_);
    effort_monitor_.start();
    references_.start();
    (void)references_.read(0.0); /* none can be silent already */
  }
}

Reason SafetyController::watch(double period)
{
  look();
  if (const auto broken = joint_monitor_.update(measured_, period); broken.reason != Reason::NONE) {
    shown_joint_ = positions_[broken.index].command;
    return broken.reason;
  }
  for (std::size_t k = 0; k < efforts_.size(); ++k) {
    torques_[k] = read(efforts_[k].state);
  }
  if (const auto strong = effort_monitor_.update(torques_, period)) {
    shown_joint_ = efforts_[*strong].command;
    return Reason::TOO_MUCH_TORQUE;
  }
  if (const auto silent = references_.read(period)) {
    shown_joint_ = *silent;
    return Reason::COMMAND_LOST;
  }
  return Reason::NONE;
}

return_type SafetyController::update_reference_from_subscribers(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  return return_type::OK;
}

return_type SafetyController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto before = safety_.state();
  auto inputs = readInputs(period.seconds());
  if (before == SafetyState::State::PASS) {
    inputs.broken = watch(period.seconds());
  }
  const auto state = safety_.update(inputs);
  if (state != before) {
    begin(state);
  }

  /* after a late cycle nothing moves the missed distance at once */
  const double step = std::min(period.seconds(), 2.0 / std::max(1U, get_update_rate()));
  for (std::size_t i = 0; i < command_.size(); ++i) {
    const auto & command = commands_[i];
    /* what a controller above computes wins; a command that nobody gives now rests */
    const double value = state != SafetyState::State::PASS     ? kNaN
                         : std::isfinite(references_.value(i)) ? references_.value(i)
                                                               : values_[i];
    const double least = subject_.min(i);
    const double most = subject_.max(i);
    if (std::isfinite(value)) {
      command_[i] = command.limit(value, command_[i], step, least, most);
    } else {
      const auto & number = state == SafetyState::State::STOP ? command.on_stop : command.on_idle;
      command_[i] = command.rest(number, command_[i], step, least, most);
    }
    (void)command_interfaces_[i].set_value(command_[i]);
  }
  references_.clear();
  publishCommands(time, period.seconds());

  shown_state_ = state;
  shown_reason_ = safety_.reason();
  shown_acknowledged_ = safety_.acknowledged();
  ++cycles_;
  return return_type::OK;
}

void SafetyController::publishCommands(const rclcpp::Time & time, double period)
{
  due_ -= period;
  if (due_ > 0.0) {
    return;
  }
  due_ = std::max(due_ + kPublish, 0.0); /* a late cycle is not made up for */
  if (written_pub_->trylock()) {         /* it is left out while the last one is still sent */
    auto & msg = written_pub_->msg_;
    msg.header.stamp = time;
    for (std::size_t i = 0; i < command_.size(); ++i) {
      msg.interface_values[i].values[0] = command_[i];
    }
    written_pub_->unlockAndPublish();
  }
}

void SafetyController::publishDiagnostics()
{
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = get_node()->now();
  DiagnosticStatus status;
  status.name = get_node()->get_fully_qualified_name();
  const std::size_t joint = shown_joint_;
  status.message = text(
    shown_state_, shown_reason_, joint < commands_.size() ? commands_[joint].owner : "a joint");
  const std::uint64_t cycles = cycles_;
  if (cycles == 0) {
    return; /* not started yet: that is not an error */
  }
  const auto now = std::chrono::steady_clock::now();
  if (cycles == shown_cycles_ && now - shown_at_ < kJudge) {
    return; /* the timer was late and came twice in a row: too early to say anything about the loop */
  }
  shown_at_ = now;
  if (cycles == shown_cycles_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "the control loop is not running";
  } else if (shown_state_ != SafetyState::State::STOP) {
    status.level = DiagnosticStatus::OK;
  } else {
    /* an error until the supervisor has stopped too; then it must not block the operator's reset */
    status.level = shown_acknowledged_ ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR;
  }
  const std::uint64_t shown_before = shown_cycles_;
  shown_cycles_ = cycles;
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
  if (cycles != shown_before) {
    horus_msgs::msg::SafetyState state;
    state.header.stamp = msg.header.stamp;
    state.state = static_cast<std::uint8_t>(shown_state_.load());
    state.reason = status.message;
    state_pub_->publish(state);
  }
}

}  // namespace horus_control

PLUGINLIB_EXPORT_CLASS(
  horus_control::SafetyController, controller_interface::ChainableControllerInterface)
