/**
 * @file supervisor_node.cpp
 * @brief Implementation of SupervisorNode.
 */

#include "horus_supervisor/supervisor_node.hpp"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_supervisor
{

using diagnostic_msgs::msg::DiagnosticArray;
using horus_msgs::msg::CalibrationState;
using horus_msgs::msg::SessionState;
using horus_msgs::msg::SupervisorState;

namespace
{
constexpr std::chrono::milliseconds kPeriod{50}; /**< between two checks, and two messages */
constexpr double kExplainTime = 2.0; /**< longest wait for a device to say why, after a fault [s] */
constexpr double kSteady = 1.0; /**< an operator is there for this long before it may start [s] */
constexpr double kPressed =
  1.0; /**< an emergency stop that said it was pressed, and nothing since, counts this long [s] */
constexpr double kSettleTime = 2.0; /**< for the sources to report that a device works again [s] */
constexpr double kSession = 3.0;    /**< a session that said nothing for this time is silent [s] */

/**
 * @brief The first problem of some sources that keeps them from working.
 * @param problems  The problems of all sources.
 * @param start     The beginning of the names of the ones that matter.
 * @return Text for people, empty when they work.
 */
std::string firstOf(const Problems & problems, const std::string & start)
{
  for (const auto * list : {&problems.faults, &problems.waiting}) {
    for (const auto & text : *list) {
      if (text.compare(0, start.size(), start) == 0) {
        return text;
      }
    }
  }
  return "";
}

/**
 * @brief Read the settings.
 * @param listener  Who has them.
 * @return Them, without the empty names: a list cannot be empty in a file, and is written there as [''].
 */
supervisor_node::Params settingsOf(const supervisor_node::ParamListener & listener)
{
  auto params = listener.get_params();
  for (auto * names : {&params.devices, &params.critical}) {
    names->erase(std::remove(names->begin(), names->end(), ""), names->end());
  }
  return params;
}

}  // namespace

SupervisorNode::SupervisorNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("supervisor", options),
  listener_(std::make_shared<supervisor_node::ParamListener>(
    get_node_parameters_interface(), get_logger())),
  started_(rclcpp::Clock(RCL_SYSTEM_TIME).now()), /* a simulated clock may still stand at zero */
  params_(settingsOf(*listener_)),
  reason_("starting"),
  load_problem_("the trees are not loaded yet"),
  devices_(*this, params_.devices, params_.recovery_timeout)
{
  auto critical = params_.critical;
  for (const auto & device : params_.devices) {
    critical.push_back("/devices/" + device + "/safety_controller");
    critical.push_back("/devices/" + device + "/generator_server");
  }
  monitor_.configure(critical, params_.source_timeout);

  state_pub_ = create_publisher<SupervisorState>("~/state", rclcpp::QoS(10).reliable());
  /* the answer to a reset can come later, so the service does not send it by itself */
  command_srv_ = create_service<Command>(
    "~/command",
    [this](
      const std::shared_ptr<rclcpp::Service<Command>> service,
      const std::shared_ptr<rmw_request_id_t> header, const Command::Request::SharedPtr request) {
      std::lock_guard<std::mutex> lock(mutex_);
      Command::Response response;
      if (command(*request, response)) {
        service->send_response(*header, response);
      } else {
        resets_.push_back(header);
      }
    });
  estop_sub_ = create_subscription<horus_msgs::msg::EmergencyStop>(
    "~/estop", rclcpp::QoS(10).reliable(),
    [this](const horus_msgs::msg::EmergencyStop & msg) { onButton(msg); });
  heartbeat_sub_ = create_subscription<std_msgs::msg::String>(
    "~/heartbeat", rclcpp::QoS(10), [this](const std_msgs::msg::String & msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = seconds();
      const auto [beat, first] = heartbeats_.try_emplace(msg.data, Heartbeat{now, now});
      if (!first && now - beat->second.last > params_.heartbeat_timeout) {
        beat->second.since = now;
      }
      beat->second.last = now;
    });
  diagnostics_sub_ = create_subscription<DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(50), [this](const DiagnosticArray & msg) {
      bool fault = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & status : msg.status) {
          monitor_.report(status.name, static_cast<Level>(status.level), status.message, seconds());
        }
        fault = machine_.motion() && !sources().faults.empty();
      }
      if (fault) {
        check(); /* while something may move, a fault does not wait for the timer */
      }
    });
  stopped_sub_ = create_subscription<horus_msgs::msg::StoppedNodes>(
    "/horus/lifecycle_manager/stopped", rclcpp::QoS(1).reliable().transient_local(),
    [this](const horus_msgs::msg::StoppedNodes & msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      monitor_.stopped(msg.nodes, seconds());
    });
  /* Latched: every node keeps its last word for who comes later. Deeper than the number of nodes. */
  calibrations_sub_ = create_subscription<CalibrationState>(
    "/horus/calibrations", rclcpp::QoS(50).reliable().transient_local(),
    [this](const CalibrationState & msg) {
      std::vector<CalibrationUnit> units;
      for (const auto & one : msg.calibrations) {
        units.push_back({one.calibration, one.unit, one.calibrated, one.limits, one.applied});
      }
      std::lock_guard<std::mutex> lock(mutex_);
      calibrations_.report(msg.node, msg.names, units, seconds(), msg.subject, msg.unkept);
    });
  session_sub_ = create_subscription<SessionState>(
    "/horus/session/state", rclcpp::QoS(1).reliable().transient_local(),
    [this](const SessionState & msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      session_ = msg;
      session_at_ = seconds();
      if (context_) {
        context_->recording = msg.recording;
      }
    });
  /* the leaves need a shared pointer to this node, which exists only after the constructor */
  load_timer_ = create_wall_timer(std::chrono::milliseconds(0), [this]() { load(); });
  check_timer_ = create_wall_timer(kPeriod, [this]() { check(); });
}

void SupervisorNode::load()
{
  load_timer_->cancel();
  std::string problem;
  auto context = std::make_shared<horus_bt::Context>(shared_from_this());
  context->timeouts = {
    params_.position_timeout, params_.joint_states_timeout, params_.trigger_timeout};
  std::unique_ptr<horus_bt::TreeRunner> runner;
  std::map<std::string, horus_bt::Uses> uses;
  std::map<std::string, std::string> broken;
  try {
    for (const auto & device : params_.devices) {
      context->devices[device] = std::make_shared<horus_bt::DeviceClient>(
        shared_from_this(), device, params_.position_timeout);
    }
    context->triggers = params_.triggers;
    runner =
      std::make_unique<horus_bt::TreeRunner>(context, params_.leaf_plugins, params_.tree_files);
  } catch (const std::exception & e) {
    problem = std::string("the trees are wrong: ") + e.what();
    RCLCPP_ERROR(get_logger(), "%s", problem.c_str());
  }
  /* A protocol that is wrong cannot start. The others can. */
  for (const auto & protocol : params_.protocols) {
    const auto & settings = params_.protocols_map.at(protocol);
    try {
      if (runner) {
        uses[protocol] = runner->uses(protocol);
        if (!settings.recovery.empty()) {
          uses[settings.recovery] = runner->uses(settings.recovery);
        }
      }
      for (const auto & need : settings.needs) {
        if (const auto wrong = CalibrationMonitor::wrong(need); !wrong.empty()) {
          throw std::invalid_argument(wrong);
        }
      }
    } catch (const std::exception & e) {
      broken[protocol] = e.what();
      RCLCPP_ERROR(get_logger(), "the protocol %s is wrong: %s", protocol.c_str(), e.what());
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  load_problem_ = problem;
  if (problem.empty()) {
    context_ = std::move(context);
    runner_ = std::move(runner);
    uses_ = std::move(uses);
    broken_ = std::move(broken);
  }
}

/* -- Who is there ------------------------------------------------------------------------------- */

void SupervisorNode::onButton(const horus_msgs::msg::EmergencyStop & msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  buttons_[msg.source] = Button{msg.pressed, seconds()};
  if (!msg.pressed) {
    return;
  }
  const std::string who = msg.source.empty() ? "" : " (" + msg.source + ")";
  if (reset_until_ >= 0.0) {
    /* the devices hear the button themselves, and do nothing more of what was asked */
    endReset("the emergency stop was pressed" + who);
  }
  devices_.stopSwitchingOn(seconds());
  handle(Event::EMERGENCY_STOP, "the emergency stop was pressed" + who);
}

std::string SupervisorNode::pressed() const
{
  for (const auto & [source, button] : buttons_) {
    if (button.pressed && seconds() - button.at < kPressed) {
      return source.empty() ? "without a name" : source;
    }
  }
  return "";
}

std::string SupervisorNode::steady(const std::string & name) const
{
  if (params_.heartbeat_timeout <= 0.0) {
    return "";
  }
  const double now = seconds();
  bool there = false;
  for (const auto & [who, beat] : heartbeats_) {
    if ((!name.empty() && who != name) || now - beat.last > params_.heartbeat_timeout) {
      continue;
    }
    if (now - beat.since >= kSteady) {
      return "";
    }
    there = true;
  }
  return there ? "the operator has only just connected: ask again"
               : "the operator '" + name + "' sends no heartbeat";
}

/* -- What arrives ------------------------------------------------------------------------------ */

void SupervisorNode::check()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto failed = devices_.step(seconds(), [this](const std::string & start) {
    return firstOf(monitor_.check(seconds()), start);
  });
  if (!failed.empty()) {
    reason_ = failed;
  }
  problems_ = sources();
  finishReset(problems_);
  explain();
  const auto more = missing();
  problems_.waiting.insert(problems_.waiting.end(), more.begin(), more.end());
  for (const auto & protocol : params_.protocols) {
    /* not in INIT: the nodes are still coming */
    const auto why = machine_.mode() == Mode::INIT ? "" : wrong(protocol);
    if (!why.empty()) {
      problems_.warnings.push_back(protocol + " cannot start: " + why);
    }
  }
  for (const auto & device : params_.devices) {
    if (!devices_.isOff(device)) {
      const auto lines = calibrations_.withoutLimit(device);
      problems_.warnings.insert(problems_.warnings.end(), lines.begin(), lines.end());
    }
  }

  if (!problems_.faults.empty() && machine_.mode() != Mode::EMERGENCY_STOP) {
    handle(Event::FAULT, problems_.faults.front());
    explain_until_ = seconds() + kExplainTime;
  } else if (!operatorConnected() && machine_.motion()) {
    handle(Event::OPERATOR_LOST, "the operator was lost");
  } else if (machine_.mode() == Mode::INIT && problems_.waiting.empty()) {
    handle(Event::READY, "ready");
  }
  publish();
}

Problems SupervisorNode::sources() const
{
  auto problems = monitor_.check(seconds(), devices_.silenced(), machine_.motion());
  devices_.addTo(problems);
  for (const auto & name : params_.buttons) {
    const auto button = buttons_.find(name);
    if (button == buttons_.end()) {
      problems.waiting.push_back("the emergency stop '" + name + "' has not spoken yet");
    } else if (seconds() - button->second.at > params_.source_timeout) {
      problems.faults.push_back("the emergency stop '" + name + "' is silent");
    }
  }
  return problems;
}

void SupervisorNode::explain()
{
  if (explain_until_ < 0.0) {
    return;
  }
  if (machine_.mode() != Mode::EMERGENCY_STOP || seconds() > explain_until_) {
    explain_until_ = -1.0;
    return;
  }
  /* first that something of a device is silent, and a moment later why */
  if (const auto failure = devices_.failure(); !failure.empty() && failure != reason_) {
    reason_ = failure;
    RCLCPP_ERROR(get_logger(), "%s", reason_.c_str());
  }
}

void SupervisorNode::finishReset(const Problems & sources)
{
  if (reset_until_ < 0.0) {
    return;
  }
  const auto devices = devices_.recovery();
  if (!devices.busy.empty()) {
    if (seconds() > reset_until_) {
      endReset(devices.busy + ": its generator server does not answer");
    }
    return;
  }
  const std::string fault = !sources.faults.empty()    ? sources.faults.front()
                            : !sources.waiting.empty() ? sources.waiting.front()
                                                       : "";
  if (fault.empty()) {
    endReset("");
  } else if (!devices.problem.empty()) {
    endReset(devices.problem);
  } else if (!devices.changed) {
    endReset(fault, false); /* no device had failed: the fault is somewhere else */
  } else if (settle_until_ < 0.0) {
    settle_until_ = seconds() + kSettleTime; /* the sources need a moment to see the device again */
  } else if (seconds() > settle_until_) {
    endReset(fault);
  }
}

void SupervisorNode::endReset(const std::string & problem, bool tried)
{
  reset_until_ = -1.0;
  settle_until_ = -1.0;
  devices_.endRecovery();
  Command::Response response;
  response.success = problem.empty();
  response.message = problem;
  if (response.success) {
    handle(Event::RESET, "the operator: reset");
  } else {
    if (tried) {
      reason_ = "the reset failed: " + problem;
    }
    RCLCPP_WARN(get_logger(), "reset refused: %s", problem.c_str());
  }
  publish(); /* first, so that who asked finds the new state */
  for (const auto & header : resets_) {
    command_srv_->send_response(*header, response);
  }
  resets_.clear();
}

bool SupervisorNode::command(const Command::Request & request, Command::Response & response)
{
  Event event = Event::STOP;
  std::string name = "stop";
  switch (request.command) {
    case Command::Request::COMMAND_START:
      event = Event::START;
      name = "start " + request.protocol;
      break;
    case Command::Request::COMMAND_STOP:
      break;
    case Command::Request::COMMAND_RESET:
      event = Event::RESET;
      name = "reset";
      break;
    case Command::Request::COMMAND_PROGRAM:
      event = Event::START;
      name = "the program " + request.protocol;
      break;
    case Command::Request::COMMAND_DONE:
      if (program_.empty() || machine_.mode() != Mode::RUN || request.requester != operator_) {
        response.message = "no program of '" + request.requester + "' runs";
      } else {
        handle(Event::TREE_SUCCEEDED, tree_ + " is done");
      }
      response.success = response.message.empty();
      return true;
    case Command::Request::COMMAND_SWITCH_OFF:
    case Command::Request::COMMAND_SWITCH_ON:
    case Command::Request::COMMAND_ACTUATORS_OFF:
    case Command::Request::COMMAND_ACTUATORS_ON:
      if (const auto who = pressed();
          request.command == Command::Request::COMMAND_SWITCH_ON && !who.empty()) {
        response.message = "the emergency stop '" + who + "' is still pressed";
      } else {
        response.message = switchDevice(request);
      }
      response.success = response.message.empty();
      if (!response.success) {
        RCLCPP_WARN(
          get_logger(), "switching %s refused: %s", request.device.c_str(),
          response.message.c_str());
      }
      publish();
      return true;
    default:
      response.message = "there is no such command";
      return true;
  }
  if (const auto who = pressed(); event == Event::RESET && !who.empty()) {
    response.message = "the emergency stop '" + who + "' is still pressed";
    RCLCPP_WARN(get_logger(), "reset refused: %s", response.message.c_str());
    return true;
  }
  if (event == Event::RESET && machine_.mode() == Mode::EMERGENCY_STOP) {
    if (reset_until_ < 0.0 && !sources().faults.empty()) {
      /* a device that failed is started again first; check() answers when the faults are gone */
      devices_.recover();
      reset_until_ = seconds() + params_.recovery_timeout;
      explain_until_ =
        -1.0; /* the devices now answer the reset, not the question why they stopped */
    }
    if (reset_until_ >= 0.0) {
      return false;
    }
  }
  response.message = objection(request);
  if (event == Event::START && response.message.empty() && machine_.mode() == Mode::STANDBY) {
    operator_ = request.requester; /* first: what follows asks whether this one is there */
    program_ = request.command == Command::Request::COMMAND_PROGRAM ? request.devices
                                                                    : std::vector<std::string>{};
  }
  if (response.message.empty() && !handle(event, "the operator: " + name, request.protocol)) {
    response.message = "not possible in " + ModeMachine::name(machine_.mode());
  }
  response.success = response.message.empty();
  if (!response.success) {
    RCLCPP_WARN(get_logger(), "%s refused: %s", name.c_str(), response.message.c_str());
  }
  return true;
}

std::string SupervisorNode::objection(const Command::Request & request) const
{
  if (request.command == Command::Request::COMMAND_STOP) {
    return "";
  }
  const auto problems = sources(); /* newer than the last check */
  if (!problems.faults.empty()) {
    return problems.faults.front();
  }
  if (!problems.waiting.empty()) {
    return problems.waiting.front();
  }
  if (request.command == Command::Request::COMMAND_RESET) {
    return "";
  }
  const auto more = missing();
  if (!more.empty()) {
    return more.front();
  }
  return request.command == Command::Request::COMMAND_PROGRAM ? againstProgram(request)
                                                              : againstProtocol(request);
}

std::string SupervisorNode::againstProtocol(const Command::Request & request) const
{
  if (const auto why = steady(request.requester); !why.empty()) {
    return why;
  }
  const auto & names = params_.protocols;
  if (std::find(names.begin(), names.end(), request.protocol) == names.end()) {
    return "there is no protocol '" + request.protocol + "'";
  }
  if (const auto why = wrong(request.protocol); !why.empty()) {
    return why;
  }
  const auto & settings = params_.protocols_map.at(request.protocol);
  for (const auto & tree : {request.protocol, settings.recovery}) {
    const auto used = uses_.find(tree);
    if (used == uses_.end()) {
      continue; /* it has no recovery */
    }
    for (const auto & device : used->second.devices) {
      if (tree != request.protocol && devices_.isOff(device)) {
        return "its recovery " + tree + " moves " + device + ", which is switched off";
      }
      if (const auto why = againstDevice(device); !why.empty()) {
        return why;
      }
    }
  }
  /* only here: a recovery is no request of the operator, and never waits for a calibration or a recorder */
  if (const auto why = calibrations_.missing(settings.needs, seconds()); !why.empty()) {
    return why;
  }
  return settings.record ? againstRecording() : "";
}

std::string SupervisorNode::againstDevice(const std::string & device) const
{
  if (const auto why = devices_.withoutPower(device); !why.empty()) {
    return why;
  }
  const auto subject = session_ ? std::make_optional(session_->subject) : std::nullopt;
  return calibrations_.againstLimits(device, subject, seconds());
}

std::string SupervisorNode::againstRecording() const
{
  if (!params_.needs_recording || machine_.mode() != Mode::STANDBY) {
    return ""; /* in another mode the session may well be busy, and the mode refuses the start */
  }
  if (!session_ || seconds() - session_at_ > kSession) {
    return "the session is silent";
  }
  return session_->ready ? "" : "the recorder is not ready";
}

std::string SupervisorNode::wrong(const std::string & protocol) const
{
  if (const auto broken = broken_.find(protocol); broken != broken_.end()) {
    return broken->second;
  }
  for (const auto & tree : {protocol, params_.protocols_map.at(protocol).recovery}) {
    const auto used = uses_.find(tree);
    if (used == uses_.end()) {
      continue; /* it has no recovery, or the trees are not loaded yet */
    }
    for (const auto & [device, behavior] : used->second.behaviors) {
      if (devices_.lacks(device, behavior)) {
        return device + " has no behavior '" + behavior + "'";
      }
    }
    for (const auto & calibration : used->second.calibrations) {
      if (const auto why = calibrations_.unknown(calibration, seconds()); !why.empty()) {
        return why;
      }
    }
  }
  return "";
}

std::string SupervisorNode::againstProgram(const Command::Request & request) const
{
  if (!params_.programs) {
    return "this setup allows no programs";
  }
  if (request.requester.empty() || request.protocol.empty()) {
    return "a program must say who it is, and its name";
  }
  if (request.devices.empty()) {
    return "a program must say which devices it moves";
  }
  for (const auto & device : request.devices) {
    if (!devices_.has(device)) {
      return "there is no device '" + device + "'";
    }
    if (const auto why = againstDevice(device); !why.empty()) {
      return why;
    }
  }
  if (const auto why = steady(request.requester); !why.empty()) {
    return why;
  }
  return againstRecording();
}

std::vector<std::string> SupervisorNode::missing() const
{
  std::vector<std::string> what;
  if (!load_problem_.empty()) {
    what.push_back(load_problem_);
  }
  if (!operatorConnected()) {
    what.push_back("the operator is not connected");
  } else if (const auto why = steady(""); machine_.mode() == Mode::INIT && !why.empty()) {
    what.push_back(why);
  }
  return what;
}

/* -- What follows ------------------------------------------------------------------------------ */

bool SupervisorNode::handle(Event event, const std::string & reason, const std::string & tree)
{
  const auto before = machine_.mode();
  /* of the protocol that runs. A program has none: it handles its failures itself */
  const auto settings = params_.protocols_map.find(tree_);
  const std::string recovery =
    settings != params_.protocols_map.end() && program_.empty() ? settings->second.recovery : "";
  if (!machine_.handle(event, !recovery.empty())) {
    return false;
  }
  const auto mode = machine_.mode();
  if (mode == before) {
    return true; /* for example the button, pressed twice */
  }
  reason_ = reason;
  cause_ = static_cast<std::uint8_t>(event);
  tree_ = mode == Mode::RUN ? tree : mode == Mode::RECOVERY ? recovery : "";
  RCLCPP_INFO(
    get_logger(), "%s: %s", ModeMachine::name(mode).c_str(),
    reason.empty() ? "done" : reason.c_str());
  if (mode == Mode::RUN && context_) {
    context_->forgetWarnings();
    context_->recording = false; /* what the session said was about the trial before this one */
  }
  publish(); /* first, so that the safety controllers know the mode before something moves */

  ++run_;
  if (mode == Mode::RUN && !program_.empty()) {
    return true; /* the program asks the generator servers itself */
  }
  if (!tree_.empty()) {
    run(tree_);
    return true;
  }
  if (runner_) {
    runner_->halt();
    if (!machine_.motion()) {
      /* also what no tree asked for, such as a trajectory of a program */
      for (const auto & device : context_->devices) {
        device.second->cancelBefore(now());
      }
    }
  }
  return true;
}

void SupervisorNode::run(const std::string & tree)
{
  runner_->start(tree, [this, tree, run = run_](bool succeeded, const std::string & problem) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run == run_) {
      handle(
        succeeded ? Event::TREE_SUCCEEDED : Event::TREE_FAILED,
        succeeded ? tree + " is done" : tree + " failed: " + problem);
    }
  });
}

void SupervisorNode::publish()
{
  SupervisorState msg;
  msg.header.stamp = now();
  msg.started = started_;
  msg.mode = static_cast<std::uint8_t>(machine_.mode());
  msg.may_move = mayMove();
  msg.reason = reason_;
  msg.cause = cause_;
  msg.tree = tree_;
  msg.operator_connected = operatorConnected();
  msg.requester = machine_.motion() ? operator_ : "";
  msg.faults = problems_.faults;
  msg.waiting = problems_.waiting;
  msg.warnings = problems_.warnings;
  if (context_) {
    /* from here and not from check(): the last step of a protocol can warn too */
    const auto more = context_->warnings();
    msg.warnings.insert(msg.warnings.end(), more.begin(), more.end());
  }
  msg.protocols = params_.protocols;
  if (machine_.mode() != Mode::RUN || program_.empty()) {
    /* a program that runs may have the name of a protocol, and is recorded all the same */
    std::copy_if(
      msg.protocols.begin(), msg.protocols.end(), std::back_inserter(msg.not_recorded),
      [this](const std::string & name) { return !params_.protocols_map.at(name).record; });
  }
  msg.switched_off = devices_.off();
  msg.actuators_off = devices_.actuatorsOff();
  if (context_ && machine_.motion()) {
    msg.calibrating = context_->calibrating();
  }
  state_pub_->publish(msg);
}

std::string SupervisorNode::switchDevice(const Command::Request & request)
{
  if (!devices_.has(request.device)) {
    return "there is no device '" + request.device + "'";
  }
  if (machine_.motion()) {
    return "not while a protocol runs";
  }
  if (reset_until_ >= 0.0) {
    return "not while a reset runs";
  }
  auto task = DeviceSwitch::Task::OFF;
  if (request.command == Command::Request::COMMAND_SWITCH_ON) {
    task = DeviceSwitch::Task::ON;
  } else if (request.command == Command::Request::COMMAND_ACTUATORS_OFF) {
    task = DeviceSwitch::Task::ACTUATORS_OFF;
  } else if (request.command == Command::Request::COMMAND_ACTUATORS_ON) {
    task = DeviceSwitch::Task::ACTUATORS_ON;
  }
  const bool on = task == DeviceSwitch::Task::ON || task == DeviceSwitch::Task::ACTUATORS_ON;
  if (on && machine_.mode() == Mode::EMERGENCY_STOP) {
    return "not possible in " + ModeMachine::name(machine_.mode()); /* power only after the reset */
  }
  return devices_.change(request.device, task, seconds());
}

std::vector<std::string> SupervisorNode::mayMove() const
{
  if (machine_.mode() == Mode::RUN && !program_.empty()) {
    return program_;
  }
  const auto used = uses_.find(tree_);
  return machine_.motion() && used != uses_.end() ? used->second.devices
                                                  : std::vector<std::string>{};
}

bool SupervisorNode::operatorConnected() const
{
  if (params_.heartbeat_timeout <= 0.0) {
    return true;
  }
  const double now = seconds();
  const std::string only = machine_.motion() ? operator_ : "";
  return std::any_of(heartbeats_.begin(), heartbeats_.end(), [&](const auto & beat) {
    return (only.empty() || beat.first == only) &&
           now - beat.second.last <= params_.heartbeat_timeout;
  });
}

double SupervisorNode::seconds() const
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace horus_supervisor

RCLCPP_COMPONENTS_REGISTER_NODE(horus_supervisor::SupervisorNode)
