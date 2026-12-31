/**
 * @file calibration_node.cpp
 * @brief Implementation of CalibrationNode.
 */

#include "horus_device_calibration/calibration_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_device_calibration
{

namespace
{

constexpr std::chrono::milliseconds kReport{500};         /**< between two reports */
constexpr char kSafetyController[] = "safety_controller"; /**< of every device, in its namespace */
constexpr double kNone = std::numeric_limits<double>::quiet_NaN(); /**< no limit */
constexpr char kChain[] =
  "filter_chain.filter1.params."; /**< the settings of the first filter of a chain */

}  // namespace

CalibrationNode::CalibrationNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("calibration", options),
  listener_(std::make_shared<calibration_node::ParamListener>(
    get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
}

/* -- Lifecycle --------------------------------------------------------------------------------- */

CalibrationNode::CallbackReturn CalibrationNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
  params_ = listener_->get_params();
  kinds_.clear();
  read_ = Read::NOTHING;
  filtered_.clear();
  try {
    host_ = std::make_unique<Host>(node, horus_calibration_core::kScalarCalibration);
    host_->listen([this](const std::vector<Host::Change> & changes) { apply(changes); });
    host_->configure();
    readKinds();
    makeControllers();
    /* The units that a calibration of typed values, or one with a limit, names are known at once: a command that
     * has no state interface, such as a channel that is only commanded, never arrives in the values, and the
     * limits of all of them are known together when the subject is. */
    for (const auto & kind : kinds_) {
      for (const auto & unit : kind.names) {
        if ((kind.typed || kind.limits()) && !host_->unit(unit, kind.calibration)) {
          throw std::invalid_argument(
            "calibration '" + kind.calibration + "': " + unit + " cannot be a unit");
        }
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "calibrations: %s", e.what());
    host_.reset();
    filter_.reset();
    limits_.reset();
    return CallbackReturn::FAILURE;
  }
  if (params_.controller.empty()) {
    values_pub_ = create_publisher<Values>("~/values", rclcpp::QoS(10));
  }
  /* Not a publisher of the lifecycle: the node reports as long as it runs. */
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    get_node_topics_interface(), "/diagnostics", rclcpp::QoS(10));
  return CallbackReturn::SUCCESS;
}

CalibrationNode::CallbackReturn CalibrationNode::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  heard_at_ = {};
  values_sub_ = create_subscription<Values>(
    params_.source, rclcpp::SensorDataQoS(), [this](const Values & msg) { onValues(msg); });
  report_timer_ = create_wall_timer(kReport, [this]() {
    read();
    for (auto * controller : controllers()) {
      controller->step();
    }
    tell();
    report();
  });
  return CallbackReturn::SUCCESS;
}

CalibrationNode::CallbackReturn CalibrationNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  host_->stop("the node was deactivated");
  values_sub_.reset();
  report_timer_.reset();
  forgetRead();
  for (auto * controller : controllers()) {
    controller->lose("the node is not active"); /* nobody looks at what it holds */
  }
  tell();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

CalibrationNode::CallbackReturn CalibrationNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  host_.reset();
  kinds_.clear();
  values_pub_.reset();
  filter_.reset();
  limits_.reset();
  getter_.reset();
  lister_.reset();
  diagnostics_pub_.reset();
  return CallbackReturn::SUCCESS;
}

CalibrationNode::CallbackReturn CalibrationNode::on_error(const rclcpp_lifecycle::State & state)
{
  if (host_) { /* else it failed before anything was made */
    (void)on_deactivate(state);
  }
  return on_cleanup(state);
}

/* -- The settings ------------------------------------------------------------------------------ */

void CalibrationNode::readKinds()
{
  /* Which values each calibration handles: settings next to those that the host reads. */
  for (const auto & name : params_.calibrations) {
    const auto & setting = params_.calibrations_map.at(name);
    Kind kind;
    kind.calibration = name;
    kind.typed = host_->typed(name);
    kind.interface = setting.interface;
    kind.names.insert(setting.names.begin(), setting.names.end());
    kind.names.erase("");
    kind.limit_max = setting.limit_max;
    kind.limit_min = setting.limit_min;
    if (kind.interface.empty()) {
      throw std::invalid_argument(
        "calibration '" + name + "' does not say which interface it handles: " + name +
        ".interface");
    }
    const auto numbers = host_->numbers(name);
    for (const auto & limit : {kind.limit_max, kind.limit_min}) {
      if (limit.empty()) {
        continue;
      }
      if (std::find(numbers.begin(), numbers.end(), limit) == numbers.end()) {
        throw std::invalid_argument(
          "calibration '" + name + "' has no number '" + limit + "' in its result for its limit");
      }
      if (kind.names.empty()) {
        throw std::invalid_argument(
          "calibration '" + name + "' has a limit: it names its commands in " + name + ".names");
      }
    }
    kinds_.push_back(std::move(kind));
  }
}

void CalibrationNode::makeControllers()
{
  const auto changed = [this]() { tell(); };
  filter_.reset();
  limits_.reset();
  if (!params_.controller.empty()) {
    getter_ = create_client<GetParameters>(params_.controller + "/get_parameters");
    lister_ = create_client<ListParameters>(params_.controller + "/list_parameters");
    /* While a protocol runs, the data of its trial must not change: only what a calibration of that protocol asks
     * for is written. */
    const auto objection = [this](const Number & number, const ControllerSettings::Unit & unit) {
      if (read_ != Read::DONE) {
        return params_.controller + " does not answer";
      }
      if (filtered_.count(number.first) == 0) {
        return params_.controller + " does not filter it";
      }
      return host_->busy(unit.first).empty() ? std::string()
                                             : "a protocol runs: it is written when it ends";
    };
    filter_ = std::make_unique<ControllerSettings>(
      *this, params_.controller, params_.controller_timeout,
      ControllerSettings::Rules{
        [this](const Number & number) { return parameter(number); }, objection, changed});
  }
  if (!params_.body.empty() || std::any_of(kinds_.begin(), kinds_.end(), [](const Kind & kind) {
        return kind.limits();
      })) {
    limits_ = std::make_unique<SubjectLimitsWriter>(
      *this, kSafetyController, params_.controller_timeout, params_.body, changed);
  }
  for (const auto & kind : kinds_) {
    if (!kind.limits()) {
      continue;
    }
    host_->limits(kind.calibration);
    /* A node that starts again must not take away the limit that the safety controller holds before it knows the
     * subject. */
    for (const auto & unit : kind.names) {
      for (const auto & [limit, setting] :
           {std::pair{kind.limit_max, kSubjectMax}, std::pair{kind.limit_min, kSubjectMin}}) {
        if (!limit.empty()) {
          limits_->measures({unit + "/" + kind.interface, setting}, {kind.calibration, unit});
        }
      }
    }
  }
  tell();
}

/* -- The data ---------------------------------------------------------------------------------- */

void CalibrationNode::onValues(const Values & msg)
{
  heard_at_ = std::chrono::steady_clock::now();
  host_->raw(values_sub_->get_topic_name(), msg);
  Values out;
  out.header = msg.header;
  for (std::size_t i = 0; i < msg.joint_names.size() && i < msg.interface_values.size(); ++i) {
    const auto & name = msg.joint_names[i];
    const auto & given = msg.interface_values[i];
    control_msgs::msg::InterfaceValue corrected;
    for (std::size_t j = 0; j < given.interface_names.size() && j < given.values.size(); ++j) {
      const double raw = given.values[j];
      if (!std::isfinite(raw)) {
        continue;
      }
      double value = raw;
      bool handled = false;
      bool calibrated = true;
      for (const auto & kind : kinds_) {
        if (
          kind.interface != given.interface_names[j] ||
          (!kind.names.empty() && kind.names.find(name) == kind.names.end()) ||
          !host_->unit(name, kind.calibration) || kind.typed) {
          continue; /* a calibration of typed values only learns its units here */
        }
        handled = true;
        host_->add(kind.calibration, name, raw); /* a calibration collects the raw value */
        calibrated = host_->apply(kind.calibration, name, value) && calibrated;
      }
      if (handled && calibrated) {
        corrected.interface_names.push_back(given.interface_names[j]);
        corrected.values.push_back(value);
      }
    }
    if (!corrected.interface_names.empty()) {
      out.joint_names.push_back(name);
      out.interface_values.push_back(std::move(corrected));
    }
  }
  if (values_pub_) {
    values_pub_->publish(out);
  }
}

/* -- The controllers --------------------------------------------------------------------------- */

bool CalibrationNode::handles(const std::string & value) const
{
  const auto slash = value.rfind('/');
  if (slash == std::string::npos) {
    return false;
  }
  const std::string name = value.substr(0, slash);
  const std::string interface = value.substr(slash + 1);
  for (const auto & kind : kinds_) {
    if (
      !kind.typed && kind.interface == interface &&
      (kind.names.empty() || kind.names.count(name) > 0)) {
      return true;
    }
  }
  return false;
}

std::string CalibrationNode::parameter(const Number & number) const
{
  /* A controller with one value names the settings of its chain without the name of the value. */
  const bool alone = filtered_.size() == 1 && filtered_.count(number.first) > 0;
  return (alone ? "" : number.first + ".") + kChain + number.second;
}

void CalibrationNode::apply(const std::vector<Host::Change> & changes)
{
  for (const auto & change : changes) {
    want(change);
  }
  tell();
  if (report_timer_ && filter_) {
    filter_->write(); /* else when it is active */
  }
}

void CalibrationNode::want(const Host::Change & change)
{
  const auto & [calibration, unit] = change.unit;
  const auto kind = std::find_if(
    kinds_.begin(), kinds_.end(),
    [&name = calibration](const Kind & one) { return one.calibration == name; });
  if (kind == kinds_.end()) {
    return;
  }
  const std::string value = unit + "/" + kind->interface;
  if (kind->limits()) {
    for (const auto & [number, setting] :
         {std::pair{kind->limit_max, kSubjectMax}, std::pair{kind->limit_min, kSubjectMin}}) {
      if (!number.empty()) {
        const auto limit = change.result[number];
        limits_->measured({value, setting}, limit ? limit.as<double>(kNone) : kNone);
      }
    }
    return;
  }
  if (kind->typed || !filter_) {
    return; /* typed values that limit nothing are only kept; without a controller the node corrects */
  }
  filter_->wantZero(change.unit);
  for (const auto & one : change.result) {
    try {
      filter_->want({value, one.first.as<std::string>()}, one.second.as<double>(), change.unit);
      /* NOLINTNEXTLINE(bugprone-empty-catch): not a number, the controller has no use for it */
    } catch (const YAML::Exception &) {
    }
  }
}

std::vector<ControllerSettings *> CalibrationNode::controllers() const
{
  std::vector<ControllerSettings *> all;
  if (filter_) {
    all.push_back(filter_.get());
  }
  if (limits_) {
    all.push_back(limits_.get());
  }
  return all;
}

void CalibrationNode::tell()
{
  unkept_ = params_.body.empty() ? "" : "the subject is not known yet";
  if (limits_ && host_->followed()) {
    unkept_ = limits_->follow(host_->subject());
    if (report_timer_) {
      limits_->write(); /* else when it is active */
    }
  }
  std::map<Host::Unit, std::string> units;
  for (const auto * controller : controllers()) {
    units.merge(controller->missing());
  }
  host_->unapplied(units, unkept_);
}

void CalibrationNode::read()
{
  const std::chrono::duration<double> waited = std::chrono::steady_clock::now() - asked_at_;
  if (read_ == Read::ASKED && waited.count() > params_.controller_timeout) {
    forgetRead(); /* from the beginning: it may have other values now */
  }
  if (
    !filter_ || read_ != Read::NOTHING || !getter_->service_is_ready() ||
    !lister_->service_is_ready()) {
    return;
  }
  read_ = Read::ASKED;
  asked_at_ = std::chrono::steady_clock::now();
  auto request = std::make_shared<GetParameters::Request>();
  request->names = {"input_interfaces"};
  getter_->async_send_request(
    request, [this](rclcpp::Client<GetParameters>::SharedFuture answered) {
      const auto & values = answered.get()->values;
      filtered_.clear();
      if (!values.empty()) {
        const auto & names = values[0].string_array_value;
        filtered_.insert(names.begin(), names.end());
      }
      lister_->async_send_request(
        std::make_shared<ListParameters::Request>(),
        [this](rclcpp::Client<ListParameters>::SharedFuture future) {
          std::vector<std::string> numbers;
          for (const auto & name : future.get()->result.names) {
            if (name.find(kChain) != std::string::npos) {
              numbers.push_back(name);
            }
          }
          readNumbers(numbers);
        });
    });
}

void CalibrationNode::forgetRead()
{
  if (filter_) {
    getter_->prune_pending_requests();
    lister_->prune_pending_requests();
  }
  read_ = Read::NOTHING;
}

void CalibrationNode::readNumbers(const std::vector<std::string> & names)
{
  auto request = std::make_shared<GetParameters::Request>();
  request->names = names;
  getter_->async_send_request(
    request, [this, names](rclcpp::Client<GetParameters>::SharedFuture future) {
      const auto & values = future.get()->values;
      for (std::size_t i = 0; i < names.size() && i < values.size(); ++i) {
        const auto chain = names[i].find(kChain);
        std::string value = chain > 0 ? names[i].substr(0, chain - 1) : "";
        if (value.empty() && filtered_.size() == 1) {
          value = *filtered_.begin();
        }
        const Number number{value, names[i].substr(chain + std::string(kChain).size())};
        const bool held = values[i].type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
                          values[i].double_value != 0.0;
        if (held && handles(value) && !filter_->wants(number)) {
          RCLCPP_WARN(
            get_logger(), "%s holds %s = %g, which no result in use asks for: it goes back to zero",
            params_.controller.c_str(), names[i].c_str(), values[i].double_value);
          filter_->want(number, 0.0, {});
        }
      }
      read_ = Read::DONE;
      filter_->write();
    });
}

/* -- The report -------------------------------------------------------------------------------- */

void CalibrationNode::report()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  const std::chrono::duration<double> silent = std::chrono::steady_clock::now() - heard_at_;
  if (silent.count() > params_.source_timeout) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "no data from " + params_.source;
  } else if (filter_ && read_ != Read::DONE) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = params_.controller + " does not answer: what it corrects is not known";
  } else if (const auto why = filter_ ? filter_->problem("the calibration of") : ""; !why.empty()) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = why;
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = std::to_string(host_->calibrated()) + " of " + std::to_string(host_->units()) +
                     " values calibrated" +
                     (params_.controller.empty() ? "" : ", applied by " + params_.controller);
  }
  /* A limit that is not kept is always said, whatever else is wrong. */
  if (const auto why =
        unkept_.empty() && limits_ ? limits_->problem("the limit of the subject for") : unkept_;
      !why.empty()) {
    status.level = std::max(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    status.message += "; " + why;
  }
  if (limits_ && !limits_->normal().empty()) {
    status.message += "; within the limits of a normal person: " + limits_->normal();
  }
  if (const auto why = host_->lostLimits(); !why.empty()) {
    status.level = std::max(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    status.message += "; " + why;
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace horus_device_calibration

RCLCPP_COMPONENTS_REGISTER_NODE(horus_device_calibration::CalibrationNode)
