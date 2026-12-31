/**
 * @file emg_node.cpp
 * @brief Implementation of EmgNode.
 */

#include "horus_human/emg_node.hpp"

#include <cmath>
#include <utility>

#include "human_msgs/msg/muscle_activation.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace horus_human
{

namespace
{

constexpr std::chrono::milliseconds kReport{500}; /**< between two reports */

}  // namespace

EmgNode::EmgNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("emg", options),
  listener_(
    std::make_shared<emg_node::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
}

/* -- Lifecycle --------------------------------------------------------------------------------- */

EmgNode::CallbackReturn EmgNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
  params_ = listener_->get_params();
  envelopes_.clear();
  try {
    host_ = std::make_unique<Host>(node, horus_calibration_core::kScalarCalibration);
    host_->configure();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "calibrations: %s", e.what());
    host_.reset();
    return CallbackReturn::FAILURE;
  }
  activation_pub_ = create_publisher<MuscleActivationArray>("~/muscle_activation", rclcpp::QoS(10));
  envelope_pub_ = create_publisher<EmgArray>("~/envelope", rclcpp::QoS(10));
  EstimateInfo info;
  info.header.stamp = now();
  info.method = "root mean square of the last part of the signal";
  info.inputs = {get_node_topics_interface()->resolve_topic_name(params_.source)};
  info.window = static_cast<float>(params_.envelope_window);
  info.delay = info.window / 2.0F; /* a value stands for the middle of its window */
  for (const char * topic : {"~/envelope_info", "~/muscle_activation_info"}) {
    info_pubs_.push_back(rclcpp::create_publisher<EstimateInfo>(
      get_node_topics_interface(), topic, rclcpp::QoS(1).reliable().transient_local()));
    info_pubs_.back()->publish(info);
  }
  /* Not a publisher of the lifecycle: the node reports as long as it runs. */
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    get_node_topics_interface(), "/diagnostics", rclcpp::QoS(10));
  return CallbackReturn::SUCCESS;
}

EmgNode::CallbackReturn EmgNode::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  heard_at_ = {};
  emg_sub_ = create_subscription<EmgArray>(
    params_.source, rclcpp::SensorDataQoS(), [this](const EmgArray & msg) { onEmg(msg); });
  report_timer_ = create_wall_timer(kReport, [this]() { report(); });
  return CallbackReturn::SUCCESS;
}

EmgNode::CallbackReturn EmgNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  host_->stop("the node was deactivated");
  emg_sub_.reset();
  report_timer_.reset();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

EmgNode::CallbackReturn EmgNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  host_.reset();
  envelopes_.clear();
  activation_pub_.reset();
  envelope_pub_.reset();
  info_pubs_.clear();
  diagnostics_pub_.reset();
  return CallbackReturn::SUCCESS;
}

EmgNode::CallbackReturn EmgNode::on_error(const rclcpp_lifecycle::State & state)
{
  if (host_) { /* else it failed before anything was made */
    (void)on_deactivate(state);
  }
  return on_cleanup(state);
}

/* -- The data ---------------------------------------------------------------------------------- */

void EmgNode::onEmg(const EmgArray & msg)
{
  heard_at_ = std::chrono::steady_clock::now();
  host_->raw(emg_sub_->get_topic_name(), msg);
  MuscleActivationArray out;
  out.header = msg.header;
  EmgArray shown; /* the envelope of every channel, calibrated or not */
  shown.header = msg.header;
  for (const auto & channel : msg.channels) {
    if (!host_->unit(channel.name)) {
      continue;
    }
    auto envelope =
      envelopes_
        .try_emplace(channel.name, params_.envelope_window, params_.high_pass, params_.mains)
        .first->second.update(channel.voltage, channel.sample_rate);
    if (envelope.empty()) {
      if (!channel.voltage.empty()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "%s: %.1f samples per second are too few for the filters (high_pass, mains)",
          channel.name.c_str(), channel.sample_rate);
      }
      continue;
    }
    auto & one = shown.channels.emplace_back();
    one.header = channel.header;
    one.name = channel.name;
    one.muscle = channel.muscle;
    one.sample_rate = channel.sample_rate;
    one.quality = channel.quality;
    one.voltage.reserve(envelope.size());
    if (std::isfinite(envelope.back())) {
      host_->heard(channel.name);
    }
    for (const double value : envelope) {
      if (std::isfinite(value)) {
        host_->add(channel.name, value); /* a calibration collects what is shown */
      }
      one.voltage.push_back(static_cast<float>(value));
    }
    double value = envelope.back();
    if (!std::isfinite(value) || host_->empty() || !host_->apply(channel.name, value)) {
      continue; /* no signal, or not calibrated: there is no activation to give */
    }
    human_msgs::msg::MuscleActivation activation;
    activation.header = channel.header;
    activation.header.stamp =
      rclcpp::Time(channel.header.stamp) +
      rclcpp::Duration::from_seconds(
        static_cast<double>(envelope.size() - 1) / static_cast<double>(channel.sample_rate));
    activation.muscle = channel.muscle;
    if (activation.muscle.name.empty()) {
      activation.muscle.name = channel.name;
    }
    activation.activation = static_cast<float>(value);
    activation.reference = human_msgs::msg::MuscleActivation::REFERENCE_MVC;
    out.activations.push_back(std::move(activation));
  }
  envelope_pub_->publish(shown);
  activation_pub_->publish(out);
}

void EmgNode::report()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  const std::chrono::duration<double> longest{params_.source_timeout};
  if (std::chrono::steady_clock::now() - heard_at_ > longest) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "no data from " + params_.source;
  } else if (const auto silent = host_->silent(longest); !silent.empty()) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "no signal from " + silent.front();
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = std::to_string(host_->calibrated()) + " of " + std::to_string(host_->units()) +
                     " muscles calibrated";
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace horus_human

RCLCPP_COMPONENTS_REGISTER_NODE(horus_human::EmgNode)
