/**
 * @file imu_node.cpp
 * @brief Implementation of ImuNode.
 */

#include "horus_human/imu_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <utility>

#include "horus_human/calibration_types.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace horus_human
{

namespace
{

constexpr std::chrono::milliseconds kReport{500}; /**< between two reports */
constexpr std::chrono::seconds kLookAgain{1};     /**< between two looks at who sends on a topic */

}  // namespace

ImuNode::ImuNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("imus", options),
  listener_(
    std::make_shared<imu_node::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
}

/* -- Lifecycle --------------------------------------------------------------------------------- */

ImuNode::CallbackReturn ImuNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto node = std::static_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
  params_ = listener_->get_params();
  ignored_.clear();
  owner_.clear();
  latest_.clear();
  try {
    host_ = std::make_unique<Host>(node, kInertialCalibration);
    host_->configure();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "calibrations: %s", e.what());
    host_.reset();
    return CallbackReturn::FAILURE;
  }
  inertial_pub_ = create_publisher<InertialSensorArray>("~/inertial", rclcpp::QoS(10));
  /* Not a publisher of the lifecycle: the node reports as long as it runs. */
  diagnostics_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    get_node_topics_interface(), "/diagnostics", rclcpp::QoS(10));
  return CallbackReturn::SUCCESS;
}

ImuNode::CallbackReturn ImuNode::on_activate(const rclcpp_lifecycle::State & state)
{
  LifecycleNode::on_activate(state);
  sources_ = std::vector<Source>(params_.sources.size());
  for (std::size_t i = 0; i < sources_.size(); ++i) {
    sources_[i].topic = params_.sources[i];
    sources_[i].sub = create_subscription<InertialSensorArray>(
      params_.sources[i], rclcpp::SensorDataQoS(),
      [this, i](const InertialSensorArray & msg, const rclcpp::MessageInfo & info) {
        onInertial(i, msg, info);
      });
  }
  report_timer_ = create_wall_timer(kReport, [this]() { report(); });
  return CallbackReturn::SUCCESS;
}

ImuNode::CallbackReturn ImuNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  host_->stop("the node was deactivated");
  sources_.clear();
  latest_.clear();
  report_timer_.reset();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

ImuNode::CallbackReturn ImuNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  host_.reset();
  inertial_pub_.reset();
  diagnostics_pub_.reset();
  return CallbackReturn::SUCCESS;
}

ImuNode::CallbackReturn ImuNode::on_error(const rclcpp_lifecycle::State & state)
{
  if (host_) { /* else it failed before anything was made */
    (void)on_deactivate(state);
  }
  return on_cleanup(state);
}

/* -- The data ---------------------------------------------------------------------------------- */

void ImuNode::checkStart(std::size_t source, const rclcpp::MessageInfo & info)
{
  auto & from = sources_[source];
  const auto & sender = info.get_rmw_message_info().publisher_gid.data;
  if (!std::equal(from.sender.begin(), from.sender.end(), std::begin(sender), std::end(sender))) {
    if (!from.sender.empty()) {
      for (const auto & [segment, owner] : owner_) {
        if (owner == source) {
          host_->restarted(segment);
        }
      }
    }
    from.sender.assign(std::begin(sender), std::end(sender));
    from.start.clear();
    from.looked_at = {};
  }
  const auto now = std::chrono::steady_clock::now();
  if (from.start.empty() && now - from.looked_at > kLookAgain) {
    from.looked_at = now;
    /* The id in a message can be another one for every node that gets it. The one in the graph is the same for all,
     * also for this node after it started again. */
    const auto publishers = get_publishers_info_by_topic(from.sub->get_topic_name());
    if (publishers.size() == 1) { /* one that died is still listed for some seconds */
      for (const auto byte : publishers.front().endpoint_gid()) {
        char text[3];
        std::snprintf(text, sizeof(text), "%02x", byte);
        from.start += text;
      }
    }
  }
}

void ImuNode::onInertial(
  std::size_t source, const InertialSensorArray & msg, const rclcpp::MessageInfo & info)
{
  checkStart(source, info);
  const auto now = std::chrono::steady_clock::now();
  const std::string & topic = sources_[source].topic;
  sources_[source].heard_at = now;
  host_->raw(sources_[source].sub->get_topic_name(), msg);
  std::set<std::string> seen; /* segments of this message */
  for (const auto & raw : msg.sensors) {
    const std::string & segment = raw.segment.name;
    if (segment.empty()) {
      continue; /* not on the body */
    }
    auto owner = owner_.try_emplace(segment, source).first;
    if (!seen.insert(segment).second || source > owner->second) {
      if (ignored_.insert(topic + " " + raw.name).second) { /* said once, not with every message */
        RCLCPP_ERROR(
          get_logger(), "sensor '%s' of %s is left out: another sensor is on %s already",
          raw.name.c_str(), topic.c_str(), segment.c_str());
      }
      continue;
    }
    if (owner->second != source) { /* a topic that comes first in the list takes the segment */
      owner->second = source;
      host_->restarted(segment);
    }
    if (!sources_[source].start.empty()) {
      host_->started(segment, sources_[source].start);
    }
    if (!host_->unit(segment)) {
      continue;
    }
    if (std::isfinite(raw.orientation.w) || std::isfinite(raw.linear_acceleration.z)) {
      host_->heard(segment);
      host_->add(segment, raw);
    }
    InertialSensor sensor = raw;
    if (rclcpp::Time(sensor.header.stamp).nanoseconds() == 0) {
      sensor.header.stamp =
        msg.header.stamp; /* a sensor without a time was measured with its message */
    }
    if (host_->empty() || !host_->apply(segment, sensor)) {
      latest_.erase(segment);
      continue; /* not calibrated: what the sensor measures is not what the segment does */
    }
    latest_[segment] = Latest{std::move(sensor), now};
  }
  InertialSensorArray out;
  out.header = msg.header;
  const std::chrono::duration<double> longest{params_.source_timeout};
  for (auto it = latest_.begin(); it != latest_.end();) {
    /* What a sensor said last is not what its segment does now: when this message, of its own topic, is without
       it, or when its topic is silent. */
    const bool lost = owner_.at(it->first) == source && seen.count(it->first) == 0;
    if (lost || now - it->second.at > longest) {
      it = latest_.erase(it);
      continue;
    }
    out.sensors.push_back(it->second.sensor);
    ++it;
  }
  inertial_pub_->publish(out);
}

void ImuNode::report()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  const std::chrono::duration<double> longest{params_.source_timeout};
  std::string silent;
  std::string unclear;
  for (const auto & source : sources_) {
    if (!source.sender.empty() && source.start.empty()) {
      unclear += (unclear.empty() ? "" : ", ") + source.topic;
    }
    if (std::chrono::steady_clock::now() - source.heard_at > longest) {
      silent += (silent.empty() ? "" : ", ") + source.topic;
    }
  }
  if (!silent.empty()) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "no data from " + silent;
  } else if (const auto lost = host_->silent(longest); !lost.empty()) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "no data from the sensor on " + lost.front();
  } else if (!unclear.empty()) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = "more than one program sends on " + unclear + ", or did a moment ago";
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = std::to_string(host_->calibrated()) + " of " + std::to_string(host_->units()) +
                     " segments calibrated";
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(status);
  diagnostics_pub_->publish(msg);
}

}  // namespace horus_human

RCLCPP_COMPONENTS_REGISTER_NODE(horus_human::ImuNode)
