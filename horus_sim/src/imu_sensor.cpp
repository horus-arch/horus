/**
 * @file imu_sensor.cpp
 * @brief Implementation of ImuSensor.
 */

#include "horus_sim/imu_sensor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_sim
{

namespace
{

constexpr double kGravity = 9.81; /**< [m/s^2] */
constexpr double kStill = 0.05; /**< a sensor whose rate changes by more than this moves [rad/s] */

/**
 * @brief The joints that turn a part of a leg, with the sign of each.
 *
 * Flexion is positive in every joint: it moves the thigh forward, the shank backward and the toes up.
 * @param part  upper_leg, lower_leg or foot. Anything else, such as the pelvis, is turned by no joint.
 * @return Sign and joint, from the hip down.
 */
std::vector<std::pair<double, std::string>> chain(const std::string & part)
{
  if (part == "upper_leg") {
    return {{-1.0, "hip"}};
  }
  if (part == "lower_leg") {
    return {{-1.0, "hip"}, {1.0, "knee"}};
  }
  if (part == "foot") {
    return {{-1.0, "hip"}, {1.0, "knee"}, {-1.0, "ankle"}};
  }
  return {};
}

/**
 * @brief Where a sensor is usually strapped on a segment, and how it is turned there, as roll, pitch and yaw in
 *        the axes of the segment (x forward, y left, z up). Its own axes: x along the housing, z out of its top.
 *
 * The body model of the demos has the same lines (`sensors` of horus_human_description).
 * @param segment  The segment.
 * @return The rotation of the sensor on the segment.
 */
tf2::Quaternion usual(const std::string & segment)
{
  constexpr double kQuarter = M_PI / 2.0;
  tf2::Quaternion strapping;
  if (segment == "pelvis") {
    strapping.setRPY(0.0, -kQuarter, 0.0); /* flat on the sacrum: x up, z backward */
  } else if (segment == "right_upper_leg") {
    strapping.setRPY(kQuarter, -kQuarter, 0.0); /* outside, above the knee: x up, z to the right */
  } else if (segment == "left_upper_leg") {
    strapping.setRPY(-kQuarter, -kQuarter, 0.0); /* outside, above the knee: x up, z to the left */
  } else if (segment.size() > 9 && segment.substr(segment.size() - 9) == "lower_leg") {
    strapping.setRPY(M_PI, -kQuarter, 0.0); /* flat on the shin: x up, z forward */
  } else {
    strapping.setRPY(0.0, 0.0, 0.0); /* the foot on its bridge, or any other: x forward, z up */
  }
  return strapping;
}

/**
 * @brief Write a vector into a message.
 * @param vector  The vector.
 * @return The message.
 */
geometry_msgs::msg::Vector3 message(const tf2::Vector3 & vector)
{
  geometry_msgs::msg::Vector3 msg;
  msg.x = vector.x();
  msg.y = vector.y();
  msg.z = vector.z();
  return msg;
}

}  // namespace

ImuSensor::ImuSensor(const rclcpp::NodeOptions & options)
: SensorNode("imus", options),
  listener_(
    std::make_shared<imu_sensor::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
  /* Always there, also before the sensors are: the operator then reads why it cannot be done. */
  calibrate_srv_ = create_service<Trigger>(
    "~/calibrate",
    [this](
      std::shared_ptr<rclcpp::Service<Trigger>> service, std::shared_ptr<rmw_request_id_t> request,
      const Trigger::Request::SharedPtr /*empty*/) { calibrate(service, request); });
  send_trigger_srv_ = create_service<Trigger>(
    "~/send_trigger",
    [this](const Trigger::Request::SharedPtr /*empty*/, const Trigger::Response::SharedPtr answer) {
      sendTrigger(*answer);
    });
}

bool ImuSensor::connect()
{
  params_ = listener_->get_params();
  if (!params_.present) {
    return false;
  }
  sensors_.clear();
  for (std::size_t i = 0; i < params_.segments.size(); ++i) {
    Sensor sensor;
    sensor.segment = params_.segments[i];
    /* named by its segment; one on no segment, or on a segment that has one already, by its number */
    const bool first = std::none_of(
      sensors_.begin(), sensors_.end(),
      [&sensor](const Sensor & other) { return other.name == sensor.segment; });
    sensor.name =
      !sensor.segment.empty() && first ? sensor.segment : "imu_" + std::to_string(i + 1);
    /* the strap slipped to the side; and each sensor has a heading of its own, as without magnetometer */
    sensor.strapping =
      tf2::Quaternion(tf2::Vector3(1.0, 0.0, 0.0), params_.slipped) * usual(sensor.segment);
    sensor.heading =
      tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), params_.heading * static_cast<double>(i + 1));
    const auto split = sensor.segment.find('_');
    const std::string side = sensor.segment.substr(0, split);
    if (split != std::string::npos && (side == "left" || side == "right")) {
      for (const auto & [sign, joint] : chain(sensor.segment.substr(split + 1))) {
        sensor.chain.emplace_back(sign, side + "_" + joint + "_sagittal");
      }
    }
    sensors_.push_back(std::move(sensor));
  }
  inertial_pub_ =
    create_publisher<human_msgs::msg::InertialSensorArray>("~/inertial", rclcpp::QoS(10));
  trigger_pub_ = create_publisher<sensor_msgs::msg::TimeReference>("~/trigger", rclcpp::QoS(10));
  return true;
}

void ImuSensor::start()
{
  joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    params_.joint_states, rclcpp::QoS(1).best_effort(),
    [this](const sensor_msgs::msg::JointState & msg) {
      for (std::size_t i = 0; i < msg.name.size(); ++i) {
        if (i < msg.position.size()) {
          position_[msg.name[i]] = msg.position[i];
        }
        if (i < msg.velocity.size()) {
          velocity_[msg.name[i]] = msg.velocity[i];
        }
      }
    });
  timer_ =
    create_wall_timer(std::chrono::duration<double>(1.0 / params_.rate), [this]() { publish(); });
}

void ImuSensor::stop()
{
  timer_.reset();
  joints_sub_.reset();
  if (calibration_) {
    answer(false, "the sensors were stopped");
  }
}

void ImuSensor::disconnect()
{
  inertial_pub_.reset();
  trigger_pub_.reset();
}

double ImuSensor::angle(
  const Sensor & sensor, const std::unordered_map<std::string, double> & values)
{
  double sum = 0.0;
  for (const auto & [sign, joint] : sensor.chain) {
    const auto value = values.find(joint);
    sum += value == values.end() ? 0.0 : sign * value->second;
  }
  return sum;
}

void ImuSensor::calibrate(
  std::shared_ptr<rclcpp::Service<Trigger>> service, std::shared_ptr<rmw_request_id_t> request)
{
  std::string refused;
  if (!timer_) {
    refused = "the sensors send nothing: start them first";
  } else if (calibration_) {
    refused = "it is calibrated already";
  }
  if (!refused.empty()) {
    Trigger::Response response;
    response.message = refused;
    service->send_response(*request, response);
    return;
  }
  calibration_ = Calibration{};
  calibration_->service = std::move(service);
  calibration_->request = std::move(request);
  calibration_->until = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                          std::chrono::duration<double>(params_.calibration_duration));
}

void ImuSensor::collect(Sensor & sensor, const tf2::Vector3 & rate)
{
  if (!calibration_) {
    return;
  }
  if (calibration_->samples == 0) {
    sensor.first = rate;
    sensor.sum.setZero();
  }
  sensor.sum += rate;
  calibration_->moved = calibration_->moved || (rate - sensor.first).length() > kStill;
}

void ImuSensor::finish()
{
  if (!calibration_) {
    return;
  }
  ++calibration_->samples;
  if (calibration_->moved) {
    answer(false, "a sensor moved: keep all of them still, and try again");
    return;
  }
  if (std::chrono::steady_clock::now() < calibration_->until) {
    return;
  }
  double largest = 0.0;
  for (auto & sensor : sensors_) {
    sensor.offset = sensor.sum / static_cast<double>(calibration_->samples);
    largest = std::max(largest, sensor.offset.length());
  }
  char text[80];
  std::snprintf(
    text, sizeof(text), "%zu sensors, largest offset %.3f rad/s", sensors_.size(), largest);
  answer(true, text);
}

void ImuSensor::answer(bool success, const std::string & message)
{
  Trigger::Response response;
  response.success = success;
  response.message = message;
  calibration_->service->send_response(*calibration_->request, response);
  calibration_.reset();
}

void ImuSensor::sendTrigger(Trigger::Response & response)
{
  if (!timer_) {
    response.message = "the sensors send nothing: start them first";
    return;
  }
  sensor_msgs::msg::TimeReference msg;
  msg.header.stamp = now();
  msg.source = "sync_output";
  trigger_pub_->publish(msg);
  response.success = true;
}

void ImuSensor::publish()
{
  constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
  const tf2::Vector3 left(0.0, 1.0, 0.0);
  human_msgs::msg::InertialSensorArray msg;
  msg.header.stamp = now();
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    auto & sensor = sensors_[i];
    /* the sensor in its frame = the segment in the world, then the sensor on the segment */
    const tf2::Quaternion orientation =
      sensor.heading * tf2::Quaternion(left, angle(sensor, position_)) * sensor.strapping;
    auto & out = msg.sensors.emplace_back();
    out.header.stamp = msg.header.stamp;
    out.header.frame_id =
      std::string(get_name()) + "_" + sensor.name; /* its own frame, e.g. imus_pelvis */
    out.name = sensor.name;
    out.segment.name = sensor.segment;
    out.orientation.x = orientation.x();
    out.orientation.y = orientation.y();
    out.orientation.z = orientation.z();
    out.orientation.w = orientation.w();
    const tf2::Vector3 rate =
      tf2::quatRotate(sensor.strapping.inverse(), left * angle(sensor, velocity_)) +
      tf2::Vector3(params_.gyro_offset, params_.gyro_offset, params_.gyro_offset);
    collect(sensor, rate);
    out.angular_velocity = message(rate - sensor.offset);
    out.linear_acceleration =
      message(tf2::quatRotate(orientation.inverse(), tf2::Vector3(0.0, 0.0, kGravity)));
    out.magnetic_field.x = out.magnetic_field.y = out.magnetic_field.z = kUnknown;
  }
  inertial_pub_->publish(msg);
  sent();
  finish();
}

}  // namespace horus_sim

RCLCPP_COMPONENTS_REGISTER_NODE(horus_sim::ImuSensor)
