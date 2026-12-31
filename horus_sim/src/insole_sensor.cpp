/**
 * @file insole_sensor.cpp
 * @brief Implementation of InsoleSensor.
 */

#include "horus_sim/insole_sensor.hpp"

#include <chrono>
#include <cstddef>
#include <limits>

#include "rclcpp_components/register_node_macro.hpp"

namespace horus_sim
{

namespace
{

/** @brief Which part of the foot is on a cell. */
enum class Part
{
  HEEL,
  MIDFOOT,
  FOREFOOT
};

/** @brief One cell of an insole. */
struct Cell
{
  Part part;      /**< of the foot that is on it. The toes count with the forefoot */
  double forward; /**< from the back of the heel [m] */
  double outward; /**< from the middle of the insole to its outer side [m] */
};

/** the cells of one insole, from the heel to the toe */
constexpr std::array<Cell, 4> kCells{
  Cell{Part::HEEL, 0.03, 0.0}, Cell{Part::MIDFOOT, 0.10, 0.02}, Cell{Part::FOREFOOT, 0.18, 0.0},
  Cell{Part::FOREFOOT, 0.23, -0.02}};
constexpr std::size_t kHeel = 0;     /**< the cell that carries the load of the heel */
constexpr std::size_t kForefoot = 2; /**< the cell that carries the load of the forefoot */

}  // namespace

InsoleSensor::InsoleSensor(const rclcpp::NodeOptions & options)
: SensorNode("insoles", options),
  listener_(
    std::make_shared<insole_sensor::ParamListener>(get_node_parameters_interface(), get_logger())),
  params_(listener_->get_params())
{
  insoles_[0].side = "left";
  insoles_[1].side = "right";
}

bool InsoleSensor::connect()
{
  params_ = listener_->get_params();
  if (!params_.present) {
    return false;
  }
  contact_pub_ = create_publisher<FootContact>("~/foot_contact", rclcpp::QoS(10));
  for (auto & insole : insoles_) {
    insole.map_pub = create_publisher<TactileMap>("~/" + insole.side, rclcpp::QoS(10));
    insole.info_pub = create_publisher<TactileMapInfo>(
      "~/" + insole.side + "_info", rclcpp::QoS(1).reliable().transient_local());
  }
  return true;
}

void InsoleSensor::start()
{
  for (auto & insole : insoles_) {
    insole.info_pub->publish(info(insole.side));
  }
  timer_ =
    create_wall_timer(std::chrono::duration<double>(1.0 / params_.rate), [this]() { publish(); });
}

void InsoleSensor::stop()
{
  timer_.reset();
}

void InsoleSensor::disconnect()
{
  contact_pub_.reset();
  for (auto & insole : insoles_) {
    insole.map_pub.reset();
    insole.info_pub.reset();
  }
}

InsoleSensor::TactileMapInfo InsoleSensor::info(const std::string & side)
{
  TactileMapInfo msg;
  msg.header.stamp = now();
  msg.header.frame_id = side + "_insole";
  msg.device.name = side + "_insole";
  msg.device.manufacturer = "HORUS";
  msg.device.model = "simulated insole";
  msg.signal.calibrated = true; /* in newton */
  msg.location = side + "_foot";
  for (const auto & cell : kCells) {
    auto & position = msg.position.emplace_back();
    position.x = cell.forward;
    position.y = side == "left" ? cell.outward : -cell.outward; /* y is to the left */
  }
  return msg;
}

InsoleSensor::FootContact InsoleSensor::contact(
  const std::string & side, const TactileMap & touch) const
{
  FootContact msg;
  msg.header = touch.header;
  msg.side = side == "left" ? FootContact::SIDE_LEFT : FootContact::SIDE_RIGHT;
  double total = 0.0;
  double x = 0.0;
  double y = 0.0;
  std::array<double, 3> part{}; /* the force on each part of the foot [N] */
  for (std::size_t i = 0; i < kCells.size(); ++i) {
    const double force = touch.force[i];
    total += force;
    x += force * kCells[i].forward;
    y += force * (side == "left" ? kCells[i].outward : -kCells[i].outward); /* y is to the left */
    part[static_cast<std::size_t>(kCells[i].part)] += force;
  }
  const auto touches = [&](Part one) {
    return msg.contact && part[static_cast<std::size_t>(one)] >= params_.region_force;
  };
  msg.normal_force = static_cast<float>(total);
  msg.contact = total >= params_.contact_force;
  msg.regions_known = true;
  msg.heel_contact = touches(Part::HEEL);
  msg.midfoot_contact = touches(Part::MIDFOOT);
  msg.forefoot_contact = touches(Part::FOREFOOT);
  /* without contact there is no center of pressure: not a number, and not the 0 that a message starts with */
  constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();
  msg.center_of_pressure.x = msg.contact ? x / total : kUnknown;
  msg.center_of_pressure.y = msg.contact ? y / total : kUnknown;
  msg.center_of_pressure.z = msg.contact ? 0.0 : kUnknown;
  return msg;
}

void InsoleSensor::publish()
{
  if (listener_->is_old(params_)) {
    params_ = listener_->get_params();
  }
  const auto stamp = now();
  for (const auto & insole : insoles_) {
    const double load = insole.side == "left" ? params_.left_load : params_.right_load;
    TactileMap msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = insole.side + "_insole";
    for (std::size_t i = 0; i < kCells.size(); ++i) {
      double force = 0.0;
      if (i == kHeel) {
        force = load * (1.0 - params_.forward);
      } else if (i == kForefoot) {
        force = load * params_.forward;
      }
      msg.force.push_back(static_cast<float>(force));
    }
    insole.map_pub->publish(msg);
    contact_pub_->publish(contact(insole.side, msg));
  }
  sent();
}

}  // namespace horus_sim

RCLCPP_COMPONENTS_REGISTER_NODE(horus_sim::InsoleSensor)
