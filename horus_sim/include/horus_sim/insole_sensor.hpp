/**
 * @file insole_sensor.hpp
 * @brief Two simulated insoles, whose load can be set.
 *
 * Each insole gives the contact of its foot, computed from its own cells: the insole knows which of them are under the
 * heel, the midfoot and the forefoot. It also gives the force on every cell, and once where the cells are.
 *
 * There are four cells: under the heel, the midfoot, the forefoot and the big toe. The load of a foot is put on the
 * heel and on the forefoot; `forward` says how much of it is on the forefoot.
 */

#ifndef HORUS_SIM__INSOLE_SENSOR_HPP_
#define HORUS_SIM__INSOLE_SENSOR_HPP_

#include <array>
#include <memory>
#include <string>

#include "horus_sim/insole_sensor_parameters.hpp"
#include "horus_sim/sensor_node.hpp"
#include "human_msgs/msg/foot_contact.hpp"
#include "human_msgs/msg/tactile_map.hpp"
#include "human_msgs/msg/tactile_map_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

namespace horus_sim
{

/** @brief Publishes the contact of each foot and the force on its cells, and once where the cells are. */
class InsoleSensor : public SensorNode
{
public:
  /**
   * @brief Make the node, unconfigured.
   * @param options  Options of the node.
   */
  explicit InsoleSensor(const rclcpp::NodeOptions & options);

private:
  using FootContact = human_msgs::msg::FootContact;       /**< the contact of a foot */
  using TactileMap = human_msgs::msg::TactileMap;         /**< the forces */
  using TactileMapInfo = human_msgs::msg::TactileMapInfo; /**< the cells */

  /** @brief One insole. */
  struct Insole
  {
    std::string side;                                                    /**< left or right */
    rclcpp_lifecycle::LifecyclePublisher<TactileMap>::SharedPtr map_pub; /**< its forces */
    rclcpp_lifecycle::LifecyclePublisher<TactileMapInfo>::SharedPtr
      info_pub; /**< its cells, kept for who comes later */
  };

  /**
   * @brief Read the settings and make the publishers of both insoles.
   * @return False when `present` is false.
   */
  bool connect() override;

  /** @brief Say once what the cells of each insole are, and start to send. */
  void start() override;

  /** @brief Stop sending. */
  void stop() override;

  /** @brief Give up the publishers. */
  void disconnect() override;

  /**
   * @brief What the cells of an insole are.
   * @param side  left or right.
   * @return The description.
   */
  TactileMapInfo info(const std::string & side);

  /**
   * @brief The contact of a foot, from the cells of its insole.
   * @param side    left or right.
   * @param touch   The force on every cell.
   * @return Force, center of pressure, and which parts of the foot touch the ground.
   */
  FootContact contact(const std::string & side, const TactileMap & touch) const;

  /** @brief Publish the contact and the cells of both insoles. */
  void publish();

  /* -- Settings -------------------------------- */
  std::shared_ptr<insole_sensor::ParamListener> listener_; /**< reads them */
  insole_sensor::Params params_;                           /**< the values */

  /* -- ROS ------------------------------------- */
  rclcpp_lifecycle::LifecyclePublisher<FootContact>::SharedPtr contact_pub_; /**< both feet */
  std::array<Insole, 2> insoles_;                                            /**< left and right */
  rclcpp::TimerBase::SharedPtr timer_; /**< one message of each insole each time */
};

}  // namespace horus_sim

#endif  // HORUS_SIM__INSOLE_SENSOR_HPP_
