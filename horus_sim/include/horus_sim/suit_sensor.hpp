/**
 * @file suit_sensor.hpp
 * @brief A simulated suit that gives the joint angles of the person itself.
 *
 * It is an example of a sensor with a finished result: it needs no calibration and no estimator of HORUS. The person
 * moves as the simulated robot does, so the suit gives the angles of the joints that the robot has.
 */

#ifndef HORUS_SIM__SUIT_SENSOR_HPP_
#define HORUS_SIM__SUIT_SENSOR_HPP_

#include <map>
#include <memory>
#include <string>

#include "horus_sim/sensor_node.hpp"
#include "horus_sim/suit_sensor_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace horus_sim
{

/** @brief Publishes the joint angles of the person, which follow the robot. */
class SuitSensor : public SensorNode
{
public:
  /**
   * @brief Make the node, unconfigured.
   * @param options  Options of the node.
   */
  explicit SuitSensor(const rclcpp::NodeOptions & options);

private:
  using JointState =
    sensor_msgs::msg::JointState; /**< the angles, of the robot and of the person */

  /**
   * @brief Read the settings and make the publisher.
   * @return False when `present` is false.
   */
  bool connect() override;

  /** @brief Follow the robot, and start to send. */
  void start() override;

  /** @brief Stop sending. */
  void stop() override;

  /** @brief Give up the publisher. */
  void disconnect() override;

  /** @brief Publish every joint that is measured at this moment. */
  void publish();

  /* -- Settings -------------------------------- */
  std::shared_ptr<suit_sensor::ParamListener> listener_; /**< reads them */
  suit_sensor::Params params_;                           /**< the values */

  /* -- State ----------------------------------- */
  std::map<std::string, double> angles_; /**< of each joint of the robot, the last one [rad] */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<JointState>::SharedPtr robot_sub_;                  /**< its joints */
  rclcpp_lifecycle::LifecyclePublisher<JointState>::SharedPtr joints_pub_; /**< of the person */
  rclcpp::TimerBase::SharedPtr timer_; /**< one message each time */
};

}  // namespace horus_sim

#endif  // HORUS_SIM__SUIT_SENSOR_HPP_
