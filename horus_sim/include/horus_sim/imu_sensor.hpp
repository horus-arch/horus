/**
 * @file imu_sensor.hpp
 * @brief Simulated inertial sensors on the legs of the person who wears the simulated exoskeleton.
 *
 * There is no person to measure, so each segment moves as the exoskeleton does: its angle in the sagittal plane
 * follows from the joint angles of the robot. Every sensor sits at the usual place of its segment, as the body
 * model of the demos writes it, with its strap slipped a little (`slipped`), and gives its orientation in a
 * frame with a heading of its own (`heading`). Each names its frame, `<node>_<segment>`, e.g. `imus_pelvis`.
 * The calibration has to find what it measures for its segment.
 *
 * Its gyroscopes read too much (`gyro_offset`), as real ones do. The service `~/calibrate` of the driver measures that
 * while the sensors are still, and takes it off from then on.
 *
 * `~/send_trigger` gives a pulse for a system that records by itself, as the sync output of a real driver does. Here
 * no pulse goes anywhere: only its time is on `~/trigger`.
 */

#ifndef HORUS_SIM__IMU_SENSOR_HPP_
#define HORUS_SIM__IMU_SENSOR_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "horus_sim/imu_sensor_parameters.hpp"
#include "horus_sim/sensor_node.hpp"
#include "human_msgs/msg/inertial_sensor_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/time_reference.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"

namespace horus_sim
{

/** @brief Publishes all the sensors in one message, at a fixed rate. */
class ImuSensor : public SensorNode
{
public:
  /**
   * @brief Make the node, unconfigured.
   * @param options  Options of the node.
   */
  explicit ImuSensor(const rclcpp::NodeOptions & options);

private:
  /**
   * @brief Read the settings, and make the sensors and their publisher.
   * @return False when `present` is false.
   */
  bool connect() override;

  /** @brief Start to follow the robot and to send. */
  void start() override;

  /** @brief Stop sending, and stop following the robot. */
  void stop() override;

  /** @brief Give up the publisher. */
  void disconnect() override;

  /** @brief One sensor: where it is, and how it is strapped on. */
  struct Sensor
  {
    std::string segment;       /**< the segment it is on, empty if none */
    std::string name;          /**< the segment, or imu_<number> when it is on none */
    tf2::Quaternion strapping; /**< how the sensor is really on its segment */
    tf2::Quaternion heading;   /**< of the frame in which it gives its orientation */
    std::vector<std::pair<double, std::string>>
      chain;                            /**< sign and joint of each angle that turns it */
    tf2::Vector3 offset{0.0, 0.0, 0.0}; /**< of its gyroscope, measured by `~/calibrate` [rad/s] */
    tf2::Vector3 first{
      0.0, 0.0, 0.0};                /**< what it read first in the calibration that runs [rad/s] */
    tf2::Vector3 sum{0.0, 0.0, 0.0}; /**< of all that it read in it [rad/s] */
  };

  using Trigger = std_srvs::srv::Trigger; /**< the type of both services */

  /** @brief A calibration of the gyroscopes that runs. It is answered at its end, so the node goes on sending. */
  struct Calibration
  {
    std::shared_ptr<rclcpp::Service<Trigger>> service; /**< gives the answer */
    std::shared_ptr<rmw_request_id_t> request;         /**< that is answered */
    std::chrono::steady_clock::time_point until;       /**< when it has collected enough */
    std::size_t samples{0};                            /**< of each sensor */
    bool moved{false};                                 /**< a sensor was not still */
  };

  /**
   * @brief Begin to measure the offset of the gyroscopes, or refuse it.
   * @param service  The service that was called.
   * @param request  Which request it is.
   */
  void calibrate(
    std::shared_ptr<rclcpp::Service<Trigger>> service, std::shared_ptr<rmw_request_id_t> request);

  /**
   * @brief Take what a gyroscope reads into the calibration that runs, if any.
   * @param sensor  The sensor.
   * @param rate    What it reads, with its offset [rad/s].
   */
  void collect(Sensor & sensor, const tf2::Vector3 & rate);

  /** @brief End the calibration when it has collected enough, and answer. */
  void finish();

  /**
   * @brief Answer the calibration that runs, and forget it.
   * @param success  Whether the offsets are used from now on.
   * @param message  For the operator: what was measured, or what went wrong.
   */
  void answer(bool success, const std::string & message);

  /**
   * @brief The angle of a segment about the axis to the left, or its rate.
   * @param sensor  The sensor on that segment.
   * @param values  Angles [rad] or rates [rad/s] of the joints of the robot, by name.
   * @return The sum over the joints between the pelvis and the segment. A joint that is not known counts as 0.
   */
  static double angle(
    const Sensor & sensor, const std::unordered_map<std::string, double> & values);

  /**
   * @brief Give a pulse and say when it was, or refuse it.
   * @param response  Whether it was given, and for the operator why not.
   */
  void sendTrigger(Trigger::Response & response);

  /** @brief Publish what every sensor measures now. The time is the one of this computer. */
  void publish();

  /* -- Settings -------------------------------- */
  std::shared_ptr<imu_sensor::ParamListener> listener_; /**< reads them */
  imu_sensor::Params params_;                           /**< the values */
  std::vector<Sensor> sensors_;                         /**< in the order of the settings */

  /* -- State ----------------------------------- */
  std::unordered_map<std::string, double> position_; /**< of the joints of the robot [rad] */
  std::unordered_map<std::string, double> velocity_; /**< of the joints of the robot [rad/s] */
  std::optional<Calibration> calibration_;           /**< the one that runs */

  /* -- ROS ------------------------------------- */
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_; /**< the robot */
  rclcpp_lifecycle::LifecyclePublisher<human_msgs::msg::InertialSensorArray>::SharedPtr
    inertial_pub_; /**< the sensors */
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::TimeReference>::SharedPtr
    trigger_pub_;                                        /**< when a pulse was */
  rclcpp::Service<Trigger>::SharedPtr calibrate_srv_;    /**< the offset of the gyroscopes */
  rclcpp::Service<Trigger>::SharedPtr send_trigger_srv_; /**< a pulse */
  rclcpp::TimerBase::SharedPtr timer_;                   /**< one message each time */
};

}  // namespace horus_sim

#endif  // HORUS_SIM__IMU_SENSOR_HPP_
