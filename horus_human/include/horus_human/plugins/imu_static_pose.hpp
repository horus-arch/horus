/**
 * @file imu_static_pose.hpp
 * @brief Calibration of an inertial sensor from its strapping and a pose in which the person stands still.
 *
 * Every sensor names its own frame in its header, and the body model has a line for it: on which segment it is
 * strapped, and turned how (`sensors` of horus_human_description). The frames of the body model give that
 * strapping. While it collects, the person stands upright and still, so the axis z of every segment points up,
 * with the feet parallel and the knees and the pelvis forward, so that every segment faces the same way.
 * Gravity, seen by the sensor, then corrects the tilt of the written strapping; a turn of the strap about the
 * vertical is not seen, and stays as it was written. The heading of the sensor in that pose is taken as the
 * direction in which the person faces. From then on the orientation is the one of the segment, in a frame whose
 * x is where the person faced in the pose and whose z points up, and the vectors are in the axes of the segment.
 *
 * A sensor without orientation is aligned from its accelerometer: its vectors are given in the axes of the
 * segment, and its orientation stays not a number.
 */

#ifndef HORUS_HUMAN__PLUGINS__IMU_STATIC_POSE_HPP_
#define HORUS_HUMAN__PLUGINS__IMU_STATIC_POSE_HPP_

#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "horus_human/calibration_types.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2/buffer_core.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace horus_human
{

/** @brief Turns what a sensor measures into what its segment does, from its strapping and a still pose. */
class ImuStaticPose : public InertialCalibration
{
public:
  /**
   * @brief Make it.
   * @param frames  The frames to read the strapping from. Empty: those of the system, from configure().
   */
  explicit ImuStaticPose(std::shared_ptr<tf2::BufferCore> frames = nullptr);

  /**
   * @brief Read the settings, and listen to the frames of the system unless frames were given.
   * @param node  The node that hosts it.
   * @param name  Name of the calibration: its settings are the parameters `<name>.*`.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Start to collect what a sensor measures.
   * @param unit  The segment that the sensor is on.
   */
  void begin(const std::string & unit) override;

  /**
   * @brief Take one sample: its frame, its orientation and its acceleration. What is not a number is left out.
   * @param unit    The segment.
   * @param sample  What the sensor measured.
   */
  void add(const std::string & unit, const human_msgs::msg::InertialSensor & sample) override;

  /**
   * @brief Give the strapping, corrected by gravity, and the heading of the sensor in the pose.
   * @param unit  The segment.
   * @return `sensor_in_segment` (x, y, z, w) and `heading` [rad], or why there is none: no frame, no written
   *         strapping, a strapping on another segment, too large a correction, or the sensor moved.
   */
  horus_calibration_core::Result finish(const std::string & unit) override;

  /**
   * @brief Use a result from now on.
   * @param unit  The segment.
   * @param data  With `sensor_in_segment`, four numbers of length one, and `heading`, one number or not a
   *              number for a sensor without orientation.
   * @return False when it has no such values: also for a file with only the pose, without the strapping.
   */
  bool load(const std::string & unit, const YAML::Node & data) override;

  /**
   * @brief Whether a result counts only until the sensor starts again: without a magnetometer a sensor chooses its
   *        heading anew each time, and two segments would then stand turned against each other.
   * @param data  A result.
   * @return False with `common_heading`, and for a sensor without orientation, which has no heading.
   */
  [[nodiscard]] bool untilRestart(const YAML::Node & data) const override;

  /**
   * @brief Give the orientation and the vectors of the segment in place of those of the sensor.
   * @param unit    The segment.
   * @param sample  Changed in place. Its frame becomes the one of the segment.
   * @return False when the segment has no result.
   */
  bool apply(const std::string & unit, human_msgs::msg::InertialSensor & sample) const override;

private:
  /** @brief What is collected of one sensor. */
  struct Collected
  {
    std::string frame;                         /**< the frame that the sensor names */
    std::vector<tf2::Quaternion> orientations; /**< of the sensor */
    std::vector<tf2::Vector3> accelerations;   /**< [m/s^2] */
  };

  /** @brief The result for one segment. */
  struct Alignment
  {
    tf2::Quaternion sensor_in_segment; /**< the strapping, corrected */
    /** of the sensor in the pose [rad], not a number without orientation */
    double heading{std::numeric_limits<double>::quiet_NaN()};
  };

  double still_{0.05};                      /**< largest turn of a sensor while it collects [rad] */
  double max_correction_{0.6};              /**< largest correction of a written strapping [rad] */
  bool common_heading_{false};              /**< a new start does not change the heading */
  std::string prefix_{"human_"};            /**< of the frames of the segments */
  std::shared_ptr<tf2::BufferCore> frames_; /**< where the strapping is read */
  std::shared_ptr<tf2_ros::TransformListener> listener_; /**< fills frames_ */
  std::map<std::string, Collected> collected_;           /**< by segment */
  std::map<std::string, Alignment> aligned_;             /**< in use, by segment */
};

}  // namespace horus_human

#endif  // HORUS_HUMAN__PLUGINS__IMU_STATIC_POSE_HPP_
