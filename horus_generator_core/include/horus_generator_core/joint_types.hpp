/**
 * @file joint_types.hpp
 * @brief Where joints are and what they should do. Plain types, without ROS.
 */

#ifndef HORUS_GENERATOR_CORE__JOINT_TYPES_HPP_
#define HORUS_GENERATOR_CORE__JOINT_TYPES_HPP_

#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace horus_generator_core
{

/** @brief Where a joint is. */
struct JointState
{
  double position{0.0}; /**< [rad] */
  double velocity{0.0}; /**< [rad/s] */
  double effort{0.0};   /**< torque [Nm]; 0 when the device does not measure it */
};

/** @brief Where the joints are, by name. */
using JointStates = std::unordered_map<std::string, JointState>;

/** @brief What a device measures now. */
struct Measurements
{
  JointStates joints; /**< by name; a joint whose position is not known is left out */
  std::unordered_map<std::string, double>
    values; /**< every other value that the device reports, as `<name>/<interface>` */

  /**
   * @brief A joint that must be known.
   * @param name  Of the joint.
   * @return Where it is.
   * @throws std::runtime_error when its position is not known: the behavior then fails, and says so.
   */
  const JointState & joint(const std::string & name) const
  {
    const auto found = joints.find(name);
    if (found == joints.end()) {
      throw std::runtime_error("the position of " + name + " is not known");
    }
    return found->second;
  }
};

/** @brief What one joint should do. */
struct JointCommand
{
  std::string joint;                /**< name */
  std::string quantity{"position"}; /**< its interface: position, effort, current... */
  double value{0.0};                /**< [rad], [rad/s] or [Nm] */
};

/** @brief What the joints should do. One that is left out rests, as between two behaviors (`on_idle` of horus_control). */
using JointCommands = std::vector<JointCommand>;

}  // namespace horus_generator_core

#endif  // HORUS_GENERATOR_CORE__JOINT_TYPES_HPP_
