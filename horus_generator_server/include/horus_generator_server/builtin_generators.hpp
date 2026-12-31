/**
 * @file builtin_generators.hpp
 * @brief The movements that the server makes itself, without a plugin: a trajectory that another program made, and
 *        staying where the last movement ended.
 */

#ifndef HORUS_GENERATOR_SERVER__BUILTIN_GENERATORS_HPP_
#define HORUS_GENERATOR_SERVER__BUILTIN_GENERATORS_HPP_

#include <string>
#include <utility>

#include "horus_generator_core/generator.hpp"
#include "horus_generator_core/joint_path.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace horus_generator_server
{

/** @brief Generator of a trajectory that another program made. */
class Trajectory : public horus_generator_core::Generator
{
public:
  /**
   * @brief From the message.
   * @param msg  Points by joint. A point at the very start is ignored: the movement starts where the joints are.
   * @throws std::invalid_argument when the points are not valid.
   */
  explicit Trajectory(const trajectory_msgs::msg::JointTrajectory & msg);

  /** @brief Nothing to read: the points came with the goal. */
  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr &, const std::string &) override
  {
  }

  /** @brief Begin. @param now Where the joints are. */
  void start(const horus_generator_core::JointStates & now) override { path_.start(now); }

  /** @brief Move on. @param period Time since the last call [s]. @return The positions. */
  horus_generator_core::JointCommands update(
    const horus_generator_core::Measurements &, double period) override
  {
    return path_.update(period);
  }

  /** @brief Whether it is over. @return True from the last point on. */
  [[nodiscard]] bool finished() const override { return path_.finished(); }

  /** @brief Part of the time that passed. @return 0 to 1. */
  [[nodiscard]] double progress() const override { return path_.progress(); }

private:
  horus_generator_core::JointPath path_; /**< the movement */
};

/** @brief Generator that keeps giving the same commands, until something else moves the device. */
class Stay : public horus_generator_core::Generator
{
public:
  /** @brief What to give. @param commands Again and again. */
  explicit Stay(horus_generator_core::JointCommands commands) : commands_(std::move(commands)) {}

  /** @brief Nothing to read. */
  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr &, const std::string &) override
  {
  }

  /** @brief Nothing to begin. */
  void start(const horus_generator_core::JointStates &) override {}

  /** @brief The same as before. @return The commands. */
  horus_generator_core::JointCommands update(
    const horus_generator_core::Measurements &, double) override
  {
    return commands_;
  }

private:
  horus_generator_core::JointCommands commands_; /**< what it gives */
};

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__BUILTIN_GENERATORS_HPP_
