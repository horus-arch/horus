/**
 * @file device_client.hpp
 * @brief Asks the generator server of one device for behaviors, and follows where its joints are.
 *
 * There is one client per device for the whole life of the supervisor, shared by all trees: a new client would first
 * have to find its server, and a behavior that makes the device safe would wait for that.
 *
 * Nothing here blocks. The answers arrive in a callback group of their own, on the executor of the node, and so do
 * the positions of the joints, in another.
 */

#ifndef HORUS_BT__DEVICE_CLIENT_HPP_
#define HORUS_BT__DEVICE_CLIENT_HPP_

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "horus_bt/action_run.hpp"
#include "horus_msgs/action/execute_behavior.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace horus_bt
{

/** @brief One behavior that was asked for. */
using BehaviorRun = ActionRun<horus_msgs::action::ExecuteBehavior>;

/** @brief The generator server of one device. */
class DeviceClient
{
public:
  /**
   * @brief Connect.
   * @param node              The node to use. Its executor must run callback groups in parallel.
   * @param device            Name of the device: its server is `/devices/<device>/generator_server`.
   * @param position_timeout  A position that is not a number counts as the one before for this time [s].
   */
  DeviceClient(
    const rclcpp::Node::SharedPtr & node, const std::string & device, double position_timeout);

  /** @brief Wait for a shutdown that has begun, before the clients go (see horus_common/shutdown.hpp). */
  ~DeviceClient();

  DeviceClient(const DeviceClient &) = delete;             /**< it owns its clients */
  DeviceClient & operator=(const DeviceClient &) = delete; /**< it owns its clients */

  /**
   * @brief Whether the server is there.
   * @return True when it can take a behavior.
   */
  bool ready() const;

  /**
   * @brief Ask for a behavior.
   * @param behavior  Its name.
   * @param speed     How fast, as a share of its own speed; 0: its own speed.
   * @param inputs    The values that it starts with, by the names of its inputs.
   * @return The run, to follow and to cancel.
   */
  std::shared_ptr<BehaviorRun> run(
    const std::string & behavior, double speed = 0.0,
    const std::map<std::string, double> & inputs = {});

  /**
   * @brief Ask the behavior that runs to end when it is ready: a walk completes its stride. Its run says when it ended.
   * @return Whether the server does it, once it answers. Without a server the answer is no, at once.
   */
  std::future<bool> finish();

  /**
   * @brief Cancel every movement, whoever asked for it: a tree, the page of the operator or another program.
   * @param time  Only those that the server accepted before this time, so that a newer one goes on.
   */
  void cancelBefore(const rclcpp::Time & time);

  /**
   * @brief Follow where the joints are, from now on: `/devices/<device>/joint_states`. Only a step that needs it
   *        calls it, when its tree is loaded, so that the positions are there when it runs. Again: nothing changes.
   */
  void watch();

  /**
   * @brief Where the joints are. Any thread.
   * @param age  Set to how old they are [s]; infinite when none arrived.
   * @return The position of each joint, by name [rad] or [m]. Not a number: it is not known.
   */
  std::map<std::string, double> positions(double & age) const;

private:
  using Trajectory =
    control_msgs::action::FollowJointTrajectory; /**< movements of other programs */

  rclcpp::Context::SharedPtr context_;                        /**< of the node */
  rclcpp::CallbackGroup::SharedPtr group_;                    /**< for the answers */
  BehaviorRun::Client::SharedPtr behaviors_;                  /**< by name */
  rclcpp_action::Client<Trajectory>::SharedPtr trajectories_; /**< by points */
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr finish_;  /**< for finish() */

  rclcpp::Node::WeakPtr node_;                     /**< for watch() */
  std::mutex watching_;                            /**< one watch() at a time */
  std::string device_;                             /**< name */
  std::chrono::duration<double> position_timeout_; /**< see the constructor */
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_; /**< after watch() */
  mutable std::mutex mutex_;                                             /**< for what follows */
  std::map<std::string, double> positions_; /**< the newest, by joint */
  std::map<std::string, std::chrono::steady_clock::time_point>
    known_at_; /**< when the position of each joint was a number the last time */
  std::chrono::steady_clock::time_point heard_at_; /**< when they arrived */
  bool heard_{false};                              /**< they arrived once */
};

}  // namespace horus_bt

#endif  // HORUS_BT__DEVICE_CLIENT_HPP_
