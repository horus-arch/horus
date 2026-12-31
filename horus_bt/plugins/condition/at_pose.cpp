/**
 * @file at_pose.cpp
 * @brief The leaf AtPose.
 */

#include <cmath>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "horus_bt/context.hpp"
#include "leaf_settings.hpp"
#include "register_leaves.hpp"

namespace horus_bt
{

namespace
{
constexpr char kPose[] = "pose=\"<joint>=<position> ...\""; /**< a setting of AtPose */

/**
 * @brief Write a number for people.
 * @param value  The number.
 * @return It with three decimals.
 */
std::string text(double value)
{
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << value;
  return out.str();
}
}  // namespace

/**
 * @brief Whether the joints of a device are at a pose, each within a tolerance. It moves nothing, and does not wait:
 *        a protocol that must wait for the pose retries it.
 *
 * `<AtPose pose="right_knee_sagittal=0.1 left_knee_sagittal=0.1" tolerance="0.05"/>`
 */
class AtPose : public BT::ConditionNode
{
public:
  /**
   * @brief Check the settings, so that a wrong one is found when the tree is loaded, and follow the joints.
   * @param name    Of the leaf.
   * @param config  Of the leaf.
   */
  AtPose(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config), context_(context(config))
  {
    const auto pose = config.input_ports.find("pose");
    if (pose == config.input_ports.end()) {
      throw std::invalid_argument(std::string("AtPose needs ") + kPose);
    }
    if (!isBlackboardPointer(pose->second)) {
      readNumbers(pose->second, "AtPose", kPose);
    }
    const auto tolerance = config.input_ports.find("tolerance");
    if (tolerance != config.input_ports.end() && !isBlackboardPointer(tolerance->second)) {
      static_cast<void>(readTolerance());
    }
    const auto device = config.input_ports.find("device");
    if (device == config.input_ports.end() || !isBlackboardPointer(device->second)) {
      deviceOf(*context_, getInput<std::string>("device"), "AtPose")->watch();
    }
  }

  /**
   * @brief The settings.
   * @return The ports.
   */
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("pose", "<joint>=<position> for each joint, by name [rad] or [m]"),
      BT::InputPort<double>("tolerance", 0.05, "most that each joint may be away [rad] or [m]"),
      BT::InputPort<std::string>("device", "name; not needed when there is only one")};
  }

  /**
   * @brief Compare where the joints are with the pose.
   * @return SUCCESS when every joint is within the tolerance, FAILURE with the reason when one is not.
   */
  BT::NodeStatus tick() override
  {
    std::map<std::string, double> pose;
    double tolerance = 0.0;
    std::shared_ptr<DeviceClient> device;
    try {
      pose = readNumbers(getInput<std::string>("pose").value(), "AtPose", kPose);
      tolerance = readTolerance();
      device = deviceOf(*context_, getInput<std::string>("device"), "AtPose");
    } catch (const std::exception & e) {
      return fail(e.what());
    }
    device->watch();
    double age = 0.0;
    const auto positions = device->positions(age);
    if (age > context_->timeouts.joint_states) {
      return fail("no positions of the joints");
    }
    for (const auto & [joint, wanted] : pose) {
      const auto at = positions.find(joint);
      if (at == positions.end()) {
        return fail("the device has no joint " + joint);
      }
      if (!std::isfinite(at->second)) {
        return fail("the position of " + joint + " is not known");
      }
      if (std::abs(at->second - wanted) > tolerance) {
        return fail(
          joint + " is at " + text(at->second) + ", not at " + text(wanted) + " within " +
          text(tolerance));
      }
    }
    return BT::NodeStatus::SUCCESS;
  }

private:
  /**
   * @brief Read the tolerance.
   * @return It [rad] or [m].
   * @throws std::invalid_argument when it is not a positive number.
   */
  [[nodiscard]] double readTolerance() const
  {
    const auto tolerance = getInput<double>("tolerance");
    if (!tolerance || !(tolerance.value() > 0.0) || !std::isfinite(tolerance.value())) {
      throw std::invalid_argument("AtPose: the tolerance must be a positive number");
    }
    return tolerance.value();
  }

  /**
   * @brief Fail, and say why.
   * @param why  For the operator.
   * @return FAILURE.
   */
  BT::NodeStatus fail(const std::string & why)
  {
    context_->problem = "AtPose: " + why;
    return BT::NodeStatus::FAILURE;
  }

  std::shared_ptr<Context> context_; /**< node and devices */
};

void registerAtPose(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<AtPose>("AtPose");
}

}  // namespace horus_bt
