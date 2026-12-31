/**
 * @file register_leaves.hpp
 * @brief The leaves of HORUS: each is in a file of its own, and adds itself to the factory of the trees.
 */

#ifndef REGISTER_LEAVES_HPP_
#define REGISTER_LEAVES_HPP_

#include "behaviortree_cpp/bt_factory.h"

namespace horus_bt
{

/** @brief Add the leaf ExecuteBehavior to a factory. @param factory Of the trees. */
void registerExecuteBehavior(BT::BehaviorTreeFactory & factory);

/** @brief Add the leaf Calibrate to a factory. @param factory Of the trees. */
void registerCalibrate(BT::BehaviorTreeFactory & factory);

/** @brief Add the leaf AtPose to a factory. @param factory Of the trees. */
void registerAtPose(BT::BehaviorTreeFactory & factory);

/** @brief Add the leaf SendTrigger to a factory. @param factory Of the trees. */
void registerSendTrigger(BT::BehaviorTreeFactory & factory);

}  // namespace horus_bt

#endif  // REGISTER_LEAVES_HPP_
