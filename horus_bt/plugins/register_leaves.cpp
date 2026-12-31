/**
 * @file register_leaves.cpp
 * @brief The leaves of HORUS, as a plugin of BehaviorTree.CPP.
 */

#include "register_leaves.hpp"

#include "behaviortree_cpp/bt_factory.h"

/** @brief Add the leaves to the factory of the trees. */
BT_REGISTER_NODES(factory)
{
  horus_bt::registerExecuteBehavior(factory);
  horus_bt::registerCalibrate(factory);
  horus_bt::registerAtPose(factory);
  horus_bt::registerSendTrigger(factory);
}
