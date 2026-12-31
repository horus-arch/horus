/**
 * @file shutdown.hpp
 * @brief What a node must respect when its program is told to end while it works.
 *
 * On a signal, rclcpp shuts the context down on a thread of its own, and the EventsCBGExecutor removes its nodes
 * there: for each callback group it holds the lock of the group and, one at a time, a reference to each entity of
 * it. When the main thread destroys the node at the same moment, that reference can be the last one of an action
 * server or client. Its deleter then removes it from the group, which asks for the lock that the same thread
 * holds, and the process hangs until it is killed (seen with rclcpp 28.1.23, ROS 2 Jazzy).
 *
 * `rclcpp::Context::shutdown()` holds a lock of the context from its start to its end, also while the executor
 * removes its nodes. So a second call waits until the first one is done, and then returns at once.
 */

#ifndef HORUS_COMMON__SHUTDOWN_HPP_
#define HORUS_COMMON__SHUTDOWN_HPP_

#include "rclcpp/context.hpp"
#include "rclcpp/exceptions.hpp"

namespace horus_common
{

/**
 * @brief When the context is shutting down, wait until its shutdown has ended. Call it first in the destructor of
 *        what owns action servers or action clients, so that they go only after the executor let them go.
 * @param context  The context of the node. Nothing happens while it is valid, such as when a node is unloaded.
 */
inline void awaitShutdown(const rclcpp::Context::SharedPtr & context)
{
  if (context && !context->is_valid()) {
    static_cast<void>(context->shutdown("awaited"));
  }
}

/**
 * @brief Send the feedback of an action, and leave it out when the program was told to end meanwhile. A publisher of
 *        rclcpp does this itself; a goal throws, which would end the program with an error.
 * @param context  The context of the node.
 * @param send     Sends it. An error while the context is valid goes on to the caller.
 */
template <typename Send>
void sendUnlessShutdown(const rclcpp::Context::SharedPtr & context, const Send & send)
{
  try {
    send();
  } catch (const rclcpp::exceptions::RCLError &) {
    if (context->is_valid()) {
      throw;
    }
  }
}

}  // namespace horus_common

#endif  // HORUS_COMMON__SHUTDOWN_HPP_
