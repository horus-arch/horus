/**
 * @file executor.hpp
 * @brief The executor every HORUS component uses, in one place.
 *
 * HORUS runs everything on rclcpp's EventsCBGExecutor (in rclcpp since Jazzy 28.1): event driven,
 * parallel per callback group, with a lower CPU load than the SingleThreaded and MultiThreaded
 * executors. Node executables get it from `horus_register_node()`; code that needs an executor of its
 * own (a private callback-group executor spun by hand, a test) uses this class.
 */

#ifndef HORUS_COMMON__EXECUTOR_HPP_
#define HORUS_COMMON__EXECUTOR_HPP_

#include "horus_common/shutdown.hpp"
#include "rclcpp/executors.hpp"

namespace horus_common
{

/** @brief The HORUS executor: use it wherever an executor is created. */
class Executor : public rclcpp::executors::EventsCBGExecutor
{
public:
  using rclcpp::executors::EventsCBGExecutor::EventsCBGExecutor;
  using rclcpp::executors::EventsCBGExecutor::spin;

  /**
   * @brief Run the callbacks until the context shuts down or cancel() is called.
   *
   * On a signal it returns only when the shutdown has ended. Whoever removes a node from the executor
   * before that can hang: rclcpp does the same on the thread of the signal, and the two take the lock of
   * the callback group and the one of the context in opposite order.
   */
  void spin() override
  {
    rclcpp::executors::EventsCBGExecutor::spin();
    awaitShutdown(rclcpp::Executor::context_);
  }
};

}  // namespace horus_common

#endif  // HORUS_COMMON__EXECUTOR_HPP_
