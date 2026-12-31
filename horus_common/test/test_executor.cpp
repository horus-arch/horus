/**
 * @file test_executor.cpp
 * @brief The executor of HORUS lets its program go on only when a shutdown has ended, and what is sent meanwhile
 *        does not end the program with an error.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include "horus_common/executor.hpp"
#include "horus_common/shutdown.hpp"
#include "rcl/error_handling.h"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

/** @brief spin() returns only after the last callback of the shutdown, not when the shutdown begins. */
TEST(Executor, SpinWaitsForTheEndOfTheShutdown)
{
  rclcpp::init(0, nullptr);
  std::atomic_bool ended{false};
  horus_common::Executor executor;
  executor.add_node(std::make_shared<rclcpp::Node>("test"));
  /* after the executor, which ends spin() in a callback of its own */
  rclcpp::on_shutdown([&ended]() {
    std::this_thread::sleep_for(300ms); /* what rclcpp does with the nodes there takes a moment */
    ended = true;
  });
  std::thread signal{[]() {
    std::this_thread::sleep_for(100ms);
    rclcpp::shutdown();
  }};
  executor.spin();
  EXPECT_TRUE(ended);
  signal.join();
}

/** @brief cancel() ends spin() while the context goes on. */
TEST(Executor, CancelEndsSpin)
{
  rclcpp::init(0, nullptr);
  horus_common::Executor executor;
  std::thread other{[&executor]() {
    std::this_thread::sleep_for(100ms);
    executor.cancel();
  }};
  executor.spin();
  EXPECT_TRUE(rclcpp::ok());
  other.join();
  rclcpp::shutdown();
}

/** @brief What cannot be sent is an error while the program runs, and none when it was told to end. */
TEST(Shutdown, WhatIsSentWhileItEndsIsLeftOut)
{
  rclcpp::init(0, nullptr);
  const auto context = rclcpp::contexts::get_global_default_context();
  const auto fails = []() {
    RCL_SET_ERROR_MSG("feedback publisher is invalid");
    rclcpp::exceptions::throw_from_rcl_error(RCL_RET_ERROR);
  };
  EXPECT_THROW(horus_common::sendUnlessShutdown(context, fails), rclcpp::exceptions::RCLError);
  rclcpp::shutdown();
  EXPECT_NO_THROW(horus_common::sendUnlessShutdown(context, fails));
}
