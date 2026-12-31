/**
 * @file test_fault_status.cpp
 * @brief How a fault number of a device is shown on /diagnostics.
 */

#include <gtest/gtest.h>

#include <limits>

#include "horus_control/broadcasters/fault_broadcaster.hpp"

using diagnostic_msgs::msg::DiagnosticStatus;
using horus_control::faultStatus;

TEST(FaultStatus, ZeroIsNoFault)
{
  const auto status = faultStatus("/devices/exo/fault_broadcaster/device/fault", 0.0);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no fault");
  EXPECT_EQ(status.name, "/devices/exo/fault_broadcaster/device/fault");
}

TEST(FaultStatus, ANumberIsAnErrorThatSaysIt)
{
  const auto status = faultStatus("device/fault", 11.0);
  EXPECT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "fault 11");
}

TEST(FaultStatus, NotKnownIsAWarning)
{
  const auto status = faultStatus("device/fault", std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(status.level, DiagnosticStatus::WARN);
}
