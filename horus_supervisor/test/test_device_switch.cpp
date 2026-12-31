/**
 * @file test_device_switch.cpp
 * @brief A device that is switched off and on, or only its actuators: how it counts meanwhile, how long it may take,
 *        what a failure leaves, and what of its own words changes it.
 */

#include <gtest/gtest.h>

#include <utility>

#include "horus_supervisor/device_switch.hpp"

using horus_supervisor::DeviceSwitch;
using News = DeviceSwitch::News;
using Said = DeviceSwitch::Said;
using State = DeviceSwitch::State;
using Step = DeviceSwitch::Step;
using Task = DeviceSwitch::Task;

/** @brief Each way off, with how a device counts from then on, and the way back. */
const struct
{
  Task off;    /**< to switch off */
  Task on;     /**< to switch on again */
  State state; /**< between the two */
  Said said;   /**< the device says it */
} kWays[] = {
  {Task::OFF, Task::ON, State::OFF, Said::OFF},
  {Task::ACTUATORS_OFF, Task::ACTUATORS_ON, State::ACTUATORS_OFF, Said::ACTUATORS_OFF}};

TEST(DeviceSwitch, IsOffFromTheRequestOn)
{
  for (const auto & way : kWays) {
    DeviceSwitch device;
    EXPECT_EQ(device.state(), State::ON);
    device.begin(way.off, 5.0);
    EXPECT_EQ(device.state(), way.state); /* what the switching does to its sources is no fault */
    EXPECT_FALSE(device.comesOn());
    EXPECT_EQ(device.step(1.0, News{true, "", ""}), Step::NONE);
    EXPECT_EQ(device.step(2.0, News{false, "", ""}), Step::DONE);
    EXPECT_EQ(device.state(), way.state);
    EXPECT_EQ(device.task(), Task::NONE);
    EXPECT_EQ(device.step(3.0, News{false, "", ""}), Step::NONE); /* said once */
  }
}

TEST(DeviceSwitch, OneThatCannotBeSwitchedOffCountsAgain)
{
  for (const auto & way : kWays) {
    DeviceSwitch device;
    device.begin(way.off, 5.0);
    EXPECT_EQ(device.step(1.0, News{false, "an actuator is stuck", ""}), Step::FAILED);
    EXPECT_EQ(device.problem(), "an actuator is stuck");
    EXPECT_EQ(device.state(), State::ON);

    device.begin(way.off, 5.0);
    EXPECT_EQ(device.step(5.0, News{true, "", ""}), Step::NONE);
    EXPECT_EQ(device.step(5.1, News{true, "", ""}), Step::FAILED);
    EXPECT_EQ(device.problem(), "its generator server does not answer");
    EXPECT_EQ(device.state(), State::ON);
  }
}

TEST(DeviceSwitch, IsOnOnlyWhenAllOfItReports)
{
  for (const auto & way : kWays) {
    DeviceSwitch device;
    device.see(way.said);
    device.begin(way.on, 5.0);
    EXPECT_TRUE(device.comesOn());
    EXPECT_EQ(device.state(), way.state);
    EXPECT_EQ(device.step(1.0, News{true, "", ""}), Step::NONE);
    EXPECT_EQ(device.step(2.0, News{false, "", "the safety controller is silent"}), Step::NONE);
    EXPECT_EQ(device.state(), way.state);
    EXPECT_EQ(device.step(3.0, News{false, "", ""}), Step::DONE);
    EXPECT_EQ(device.state(), State::ON);
  }
}

TEST(DeviceSwitch, OneThatDoesNotComeOnStaysOff)
{
  /* its actuators may be on already, so it is off for everybody until its owner has switched it off again */
  for (const auto & way : kWays) {
    for (const auto & news :
         {News{true, "", ""}, News{false, "", "the safety controller is silent"},
          News{false, "no power", ""}}) {
      DeviceSwitch device;
      device.see(way.said);
      device.begin(way.on, 5.0);
      EXPECT_EQ(device.step(5.1, news), Step::FAILED);
      EXPECT_FALSE(device.problem().empty());
      EXPECT_EQ(device.state(), way.state);
      device.begin(way.off, 9.0);
      EXPECT_EQ(device.step(6.0, News{}), Step::DONE);
      EXPECT_EQ(device.state(), way.state);
    }
  }
}

TEST(DeviceSwitch, SeesWhatSomebodyElseSwitched)
{
  DeviceSwitch device;
  for (const auto & way : kWays) {
    device.see(way.said);
    EXPECT_EQ(device.state(), way.state);
    device.see(Said::WORKS);
    EXPECT_EQ(device.state(), State::ON);
    device.begin(way.off, 5.0);
    device.see(Said::WORKS); /* that is the state of before */
    EXPECT_EQ(device.state(), way.state);
    device.step(1.0, News{});
  }
}

TEST(DeviceSwitch, OneWithoutPowerStaysSoWhileItSaysNothing)
{
  /* its generator server started again, and does not know yet how the device is */
  for (const auto & way : kWays) {
    DeviceSwitch device;
    device.see(way.said);
    device.see(Said::NOTHING);
    EXPECT_EQ(device.state(), way.state);
  }
  DeviceSwitch device;
  device.see(Said::OFF);
  device.see(Said::FAILED); /* nobody uses it: a reset would switch it on */
  EXPECT_EQ(device.state(), State::OFF);
  device.see(Said::ACTUATORS_OFF);
  EXPECT_EQ(device.state(), State::ACTUATORS_OFF);
  device.see(Said::FAILED); /* its link was in use, and is lost */
  EXPECT_EQ(device.state(), State::ON);
}
