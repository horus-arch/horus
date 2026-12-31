/**
 * @file device_switch.cpp
 * @brief The rules of DeviceSwitch.
 */

#include "horus_supervisor/device_switch.hpp"

namespace horus_supervisor
{

void DeviceSwitch::see(Said said)
{
  if (task_ != Task::NONE || said == Said::NOTHING) {
    return;
  }
  if (said == Said::FAILED && state_ == State::OFF) {
    return;
  }
  state_ = said == Said::OFF             ? State::OFF
           : said == Said::ACTUATORS_OFF ? State::ACTUATORS_OFF
                                         : State::ON;
}

void DeviceSwitch::begin(Task task, double until)
{
  task_ = task;
  until_ = until;
  goes_off_ = state_ == State::ON;
  state_ = task == Task::ON || task == Task::OFF ? State::OFF : State::ACTUATORS_OFF;
}

DeviceSwitch::Step DeviceSwitch::step(double now, const News & news)
{
  if (task_ == Task::NONE || (news.busy && now <= until_)) {
    return Step::NONE;
  }
  const bool on = comesOn();
  problem_ = news.busy ? "its generator server does not answer" : news.problem;
  if (on && problem_.empty() && !news.waits.empty()) {
    if (now <= until_) {
      return Step::NONE;
    }
    problem_ = news.waits;
  }
  task_ = Task::NONE;
  goes_off_ = false;
  const bool done = problem_.empty();
  if (done == on) {
    /* It is on. Or it could not be switched off and may still work: what is wrong with it counts again. */
    state_ = State::ON;
  }
  return done ? Step::DONE : Step::FAILED;
}

}  // namespace horus_supervisor
