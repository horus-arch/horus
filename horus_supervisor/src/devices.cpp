/**
 * @file devices.cpp
 * @brief Implementation of Devices.
 */

#include "horus_supervisor/devices.hpp"

#include "horus_msgs/srv/switch_device.hpp"

namespace horus_supervisor
{

using Switch = horus_msgs::srv::SwitchDevice::Request; /**< what can be asked of a device */
using Said = DeviceSwitch::Said;                       /**< what a device says about itself */
using State = DeviceSwitch::State;                     /**< how a device counts */
using Task = DeviceSwitch::Task;                       /**< what a device was asked */

namespace
{

/**
 * @brief The beginning of the names of the sources of a device.
 * @param name  Of the device.
 * @return For example "/devices/exo/".
 */
std::string startOf(const std::string & name)
{
  return "/devices/" + name + "/";
}

/**
 * @brief Add one text to those of the devices before it.
 * @param all        Gets it.
 * @param one        The text.
 * @param separator  What stands between two.
 */
void add(std::string & all, const std::string & one, const char * separator = "; ")
{
  all += (all.empty() ? "" : separator) + one;
}

/**
 * @brief What a task switches, for people.
 * @param name  Of the device.
 * @param task  The task.
 * @return For example "exo" or "the actuators of exo".
 */
std::string what(const std::string & name, Task task)
{
  return (task == Task::ACTUATORS_ON || task == Task::ACTUATORS_OFF ? "the actuators of " : "") +
         name;
}

/**
 * @brief The task that takes back one that switches something on.
 * @param task  ON or ACTUATORS_ON.
 * @return OFF or ACTUATORS_OFF.
 */
Task opposite(Task task)
{
  return task == Task::ON ? Task::OFF : Task::ACTUATORS_OFF;
}

/**
 * @brief Whether a device is already as it is asked to become.
 * @param task   What it is asked.
 * @param state  How it counts.
 * @param said   What it says about itself.
 * @return False also for one that is on and does not work: it failed, or this supervisor started while it was off.
 */
bool isDone(Task task, State state, Said said)
{
  switch (task) {
    case Task::ON:
      return state != State::OFF && (said == Said::WORKS || said == Said::ACTUATORS_OFF);
    case Task::ACTUATORS_ON:
      return state == State::ON && said == Said::WORKS;
    case Task::ACTUATORS_OFF:
      return state == State::ACTUATORS_OFF;
    case Task::OFF:
      return state == State::OFF;
    case Task::NONE:
      break;
  }
  return true;
}

}  // namespace

Devices::Devices(rclcpp::Node & node, const std::vector<std::string> & names, double timeout)
: logger_(node.get_logger()), timeout_(timeout)
{
  for (const auto & name : names) {
    devices_[name].link = std::make_unique<DeviceLink>(node, name);
  }
}

/* -- How they are ------------------------------------------------------------------------------- */

bool Devices::isOff(const std::string & name) const
{
  const auto device = devices_.find(name);
  return device != devices_.end() && device->second.power.state() == State::OFF;
}

std::string Devices::withoutPower(const std::string & name) const
{
  const auto device = devices_.find(name);
  const auto state = device != devices_.end() ? device->second.power.state() : State::ON;
  return state == State::OFF             ? name + " is switched off"
         : state == State::ACTUATORS_OFF ? name + ": the actuators are off"
                                         : "";
}

std::vector<std::string> Devices::off() const
{
  std::vector<std::string> names;
  for (const auto & [name, device] : devices_) {
    if (device.power.state() == State::OFF) {
      names.push_back(name);
    }
  }
  return names;
}

std::vector<std::string> Devices::actuatorsOff() const
{
  std::vector<std::string> names;
  for (const auto & [name, device] : devices_) {
    if (device.power.state() == State::ACTUATORS_OFF && !device.power.goesOff()) {
      names.push_back(name);
    }
  }
  return names;
}

bool Devices::lacks(const std::string & name, const std::string & behavior) const
{
  const auto device = devices_.find(name);
  return device != devices_.end() && device->second.link->lacks(behavior);
}

std::vector<std::string> Devices::silenced() const
{
  std::vector<std::string> starts;
  for (const auto & [name, device] : devices_) {
    if (device.power.state() != State::ON || !device.link->heard()) {
      starts.push_back(startOf(name));
    }
  }
  return starts;
}

void Devices::addTo(Problems & problems) const
{
  for (const auto & [name, device] : devices_) {
    if (device.power.state() != State::ON) {
      continue;
    }
    const auto state = device.link->state();
    if (!state.waiting.empty()) {
      problems.waiting.push_back(name + ": " + state.waiting);
    } else if (!state.problem.empty()) {
      problems.faults.insert(problems.faults.begin(), name + ": " + state.problem);
    }
  }
}

std::string Devices::failure() const
{
  std::string failed;
  for (const auto & [name, device] : devices_) {
    const auto problem = device.link->state().problem;
    if (device.power.state() == State::ON && !problem.empty()) {
      add(failed, name + ": " + problem);
    }
  }
  return failed;
}

/* -- After a failure ---------------------------------------------------------------------------- */

void Devices::recover()
{
  for (const auto & [name, device] : devices_) {
    if (device.power.state() == State::ON) {
      device.link->ask(Switch::COMMAND_RECOVER);
    }
  }
}

Devices::Recovery Devices::recovery() const
{
  Recovery result;
  for (const auto & [name, device] : devices_) {
    if (device.power.state() != State::ON) {
      continue;
    }
    if (device.link->busy()) {
      add(result.busy, name, ", ");
      continue;
    }
    result.changed = result.changed || device.link->changed();
    if (const auto problem = device.link->problem(); !problem.empty()) {
      add(result.problem, name + ": " + problem);
    }
  }
  return result;
}

void Devices::endRecovery()
{
  for (const auto & [name, device] : devices_) {
    if (device.power.state() == State::ON && device.link->busy()) {
      device.link->ask(Switch::COMMAND_GIVE_UP);
      device.link->forget();
    }
  }
}

/* -- Off and on --------------------------------------------------------------------------------- */

std::string Devices::change(const std::string & name, Task task, double now)
{
  auto & device = devices_.at(name);
  const auto & [link, power] = device;
  const bool actuators = task == Task::ACTUATORS_ON || task == Task::ACTUATORS_OFF;
  if (actuators && power.state() == State::OFF) {
    return withoutPower(name); /* its link comes first */
  }
  const bool idle = power.task() == Task::NONE;
  if (idle ? isDone(task, power.state(), link->said()) : power.task() == task) {
    return "";
  }
  const bool comes = task == Task::ON || task == Task::ACTUATORS_ON;
  if (link->busy() || (!idle && (comes || !power.comesOn()))) {
    return name + " is busy: try again"; /* only what is coming on can be turned back */
  }
  begin(device, task, now);
  RCLCPP_INFO(
    logger_, "the operator switches %s %s", what(name, task).c_str(), comes ? "on" : "off");
  return "";
}

void Devices::stopSwitchingOn(double now)
{
  for (auto & [name, device] : devices_) {
    if (device.power.comesOn()) {
      begin(device, opposite(device.power.task()), now);
    }
  }
}

std::string Devices::step(double now, const Waits & waits)
{
  std::string failed;
  for (auto & [name, device] : devices_) {
    auto & [link, power] = device;
    const auto task = power.task();
    const bool on = power.comesOn();
    const auto said = link->said();
    DeviceSwitch::News news{link->busy(), link->problem(), ""};
    /* one that was switched on may keep its actuators off: then its parts have nothing to report */
    const bool whole = !(task == Task::ON && said == Said::ACTUATORS_OFF);
    if (on && !news.busy && news.problem.empty() && whole) {
      /* its sources count again only once they report: until then they still have the reports of before */
      news.waits = waits(startOf(name));
      if (news.waits.empty() && said != Said::WORKS) {
        const auto state = link->state();
        news.waits = !state.waiting.empty()   ? state.waiting
                     : !state.problem.empty() ? state.problem
                                              : "it still says that it is off";
      }
    }
    const auto step = power.step(now, news);
    if (step == DeviceSwitch::Step::DONE) {
      RCLCPP_INFO(logger_, "switched %s: %s", on ? "on" : "off", what(name, task).c_str());
    } else if (step == DeviceSwitch::Step::FAILED) {
      const auto text =
        what(name, task) + " could not be switched " + (on ? "on: " : "off: ") + power.problem();
      RCLCPP_WARN(logger_, "%s", text.c_str());
      add(failed, text);
    }
    if (step != DeviceSwitch::Step::NONE && !on) {
      link->forget(); /* else a server that started again could never be asked again */
    }
    if (step == DeviceSwitch::Step::FAILED && on) {
      begin(device, opposite(task), now); /* its actuators may be on already */
    }
    power.see(link->said());
  }
  return failed;
}

void Devices::begin(Device & device, Task task, double now) const
{
  /* first: what the switching does to its sources is no fault */
  device.power.begin(task, now + timeout_);
  device.link->ask(
    task == Task::ON             ? Switch::COMMAND_ON
    : task == Task::ACTUATORS_ON ? Switch::COMMAND_ACTUATORS_ON
    : task == Task::OFF          ? Switch::COMMAND_OFF
                                 : Switch::COMMAND_ACTUATORS_OFF);
}

}  // namespace horus_supervisor
