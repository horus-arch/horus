/**
 * @file switching_rules.cpp
 * @brief The rules of SwitchState.
 */

#include "horus_generator_server/switching_rules.hpp"

#include <algorithm>

#include "lifecycle_msgs/msg/state.hpp"

namespace horus_generator_server
{

namespace
{

using lifecycle_msgs::msg::State;
using Component = controller_manager_msgs::msg::HardwareComponentState; /**< with its state */

constexpr std::uint8_t kUnconfigured = State::PRIMARY_STATE_UNCONFIGURED; /**< the link is closed */
constexpr std::uint8_t kInactive = State::PRIMARY_STATE_INACTIVE;         /**< without power */
constexpr std::uint8_t kActive = State::PRIMARY_STATE_ACTIVE;             /**< with power */
constexpr std::chrono::seconds kHears{1}; /**< for the safety controller to hear a reset */

/**
 * @brief Whether hardware can have power: any but a sensor.
 * @param component  The hardware.
 * @return False for a sensor, which stays active when the actuators go off.
 */
bool hasActuators(const Component & component)
{
  return component.type != "sensor";
}

/**
 * @brief Whether the link of hardware is open.
 * @param component  The hardware.
 * @return True when it is inactive or active.
 */
bool isConnected(const Component & component)
{
  return component.state.id == kInactive || component.state.id == kActive;
}

/**
 * @brief The state of hardware when nothing is wrong.
 * @param state      How far the device is switched on.
 * @param component  The hardware.
 * @return Its lifecycle state.
 */
std::uint8_t expected(SwitchState state, const Component & component)
{
  return state == SwitchState::OFF                                        ? kUnconfigured
         : state == SwitchState::ACTUATORS_OFF && hasActuators(component) ? kInactive
                                                                          : kActive;
}

/**
 * @brief The hardware that is not as it should be.
 * @param state       How far the device is switched on.
 * @param components  The hardware.
 * @return For example "the hardware 'knee' is inactive", empty when all is well.
 */
std::string describe(SwitchState state, const Components & components)
{
  std::string problem;
  for (const auto & component : components) {
    if (component.state.id != expected(state, component)) {
      problem += (problem.empty() ? "the hardware '" : ", '") + component.name + "' is " +
                 component.state.label;
    }
  }
  return problem;
}

/**
 * @brief How a device was left, when nobody saw what happened to it.
 * @param components  The hardware.
 * @return ON also when only a part is active: then the rest has failed.
 */
SwitchState left(const Components & components)
{
  SwitchState state = SwitchState::OFF;
  for (const auto & component : components) {
    if (!hasActuators(component)) {
      continue;
    }
    if (component.state.id == kInactive) {
      state = SwitchState::ACTUATORS_OFF;
    } else if (component.state.id != kUnconfigured) {
      return SwitchState::ON; /* active, or finalized, which nobody asks for */
    }
  }
  return state;
}

/**
 * @brief Whether a list has a name.
 * @param names  The list.
 * @param name   The name.
 * @return True when it does.
 */
bool has(const std::vector<std::string> & names, const std::string & name)
{
  return std::find(names.begin(), names.end(), name) != names.end();
}

}  // namespace

SwitchStatus judge(SwitchState before, const Components & components)
{
  if (describe(SwitchState::ON, components).empty()) {
    return {SwitchState::ON, ""};
  }
  const bool on = before == SwitchState::ON || before == SwitchState::ACTUATORS_OFF;
  const SwitchState state = on ? before : left(components);
  return {state, state == SwitchState::OFF ? "" : describe(state, components)};
}

SwitchState targetOf(SwitchOrder order, const SwitchStatus & seen, bool power_at_start)
{
  switch (order) {
    case SwitchOrder::OFF:
      return SwitchState::OFF;
    case SwitchOrder::ON:
      if (
        seen.state == SwitchState::ACTUATORS_OFF ||
        (seen.state == SwitchState::ON && seen.problem.empty())) {
        return seen.state;
      }
      return power_at_start ? SwitchState::ON : SwitchState::ACTUATORS_OFF;
    case SwitchOrder::RECOVER:
      return seen.state;
    default:
      return seen.state == SwitchState::OFF       ? SwitchState::OFF
             : order == SwitchOrder::ACTUATORS_ON ? SwitchState::ON
                                                  : SwitchState::ACTUATORS_OFF;
  }
}

std::vector<SwitchStep> openLinks(Components & components)
{
  std::vector<SwitchStep> steps;
  for (auto & component : components) {
    if (!isConnected(component)) {
      steps.push_back({component.name, kInactive});
      component.state.id = kInactive;
    }
  }
  return steps;
}

std::vector<SwitchStep> stepsTo(SwitchState target, const Components & components)
{
  std::vector<SwitchStep> steps;
  for (const auto & component : components) {
    const auto wanted = expected(target, component);
    if (!isConnected(component) || component.state.id == wanted) {
      continue;
    }
    if (target == SwitchState::OFF && component.state.id == kActive) {
      steps.push_back({component.name, kInactive}); /* there is no way past it */
    }
    steps.push_back({component.name, wanted});
  }
  return steps;
}

bool commands(const controller_manager_msgs::msg::ControllerState & controller)
{
  return !controller.required_command_interfaces.empty() || !controller.claimed_interfaces.empty();
}

std::vector<std::string> toDeactivate(SwitchState target, const Controllers & controllers)
{
  std::vector<std::string> names;
  for (const auto & controller : controllers) {
    if (controller.state == "active" && (target == SwitchState::OFF || commands(controller))) {
      names.push_back(controller.name);
    }
  }
  return names;
}

std::vector<std::string> toActivate(
  SwitchState target, const Controllers & controllers, const std::vector<std::string> & start)
{
  auto wanted = start;
  for (const auto & controller : controllers) {
    if (controller.state == "inactive" && !commands(controller) && !has(wanted, controller.name)) {
      wanted.push_back(controller.name);
    }
  }
  std::vector<std::string> names;
  for (const auto & name : wanted) {
    for (const auto & controller : controllers) {
      if (
        controller.name == name && controller.state != "active" &&
        (target == SwitchState::ON || !commands(controller))) {
        names.push_back(name);
      }
    }
  }
  return names;
}

void StopTimer::restart(Time now)
{
  from_ = now + kHears;
  since_.reset();
}

bool StopTimer::over(std::optional<bool> stopped, Time now)
{
  if (stopped == false) {
    from_ = {}; /* the one from before is over */
  }
  if (!stopped.value_or(false) || after_ < 0.0) {
    since_.reset();
    return false;
  }
  if (!since_) {
    since_ = std::max(now, from_);
  }
  return now - *since_ >= std::chrono::duration<double>(after_);
}

}  // namespace horus_generator_server
