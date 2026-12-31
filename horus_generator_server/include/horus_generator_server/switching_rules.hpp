/**
 * @file switching_rules.hpp
 * @brief Whether a device is connected and its actuators are on: how that is seen, and what a request asks for.
 *
 * Only the rules, on the lists of the controller manager: nothing here asks or switches, so each can be tested without a
 * device.
 */

#ifndef HORUS_GENERATOR_SERVER__SWITCHING_RULES_HPP_
#define HORUS_GENERATOR_SERVER__SWITCHING_RULES_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "controller_manager_msgs/msg/controller_state.hpp"
#include "controller_manager_msgs/msg/hardware_component_state.hpp"

namespace horus_generator_server
{

/** @brief The hardware of a device, as the controller manager lists it. */
using Components = std::vector<controller_manager_msgs::msg::HardwareComponentState>;

/** @brief The controllers of a device, as the controller manager lists them. */
using Controllers = std::vector<controller_manager_msgs::msg::ControllerState>;

/** @brief How far a device is switched on. */
enum class SwitchState
{
  UNKNOWN, /**< nobody has looked yet */
  OFF,     /**< its link is closed: the hardware is unconfigured */
  ACTUATORS_OFF, /**< connected, without power: the hardware is inactive, and what only measures is active */
  ON             /**< the hardware is active */
};

/** @brief What a device is asked to do. */
enum class SwitchOrder
{
  OFF,           /**< close the link */
  ON,            /**< open the link, and switch the actuators on when the setup says so */
  RECOVER,       /**< start what failed, as far as it was switched on before */
  ACTUATORS_OFF, /**< keep the link, without power */
  ACTUATORS_ON   /**< power for a device that is connected */
};

/** @brief What the lists say about a device. */
struct SwitchStatus
{
  SwitchState state{
    SwitchState::UNKNOWN}; /**< how far it is switched on, or was before it failed */
  std::string problem;     /**< the hardware that is not as it should be then; empty when all is */
};

/**
 * @brief Judge the state of the hardware.
 *
 * What was seen before decides what a failure is: hardware that is inactive has its actuators off, unless it was active
 * and nobody asked for that. When nothing was seen before, hardware that is inactive or unconfigured was left like
 * that, unless a part of it is active.
 *
 * @param before      How far the device was switched on; UNKNOWN when nobody has looked.
 * @param components  The hardware now.
 * @return How far it is switched on, and what is wrong.
 */
SwitchStatus judge(SwitchState before, const Components & components);

/**
 * @brief How far an order switches a device on. An order that is no order to switch on gives no power, and a device
 *        without power gets it only by ACTUATORS_ON, or by ON when it was off or had failed.
 * @param order           What is asked.
 * @param seen            The device now.
 * @param power_at_start  Whether ON ends with the actuators on.
 * @return OFF for an order that a device with a closed link cannot follow.
 */
SwitchState targetOf(SwitchOrder order, const SwitchStatus & seen, bool power_at_start);

/** @brief Hardware, and the lifecycle state that it goes to. */
struct SwitchStep
{
  std::string name;   /**< of the hardware */
  std::uint8_t state; /**< lifecycle_msgs/State */
};

/**
 * @brief Open every link that is closed.
 * @param components  The hardware now. Afterwards its states are those that the steps lead to.
 * @return The steps to inactive.
 */
std::vector<SwitchStep> openLinks(Components & components);

/**
 * @brief Bring hardware that is connected to where a device should be.
 * @param target      OFF, ACTUATORS_OFF or ON.
 * @param components  The hardware now. What is not connected is left out.
 * @return The steps, in order.
 */
std::vector<SwitchStep> stepsTo(SwitchState target, const Components & components);

/**
 * @brief Whether a controller moves something: it needs or has commands of the hardware or of another controller.
 * @param controller  As it is listed.
 * @return False for one that only measures.
 */
bool commands(const controller_manager_msgs::msg::ControllerState & controller);

/**
 * @brief The controllers to deactivate before the hardware changes. One that ran on would keep an old pose, and the
 *        actuators would go there at once when they are on again.
 * @param target       Where the device goes.
 * @param controllers  All of the device.
 * @return The active ones: all before the link closes, else those that command.
 */
std::vector<std::string> toDeactivate(SwitchState target, const Controllers & controllers);

/**
 * @brief The controllers to activate once the hardware is there: those that the device starts with, in their order, then
 *        every other one that only measures.
 * @param target       Where the device is: without power, only those that measure.
 * @param controllers  All of the device.
 * @param start        Names of those that it starts with.
 * @return The ones that are not active.
 */
std::vector<std::string> toActivate(
  SwitchState target, const Controllers & controllers, const std::vector<std::string> & start);

/** @brief Says when a device has been stopped for so long that its actuators go off. */
class StopTimer
{
public:
  using Time = std::chrono::steady_clock::time_point; /**< on the real clock */

  /** @brief Never. */
  StopTimer() = default;

  /**
   * @brief After a time.
   * @param after  Time that the stop lasts without a break [s]. Negative: never.
   */
  explicit StopTimer(double after) : after_(after) {}

  /**
   * @brief The actuators were just switched, or could not be: a stop from before counts only when it still lasts a
   *        second later, because the safety controller needs a moment to hear that it was reset.
   * @param now  The time.
   */
  void restart(Time now);

  /**
   * @brief Take what the safety controller says.
   * @param stopped  Whether the device is stopped now; nothing when that is not known.
   * @param now      The time.
   * @return True when the actuators must go off.
   */
  bool over(std::optional<bool> stopped, Time now);

private:
  double after_{-1.0};        /**< [s] */
  Time from_{};               /**< a stop from before counts from here on */
  std::optional<Time> since_; /**< begin of the stop */
};

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__SWITCHING_RULES_HPP_
