/**
 * @file devices.hpp
 * @brief All devices of the setup: how they are, how they and their actuators are switched off and on, and how they are
 *        started again after a failure.
 *
 * Nothing here waits: who asks for something looks later how it went, with step() and recovery(). Its owner calls it
 * from one thread at a time.
 */

#ifndef HORUS_SUPERVISOR__DEVICES_HPP_
#define HORUS_SUPERVISOR__DEVICES_HPP_

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "horus_supervisor/device_link.hpp"
#include "horus_supervisor/device_switch.hpp"
#include "horus_supervisor/source_monitor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_supervisor
{

/** @brief The devices, by name. One that is off, or has its actuators off, is in no problem and in no reset. */
class Devices
{
public:
  /**
   * @brief What of a device does not report yet that it works.
   *
   * It gets the beginning of the names of the sources of the device, and returns text for people, empty when all
   * report.
   */
  using Waits = std::function<std::string(const std::string & start)>;

  /** @brief How a reset goes that starts the devices again. */
  struct Recovery
  {
    std::string busy;    /**< the devices that have not answered yet, empty: all have */
    bool changed{false}; /**< at least one had something to start again */
    std::string problem; /**< which do not work again, and why, empty when all do */
  };

  /**
   * @brief Listen to the devices.
   * @param node     The node that owns this object, and outlives it.
   * @param names    Of the devices, e.g. exo for /devices/exo.
   * @param timeout  Longest time for switching one [s].
   */
  Devices(rclcpp::Node & node, const std::vector<std::string> & names, double timeout);

  /**
   * @brief Whether the setup has a device.
   * @param name  Its name.
   * @return True when it does.
   */
  [[nodiscard]] bool has(const std::string & name) const { return devices_.count(name) > 0; }

  /**
   * @brief Whether the operator has a device switched off.
   * @param name  Its name.
   * @return True from the request on, and until all of it works again.
   */
  [[nodiscard]] bool isOff(const std::string & name) const;

  /**
   * @brief Why nothing can move a device: it is off, or its actuators are.
   * @param name  Its name.
   * @return Text for people, empty when it has power.
   */
  [[nodiscard]] std::string withoutPower(const std::string & name) const;

  /**
   * @brief The devices that isOff() names.
   * @return Their names, sorted.
   */
  [[nodiscard]] std::vector<std::string> off() const;

  /**
   * @brief The devices that are connected with their actuators off.
   * @return Their names, sorted: each from when its actuators are off, and until all of it works again.
   */
  [[nodiscard]] std::vector<std::string> actuatorsOff() const;

  /**
   * @brief Whether a device has no behavior of a name.
   * @param name      Of the device.
   * @param behavior  Its name.
   * @return True when the device is known, has said its behaviors, and this is none of them.
   */
  [[nodiscard]] bool lacks(const std::string & name, const std::string & behavior) const;

  /**
   * @brief The sources that do not count now: those of a device that is off or has its actuators off, or that has not
   *        spoken yet. It may be off too, and then its parts report errors that are none. Nothing starts before it has
   *        spoken.
   * @return The beginnings of their names.
   */
  [[nodiscard]] std::vector<std::string> silenced() const;

  /**
   * @brief Add what is wrong with the devices themselves.
   * @param problems  Gets it. A failure comes first: it is the cause of what the sources of the device report.
   */
  void addTo(Problems & problems) const;

  /**
   * @brief The devices that say that they failed.
   * @return Their names and why, empty when none does.
   */
  [[nodiscard]] std::string failure() const;

  /** @brief Ask every device that has power, or should, to start again what failed. See recovery(). */
  void recover();

  /**
   * @brief How that goes.
   * @return What the devices answered.
   */
  [[nodiscard]] Recovery recovery() const;

  /**
   * @brief Do not wait any more for what recover() asked. A device that has not answered gives up, because nobody
   *        expects its actuators to come on later.
   */
  void endRecovery();

  /**
   * @brief Switch a device, or only its actuators.
   * @param name  Its name.
   * @param task  What it is asked.
   * @param now   The time [s].
   * @return Why it is refused, empty when it is as asked or on the way.
   */
  std::string change(const std::string & name, DeviceSwitch::Task task, double now);

  /**
   * @brief Switch off again what is coming on, for example because the emergency stop was pressed.
   * @param now  The time [s].
   */
  void stopSwitchingOn(double now);

  /**
   * @brief Take what the devices say, and end each switching that is done or takes too long. One that does not come on
   *        is switched off again.
   * @param now    The time [s].
   * @param waits  Finds what of a device does not report yet.
   * @return Text for people about all that failed now, empty when none did.
   */
  std::string step(double now, const Waits & waits);

private:
  /** @brief One device. */
  struct Device
  {
    std::unique_ptr<DeviceLink> link; /**< what it says, and how to ask it */
    DeviceSwitch power;               /**< on, actuators off, off, or on the way */
  };

  /**
   * @brief Ask a device to switch.
   * @param device  The device.
   * @param task    What it is asked.
   * @param now     The time [s].
   */
  void begin(Device & device, DeviceSwitch::Task task, double now) const;

  rclcpp::Logger logger_;                 /**< of the node */
  double timeout_;                        /**< longest time for switching one [s] */
  std::map<std::string, Device> devices_; /**< by name */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__DEVICES_HPP_
