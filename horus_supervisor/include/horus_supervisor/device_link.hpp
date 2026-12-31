/**
 * @file device_link.hpp
 * @brief What the supervisor knows of one device, and how it asks to switch it.
 *
 * The generator server of a device is the only one that switches the hardware and the controllers of that device, and
 * it says what the device does. The supervisor reads that state, and asks.
 *
 * Nothing here waits. The owner asks busy() and problem() when it wants to know how a request went.
 */

#ifndef HORUS_SUPERVISOR__DEVICE_LINK_HPP_
#define HORUS_SUPERVISOR__DEVICE_LINK_HPP_

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

#include "horus_msgs/msg/device_state.hpp"
#include "horus_msgs/srv/switch_device.hpp"
#include "horus_supervisor/device_switch.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_supervisor
{

/** @brief One device, seen through its generator server. */
class DeviceLink
{
public:
  /**
   * @brief Listen to the generator server of a device.
   * @param node    The node that owns this object, and outlives it.
   * @param device  Name of the device, e.g. exo for /devices/exo.
   */
  DeviceLink(rclcpp::Node & node, const std::string & device);

  /** @brief What is against using the device. */
  struct Known
  {
    std::string waiting; /**< what it still waits for, empty when it is there */
    std::string problem; /**< why it failed, empty when it did not */
  };

  /**
   * @brief What the device said last.
   * @return What is against using it.
   */
  Known state() const;

  /**
   * @brief Whether the device has said what it does.
   * @return False until the first time.
   */
  bool heard() const;

  /**
   * @brief Whether the device has no behavior of a name.
   * @param behavior  The name.
   * @return True when it has said its behaviors, and this is none of them.
   */
  bool lacks(const std::string & behavior) const;

  /**
   * @brief How the device is, in its own words.
   * @return What it said last, NOTHING before the first time.
   */
  DeviceSwitch::Said said() const;

  /**
   * @brief Ask the device to switch. The way it went is in problem() and changed(), once busy() is false.
   * @param command  One of SwitchDevice::Request::COMMAND_*.
   */
  void ask(std::uint8_t command);

  /** @brief Do not wait any more for the answer to the last request. The device may still do it. */
  void forget();

  /**
   * @brief Whether the last request still waits for its answer.
   * @return True while it does.
   */
  bool busy() const;

  /**
   * @brief Whether the last request found something to switch.
   * @return False when all was as it was asked.
   */
  bool changed() const;

  /**
   * @brief The result of the last request.
   * @return Text for people, empty when it was done.
   */
  std::string problem() const;

private:
  using State = horus_msgs::msg::DeviceState;   /**< what the device does */
  using Switch = horus_msgs::srv::SwitchDevice; /**< switches it */

  rclcpp::Subscription<State>::SharedPtr state_sub_; /**< from its generator server */
  rclcpp::Client<Switch>::SharedPtr client_;         /**< to its generator server */

  mutable std::mutex mutex_;                       /**< guards what follows */
  State state_;                                    /**< what it said last */
  bool heard_{false};                              /**< it said something */
  std::chrono::steady_clock::time_point heard_at_; /**< when that was */
  std::uint64_t asked_{0}; /**< number of the last request: an answer to an older one is ignored */
  bool busy_{false};       /**< it still waits */
  bool changed_{false};    /**< it found something to switch */
  std::string problem_;    /**< its result */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__DEVICE_LINK_HPP_
