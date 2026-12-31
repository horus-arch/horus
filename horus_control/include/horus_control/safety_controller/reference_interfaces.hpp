/**
 * @file reference_interfaces.hpp
 * @brief The values that controllers above the safety controller write into it, in the control loop.
 *
 * Such a controller may run slower than the control loop: its last value counts until the next one, but not for ever.
 */

#ifndef HORUS_CONTROL__SAFETY_CONTROLLER__REFERENCE_INTERFACES_HPP_
#define HORUS_CONTROL__SAFETY_CONTROLLER__REFERENCE_INTERFACES_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"

namespace horus_control
{

/** @brief One interface for each command, and what was last written into it. Nothing here allocates in the loop. */
class ReferenceInterfaces
{
public:
  /** Where another controller writes. */
  using Interface = hardware_interface::CommandInterface;

  /**
   * @brief Forget every value.
   * @param count    How many commands there are.
   * @param timeout  Longest time without a new value of a controller that wrote one [s].
   */
  void configure(std::size_t count, double timeout);

  /**
   * @brief Make the interfaces.
   * @param controller  Name of the controller that offers them.
   * @param commands    `<name>/<interface>` of each command.
   * @return One for each command, empty: nobody wrote yet.
   */
  std::vector<Interface::SharedPtr> offer(
    const std::string & controller, const std::vector<std::string> & commands);

  /** @brief A movement begins: no controller above has given a value for it yet. */
  void start();

  /**
   * @brief Whether a controller above has given a value since the movement began.
   * @return The first command that one gave, or none.
   */
  [[nodiscard]] std::optional<std::size_t> given() const;

  /**
   * @brief Take what was written in this cycle. From the first value of a controller on, it alone gives its command.
   * @param period  Time since the last cycle [s].
   * @return The first command whose controller has been silent for too long, none when all speak.
   */
  std::optional<std::size_t> read(double period);

  /** @brief Empty the interfaces, so that a value is never taken twice. */
  void clear();

  /**
   * @brief The last value for a command since the movement began.
   * @param index  Of the command.
   * @return In the unit of the command; NaN: no controller above gives it.
   */
  [[nodiscard]] double value(std::size_t index) const { return values_[index]; }

private:
  std::vector<Interface::SharedPtr> interfaces_; /**< where they write; NaN: nothing new */
  std::vector<double> values_;                   /**< the last value of each command; NaN: none */
  std::vector<double> ages_;                     /**< how old it is [s] */
  double timeout_{0.0};                          /**< longest time without a new one [s] */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__SAFETY_CONTROLLER__REFERENCE_INTERFACES_HPP_
