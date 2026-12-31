/**
 * @file generator.hpp
 * @brief The interface of a generator: it says what the joints should do at each moment.
 *
 * A generator knows nothing about the device, the controllers or the protocol. The generator server loads it
 * as a plugin, calls it at a fixed rate with what the device measures, and sends what it returns.
 *
 * A generator can also take inputs while it runs: values that the operator or a program sets, such as the
 * targets of a movement by hand. It says which, and the generator server passes them on. A client learns them
 * from the server and needs to know nothing about the generator.
 */

#ifndef HORUS_GENERATOR_CORE__GENERATOR_HPP_
#define HORUS_GENERATOR_CORE__GENERATOR_HPP_

#include <stdexcept>
#include <string>
#include <vector>

#include "horus_generator_core/joint_types.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_generator_core
{

/** @brief Base of every generator. */
class Generator
{
public:
  virtual ~Generator() = default;

  /**
   * @brief Read the settings, and subscribe to what the generator needs.
   * @param node  The node that hosts it. Callbacks of its default group never run at the same time as the
   *              other functions of the generator.
   * @param name  Name of the behavior: its settings are the parameters `<name>.*`.
   * @throws std::exception with the reason when a setting is wrong.
   */
  virtual void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) = 0;

  /**
   * @brief Begin, from where the joints are.
   * @param now  Position and velocity of the joints of the device; of a joint that another movement moves until now,
   *             its last command, so that nothing jumps.
   * @throws std::exception with the reason when it cannot begin, e.g. a joint is missing.
   */
  virtual void start(const JointStates & now) = 0;

  /**
   * @brief Move on in time.
   * @param now     What the device measures. A movement that is only a plan does not need it; a torque that
   *                depends on where the joints are does.
   * @param period  Time since the last call [s]. It is already scaled by the speed the operator chose: 0 while the
   *                movement waits.
   * @return What the joints should do now.
   * @throws std::exception with the reason, for people, when it cannot go on: the behavior then fails.
   */
  virtual JointCommands update(const Measurements & now, double period) = 0;

  /**
   * @brief Whether the movement is over.
   * @return False for a movement that repeats until somebody cancels it.
   */
  virtual bool finished() const { return false; }

  /**
   * @brief Asked to end, by the operator or by a program that has enough of it.
   * @return True: it ends by itself, soon, and finished() says when. False, by default: the server ends it now. Both
   *         are a success.
   */
  virtual bool finish() { return false; }

  /**
   * @brief How much of the movement is done.
   * @return 0 to 1. A movement that repeats gives the part of its cycle.
   */
  virtual double progress() const { return 0.0; }

  /**
   * @brief What may be set while it runs. An input that is a command of the safety controller has its name,
   *        `<name>/<interface>`, so that a client finds its range there.
   * @return The names of the inputs; none by default.
   */
  virtual std::vector<std::string> inputs() const { return {}; }

  /**
   * @brief Refuse a wrong value of an input. The server asks before it starts a movement or sets anything, because the
   *        same generator may run already: a request that is refused then changes nothing.
   * @param input  One of inputs().
   * @param value  In the unit of the input; a finite number.
   * @throws std::invalid_argument with the reason when the value is wrong. By default none is.
   */
  virtual void check(const std::string & input, double value) const
  {
    (void)input;
    (void)value;
  }

  /**
   * @brief Set an input, while it runs.
   * @param input     One of inputs().
   * @param value     In the unit of the input.
   * @param duration  Time to go from where it is to the value [s]; 0: at once.
   * @throws std::invalid_argument with the reason when it is no input of this generator, or a wrong value.
   */
  virtual void set(const std::string & input, double value, double duration)
  {
    (void)value;
    (void)duration;
    throw std::invalid_argument(input + " is not an input of this behavior");
  }
};

}  // namespace horus_generator_core

#endif  // HORUS_GENERATOR_CORE__GENERATOR_HPP_
