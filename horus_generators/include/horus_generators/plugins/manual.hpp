/**
 * @file manual.hpp
 * @brief Generator of a movement by hand: it keeps commands where the operator sets them, until it is ended.
 */

#ifndef HORUS_GENERATORS__PLUGINS__MANUAL_HPP_
#define HORUS_GENERATORS__PLUGINS__MANUAL_HPP_

#include <string>
#include <vector>

#include "horus_generator_core/generator.hpp"

namespace horus_generators
{

/**
 * @brief Its inputs are commands of the safety controller, such as joint positions or a stimulation channel. A
 *        position starts where the joint is; any other command is sent only once it is set, from zero. Every
 *        command goes to a new value no faster than its rate: the safety controller limits values, not their
 *        speed, so a behavior ramps them.
 */
class Manual : public horus_generator_core::Generator
{
public:
  /**
   * @brief Read the commands.
   * @param node  The node with the parameters.
   * @param name  Name of the behavior.
   * @throws std::invalid_argument for a command that is not `<name>/<interface>`, or that is no position and
   *         has no rate.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Keep every position where its joint is.
   * @param now  Position and velocity of the joints.
   * @throws std::invalid_argument for the position of a joint that the device does not have.
   */
  void start(const horus_generator_core::JointStates & now) override;

  /**
   * @brief Move on in time.
   * @param now     Not used: it is a plan.
   * @param period  Time since the last call [s].
   * @return Every command that is set.
   */
  horus_generator_core::JointCommands update(
    const horus_generator_core::Measurements & now, double period) override;

  /**
   * @brief It never ends by itself.
   * @return False.
   */
  [[nodiscard]] bool finished() const override { return false; }

  /**
   * @brief The commands that the operator sets.
   * @return Their names, `<name>/<interface>`.
   */
  [[nodiscard]] std::vector<std::string> inputs() const override { return names_; }

  /**
   * @brief Go from where a command is to a value, no faster than its rate.
   * @param input     One of inputs().
   * @param value     In the unit of the command.
   * @param duration  Time to get there [s]; 0: as fast as allowed.
   * @throws std::invalid_argument when it is no input, or the value or the duration is wrong.
   */
  void set(const std::string & input, double value, double duration) override;

private:
  /** @brief One command, and where it goes. */
  struct Input
  {
    std::string name;      /**< of the joint or of the other part */
    std::string interface; /**< what is commanded */
    double rate{0.0};      /**< largest speed of its way [its unit/s] */
    bool sent{false};      /**< commanded: a position from the start, another once it is set */
    double from{0.0};      /**< where the way began */
    double to{0.0};        /**< where it goes, and stays */
    double duration{0.0};  /**< of the way [s] */
    double elapsed{0.0};   /**< since the way began [s] */

    /** @brief Where it is on its way. @return Its value now. */
    [[nodiscard]] double value() const;
  };

  std::vector<std::string> names_; /**< of the inputs, as in the settings */
  std::vector<Input> inputs_;      /**< in the same order */
};

}  // namespace horus_generators

#endif  // HORUS_GENERATORS__PLUGINS__MANUAL_HPP_
