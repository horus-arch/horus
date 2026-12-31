/**
 * @file pattern.hpp
 * @brief Generator that repeats a cycle: walk.
 */

#ifndef HORUS_GENERATORS__PLUGINS__PATTERN_HPP_
#define HORUS_GENERATORS__PLUGINS__PATTERN_HPP_

#include <string>
#include <vector>

#include "horus_generator_core/generator.hpp"
#include "horus_generators/cycle.hpp"

namespace horus_generators
{

/**
 * @brief Repeats a cycle, without end or for a number of cycles. Its commands are those of the safety controller: each
 *        follows a curve with its own phase, or keeps one value. A position joins the cycle little by little, from where
 *        the joint is. Any other command, such as a gain or a stimulation, has its value from the first moment.
 */
class Pattern : public horus_generator_core::Generator
{
public:
  /**
   * @brief Read the curves, and which command follows which.
   * @param node  The node with the parameters.
   * @param name  Name of the behavior.
   * @throws std::invalid_argument when a setting is wrong.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Begin the cycle.
   * @param now  Position of the joints.
   * @throws std::invalid_argument when the position of a joint that it moves is not known.
   */
  void start(const horus_generator_core::JointStates & now) override;

  /**
   * @brief Move on in time.
   * @param now     Not used: it is a plan.
   * @param period  Time since the last call [s].
   * @return Every command.
   */
  horus_generator_core::JointCommands update(
    const horus_generator_core::Measurements & now, double period) override;

  /**
   * @brief Whether its last cycle is complete.
   * @return False while it repeats without end.
   */
  [[nodiscard]] bool finished() const override { return cycle_.finished(); }

  /**
   * @brief End with the cycle that runs.
   * @return True.
   */
  bool finish() override;

  /**
   * @brief Where it is.
   * @return 0 to 1, of all cycles when it has an end, else of the one that runs.
   */
  [[nodiscard]] double progress() const override { return cycle_.progress(); }

  /**
   * @brief What may be set while it runs.
   * @return `cycles`: after how many it ends, counted from the start; 0, as it starts: without end.
   */
  [[nodiscard]] std::vector<std::string> inputs() const override { return {"cycles"}; }

  /**
   * @brief Refuse a wrong number of cycles.
   * @param input  `cycles`.
   * @param value  A whole number.
   * @throws std::invalid_argument when it is another input, or the value is wrong.
   */
  void check(const std::string & input, double value) const override;

  /**
   * @brief Say after how many cycles it ends. Those that are begun already are completed.
   * @param input     `cycles`.
   * @param value     A whole number; 0: without end.
   * @param duration  Not used: it counts from now on.
   * @throws std::invalid_argument when it is another input, or the value is wrong.
   */
  void set(const std::string & input, double value, double duration) override;

private:
  /** @brief One command and what it follows. */
  struct Part
  {
    horus_generator_core::JointCommand command; /**< its value is the last one */
    Follower follows;                           /**< its curve, or its value as a flat one */
    bool joins;                                 /**< a position: it begins where the joint is */
    double from;                                /**< where the joint was at the start [rad] */
  };

  std::vector<Part> parts_; /**< all that it commands */
  Cycle cycle_;             /**< where it is */
};

}  // namespace horus_generators

#endif  // HORUS_GENERATORS__PLUGINS__PATTERN_HPP_
