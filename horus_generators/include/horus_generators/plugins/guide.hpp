/**
 * @file guide.hpp
 * @brief Generator that pulls the joints softly along a cycle, as a therapist does: the person may deviate from it.
 *
 *     torque = level * (stiffness * (cycle - position) - damping * velocity)
 *
 * The cycle runs as the one of Pattern. The torque depends on where the joints are, so this is a closed loop at the rate
 * of the generator server: right for a soft pull. A stiff one belongs into a controller, which runs with the control loop.
 */

#ifndef HORUS_GENERATORS__PLUGINS__GUIDE_HPP_
#define HORUS_GENERATORS__PLUGINS__GUIDE_HPP_

#include <string>
#include <vector>

#include "horus_generator_core/generator.hpp"
#include "horus_generators/cycle.hpp"

namespace horus_generators
{

/** @brief Gives torques towards a cycle, that repeats without end or for a number of cycles. */
class Guide : public horus_generator_core::Generator
{
public:
  /**
   * @brief Read the cycle, and how strongly each joint is pulled.
   * @param node  The node with the parameters.
   * @param name  Name of the behavior.
   * @throws std::invalid_argument when a joint follows an unknown curve.
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name) override;

  /**
   * @brief Begin the cycle, from where the joints are: the torque begins at zero.
   * @param now  Position of the joints.
   * @throws std::invalid_argument when the position of a joint that it guides is not known.
   */
  void start(const horus_generator_core::JointStates & now) override;

  /**
   * @brief Move on in time.
   * @param now     Where the joints are.
   * @param period  Time since the last call [s].
   * @return The torque of every joint.
   * @throws std::runtime_error when the position of a joint is not known.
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
   * @return `level`, 0 to 1: how much of the torque it gives. `cycles`: after how many it ends, as in Pattern.
   */
  [[nodiscard]] std::vector<std::string> inputs() const override { return {"level", "cycles"}; }

  /**
   * @brief Refuse a level that is not a share, and a wrong number of cycles.
   * @param input  One of inputs().
   * @param value  Its value.
   * @throws std::invalid_argument when it is another input, or the value is wrong.
   */
  void check(const std::string & input, double value) const override;

  /**
   * @brief Go to another level, or say after how many cycles it ends.
   * @param input     One of inputs().
   * @param value     Its value.
   * @param duration  Time to get to the level [s]; 0: at once.
   * @throws std::invalid_argument when it is another input, or the value or the duration is wrong.
   */
  void set(const std::string & input, double value, double duration) override;

private:
  /** @brief One joint: where it is pulled to, and how strongly. */
  struct Pull
  {
    std::string joint; /**< its name */
    Follower follows;  /**< its curve */
    double stiffness;  /**< [Nm/rad] */
    double damping;    /**< [Nm s/rad] */
    double from;       /**< where it was at the start [rad] */
  };

  std::vector<Pull> pulls_; /**< all that it guides */
  Cycle cycle_;             /**< where the joints are pulled to */
  double first_{1.0};       /**< the level when it starts */
  double level_{1.0};       /**< now, 0 to 1 */
  double to_{1.0};          /**< where the level goes */
  double rate_{0.0};        /**< how fast [1/s]; 0: at once */
};

}  // namespace horus_generators

#endif  // HORUS_GENERATORS__PLUGINS__GUIDE_HPP_
