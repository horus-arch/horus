/**
 * @file safety_state.hpp
 * @brief Decides if a device is idle, follows its reference or stops.
 *
 * Only the decision: no ROS, no joints, no clock. Time is the sum of the control periods, so it works the
 * same on a real clock and in a simulation, and every rule can be tested without a robot.
 */

#ifndef HORUS_CONTROL__SAFETY_CONTROLLER__SAFETY_STATE_HPP_
#define HORUS_CONTROL__SAFETY_CONTROLLER__SAFETY_STATE_HPP_

#include <limits>

namespace horus_control
{

/** @brief What arrived from the generation layer since the last control cycle. */
enum class Reference
{
  NONE,  /**< nothing */
  VALUE, /**< values for the joints */
  END    /**< the behavior ended */
};

/** @brief What arrived from the supervisor since the last control cycle. */
enum class Supervisor
{
  NONE,           /**< nothing */
  NO_MOTION,      /**< a mode in which nobody may move the device */
  MOTION,         /**< a mode in which the device may move */
  EMERGENCY_STOP, /**< the emergency stop mode */
};

/** @brief Why a device stopped. */
enum class Reason
{
  NONE,            /**< it did not stop */
  EMERGENCY_STOP,  /**< somebody pressed the emergency stop, or the supervisor entered it */
  REFERENCE_LOST,  /**< the running behavior went silent without ending */
  SUPERVISOR_LOST, /**< the supervisor went silent while the device moved */
  OUT_OF_RANGE,    /**< a joint went out of its range, or farther out than it was */
  TOO_FAST,        /**< a joint moved faster than its limit */
  TOO_MUCH_TORQUE, /**< the measured torque of a joint was above its limit for too long */
  UNKNOWN,         /**< the position of a joint was not known any more */
  COMMAND_LOST, /**< a controller above that computed a command went silent, or was switched off */
};

/** @brief Everything that the decision depends on, for one control cycle. */
struct SafetyInputs
{
  double period{0.0};                      /**< time since the last cycle [s] */
  Reference reference{Reference::NONE};    /**< from the generation layer */
  Supervisor supervisor{Supervisor::NONE}; /**< from the supervisor */
  bool emergency_stop{false};              /**< the emergency stop was pressed */
  Reason broken{Reason::NONE};             /**< the rule that was broken while the device moved */
  bool new_supervisor{false}; /**< another supervisor took over: it does not know of a stop */
};

/** @brief The state of a device, one step per control cycle. */
class SafetyState
{
public:
  /** @brief What the device does. */
  enum class State
  {
    IDLE, /**< no behavior may move it: each command does what its on_idle says */
    PASS, /**< it follows the reference */
    STOP  /**< something went wrong: on_stop, until the operator resets */
  };

  /**
   * @brief Set how long the device moves without news.
   * @param reference_timeout   Longest silence of a running behavior [s].
   * @param supervisor_timeout  Longest silence of the supervisor [s].
   */
  void configure(double reference_timeout, double supervisor_timeout);

  /**
   * @brief The controller starts again. A stop stays; a behavior that was running may not continue.
   * @param command_lost  A controller above that computed a command while the device moved is gone. That is a stop.
   */
  void activate(bool command_lost);

  /**
   * @brief Take the decision of one control cycle.
   * @param inputs  What arrived since the last cycle.
   * @return What the device does in this cycle.
   */
  State update(const SafetyInputs & inputs);

  /**
   * @brief What the device does.
   * @return The state after the last update().
   */
  [[nodiscard]] State state() const { return state_; }

  /**
   * @brief Why the device stopped.
   * @return The reason, NONE when it is not stopped.
   */
  [[nodiscard]] Reason reason() const { return reason_; }

  /**
   * @brief Whether the supervisor knows that the device stopped.
   * @return True once the supervisor has entered the emergency stop after the stop. A supervisor that starts again
   *   does not know of it: false until it has entered it too.
   */
  [[nodiscard]] bool acknowledged() const { return acknowledged_; }

private:
  /**
   * @brief Stop, and stay stopped.
   * @param reason  Why.
   */
  void stop(Reason reason);

  double reference_timeout_{0.1};  /**< [s] */
  double supervisor_timeout_{0.5}; /**< [s] */

  State state_{State::IDLE};                     /**< the last decision */
  Reason reason_{Reason::NONE};                  /**< of the stop */
  bool acknowledged_{false};                     /**< see acknowledged() */
  Supervisor supervisor_{Supervisor::NO_MOTION}; /**< the last mode received */
  bool running_{false};                          /**< a behavior sends its reference */
  bool interrupted_{false};                      /**< it lost its permission: it may not continue */
  double waiting_{0.0};                          /**< how long it runs without permission [s] */
  double reference_age_{kNever};                 /**< since the last value [s] */
  double supervisor_age_{kNever};                /**< since the last mode [s] */

  static constexpr double kNever =
    std::numeric_limits<double>::infinity(); /**< nothing arrived yet */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__SAFETY_CONTROLLER__SAFETY_STATE_HPP_
