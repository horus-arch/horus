/**
 * @file controller_settings.hpp
 * @brief Numbers that a controller must hold in its settings, such as the limits of the subject.
 *
 * A number is written, and it counts as held only when the controller answered that it took it. From then on it is
 * read back at each step, and written again when the controller does not have it any more. A number is in one of
 * these states:
 *
 * | State | Meaning | Next |
 * |---|---|---|
 * | OPEN | what it must be is not known yet: what the controller holds stays | a number is wanted, or none |
 * | WAITING | it is to be written, or was written and has no answer | HELD or REFUSED |
 * | REFUSED | the controller did not take it | tried again at the next step |
 * | HELD | the controller answered that it has it | WAITING when the controller lost it |
 * | UNSURE | it was held, and the controller does not answer any more | read back at the next step |
 *
 * All the numbers of one value go in one request, which the controller takes or refuses as a whole: so a range is
 * never half new. Each value has its own request: a wrong one does not hold back the others.
 *
 * Every function is called from the default callback group of the node, where the answers arrive too, so nothing is
 * locked.
 */

#ifndef HORUS_DEVICE_CALIBRATION__CONTROLLER_SETTINGS_HPP_
#define HORUS_DEVICE_CALIBRATION__CONTROLLER_SETTINGS_HPP_

#include <chrono>
#include <functional>
#include <map>
#include <string>
#include <utility>

#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_device_calibration
{

/** @brief Writes numbers into the settings of one controller, and keeps them there. */
class ControllerSettings
{
public:
  /** @brief A value of the device, e.g. right_knee_sagittal/effort, and the name of a number of it. */
  using Number = std::pair<std::string, std::string>;

  /** @brief The result that asks for a number: the calibration and its unit. Both are empty when none does. */
  using Unit = std::pair<std::string, std::string>;

  /** @brief What depends on the kind of controller. */
  struct Rules
  {
    std::function<std::string(const Number & number)> parameter; /**< the name of its setting */
    std::function<std::string(const Number & number, const Unit & unit)>
      objection;                   /**< why it must not be written now, for people; empty: it may */
    std::function<void()> changed; /**< called when an answer of the controller changed missing() */
  };

  /**
   * @brief Nothing is written yet.
   * @param node        The node that owns this.
   * @param controller  Name of the controller, relative to the namespace of the node.
   * @param timeout     Longest wait for its answer to a request [s].
   * @param rules       What depends on the kind of controller.
   */
  ControllerSettings(
    rclcpp_lifecycle::LifecycleNode & node, const std::string & controller, double timeout,
    Rules rules);

  /** @brief Forget the requests that wait for an answer. */
  ~ControllerSettings();

  ControllerSettings(const ControllerSettings &) = delete;             /**< its requests know it */
  ControllerSettings & operator=(const ControllerSettings &) = delete; /**< its requests know it */

  /**
   * @brief Say what the controller must hold. write() sends it.
   * @param number  The value and the name of the number.
   * @param value   The number. Not a number is a value too: no limit.
   * @param unit    The result that asks for it.
   */
  void want(const Number & number, double value, const Unit & unit);

  /**
   * @brief Say that the controller must hold a number, and that it is not known yet which: what it holds now stays.
   * @param number  The value and the name of the number.
   * @param unit    The result that will ask for it.
   * @param why     What is waited for, for people.
   */
  void wantLater(const Number & number, const Unit & unit, const std::string & why);

  /**
   * @brief Set every number that a result asks for back to zero: it has no result any more.
   * @param unit  The calibration and its unit.
   */
  void wantZero(const Unit & unit);

  /**
   * @brief Whether the controller must hold a number.
   * @param number  The value and the name of the number.
   * @return True after want() or wantLater() with it.
   */
  [[nodiscard]] bool wants(const Number & number) const { return wanted_.count(number) > 0; }

  /** @brief Send the numbers of the first value that waits, unless a request has no answer yet. The answer sends the
   *         next ones. */
  void write();

  /** @brief Try again what was refused, read back what is held, and write what waits. To call at a fixed rate. */
  void step();

  /**
   * @brief Nothing is known of what the controller holds, until it is read back. A request that has no answer yet
   *        does not count any more.
   * @param why  For people.
   */
  void lose(const std::string & why);

  /**
   * @brief The results of which the controller does not hold every number.
   * @return Why, by calibration and unit; an empty text while the answer is awaited.
   */
  [[nodiscard]] std::map<Unit, std::string> missing() const;

  /**
   * @brief Say what is wrong with the first number that is not held.
   * @param what  What the numbers are, before the name of a value, e.g. "the limit of".
   * @return For people; empty when every number is held.
   */
  [[nodiscard]] std::string problem(const std::string & what) const;

private:
  using GetParameters = rcl_interfaces::srv::GetParameters;       /**< how they are read */
  using SetAtOnce = rcl_interfaces::srv::SetParametersAtomically; /**< all of a request, or none */

  /** @brief How far a number is: see the table of this file. */
  enum class State
  {
    OPEN,
    WAITING,
    REFUSED,
    HELD,
    UNSURE
  };

  /** @brief A number that the controller must hold. */
  struct Wanted
  {
    double value{0.0};           /**< not a number: none */
    Unit unit;                   /**< the result that asks for it */
    State state{State::WAITING}; /**< how far it is */
    std::string why;             /**< why it is not held; empty while the answer is awaited */
  };

  /** @brief Read back the numbers that the controller held at the last answer. */
  void check();

  /** @brief Let go of the requests that have no answer. */
  void giveUp();

  /* -- Settings -------------------------------- */
  std::string controller_;                /**< its name */
  std::chrono::duration<double> timeout_; /**< see the constructor */
  Rules rules_;                           /**< of this kind of controller */
  rclcpp::Logger logger_;                 /**< of the node */
  rclcpp::Clock::SharedPtr clock_;        /**< of the node, for the log */

  /* -- State ----------------------------------- */
  std::map<Number, Wanted> wanted_; /**< sorted: the numbers of one value are together */
  bool writing_{false};             /**< a request to write has no answer yet */
  bool checking_{false};            /**< a request to read has no answer yet */
  std::chrono::steady_clock::time_point asked_at_; /**< when the last request was sent */

  /* -- ROS ------------------------------------- */
  rclcpp::Client<SetAtOnce>::SharedPtr setter_;     /**< writes */
  rclcpp::Client<GetParameters>::SharedPtr getter_; /**< reads */
};

}  // namespace horus_device_calibration

#endif  // HORUS_DEVICE_CALIBRATION__CONTROLLER_SETTINGS_HPP_
