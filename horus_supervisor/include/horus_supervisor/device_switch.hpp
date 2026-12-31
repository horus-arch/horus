/**
 * @file device_switch.hpp
 * @brief Whether a device is off or has its actuators off, and how a switching goes.
 *
 * Only the rules: no ROS and no clock, so each can be tested without a device.
 */

#ifndef HORUS_SUPERVISOR__DEVICE_SWITCH_HPP_
#define HORUS_SUPERVISOR__DEVICE_SWITCH_HPP_

#include <string>

namespace horus_supervisor
{

/** @brief One device: on, with its actuators off, or off, and what it was asked to become. */
class DeviceSwitch
{
public:
  /** @brief How the device counts. While it is switched it counts as the one that has no power. */
  enum class State
  {
    ON,            /**< it works, or should: what is wrong with it counts */
    ACTUATORS_OFF, /**< it is connected, and nothing moves it */
    OFF            /**< its link is closed */
  };

  /** @brief What the device was asked, until step() says how it went. */
  enum class Task
  {
    NONE,          /**< nothing */
    ON,            /**< to open its link, and to be as at its start: with the actuators on or off */
    ACTUATORS_ON,  /**< to switch the actuators on */
    ACTUATORS_OFF, /**< to switch the actuators off, and to keep the link */
    OFF            /**< to close its link */
  };

  /** @brief What the device says about itself. */
  enum class Said
  {
    NOTHING,       /**< it has not spoken yet, or it starts */
    WORKS,         /**< its actuators are on */
    ACTUATORS_OFF, /**< it is connected, with the actuators off */
    OFF,           /**< its link is closed */
    FAILED         /**< it does not work */
  };

  /** @brief How a switching went on. */
  enum class Step
  {
    NONE, /**< nothing new */
    DONE, /**< the device is as it was asked */
    FAILED /**< it is not. One that did not come on must be switched off again: its actuators may be on */
  };

  /** @brief What is known of the device while it is switched. */
  struct News
  {
    bool busy{false};    /**< the device has not answered yet */
    std::string problem; /**< of its answer, empty when it did what was asked */
    std::string
      waits; /**< for one that comes on: what does not report yet, empty: all of it does */
  };

  /**
   * @brief How the device counts.
   * @return The state now.
   */
  [[nodiscard]] State state() const { return state_; }

  /**
   * @brief What the device was asked.
   * @return NONE when it is not being switched.
   */
  [[nodiscard]] Task task() const { return task_; }

  /**
   * @brief Whether the device was asked to come on, or its actuators.
   * @return True until step() says how it went.
   */
  [[nodiscard]] bool comesOn() const { return task_ == Task::ON || task_ == Task::ACTUATORS_ON; }

  /**
   * @brief Whether the device worked until it was asked to go off, or its actuators.
   * @return True until step() says how it went.
   */
  [[nodiscard]] bool goesOff() const { return goes_off_; }

  /**
   * @brief Take over what the device says about itself: somebody else may have switched it, or a supervisor before
   *        this one. Nothing changes while it is being switched.
   *
   * A device that has no power keeps it that way while it says nothing: its generator server may have started again
   * and not know yet how the device is. One that is off stays off also when it says that it failed.
   *
   * @param said  What it says.
   */
  void see(Said said);

  /**
   * @brief The device was asked something.
   * @param task   What.
   * @param until  When it must be done [s].
   */
  void begin(Task task, double until);

  /**
   * @brief Look how the switching goes.
   * @param now   The time [s].
   * @param news  What is known of the device.
   * @return How it went. After FAILED, problem() says why.
   */
  Step step(double now, const News & news);

  /**
   * @brief Why the last switching failed.
   * @return Text for people.
   */
  [[nodiscard]] std::string problem() const { return problem_; }

private:
  State state_{State::ON}; /**< how the device counts */
  Task task_{Task::NONE};  /**< what it was asked */
  bool goes_off_{false};   /**< it worked until this task, which switches it off */
  double until_{0.0};      /**< a switching must be done by then [s] */
  std::string problem_;    /**< why the last one failed */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__DEVICE_SWITCH_HPP_
