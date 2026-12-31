/**
 * @file mode_machine.hpp
 * @brief The operating modes, and which event leads from one to another.
 *
 * Only the rules: no ROS, no trees, no clock. A mode answers one question: who may move the devices now?
 * A safety event is accepted in every mode, so whatever else arrives at the same time, the result is
 * EMERGENCY_STOP. A request that a mode does not allow is refused and changes nothing.
 */

#ifndef HORUS_SUPERVISOR__MODE_MACHINE_HPP_
#define HORUS_SUPERVISOR__MODE_MACHINE_HPP_

#include <string>

namespace horus_supervisor
{

/** @brief The modes, with the values of horus_msgs/SupervisorState MODE_*. */
enum class Mode
{
  INIT = 0, /**< starting, or after a reset, until nothing is missing: nobody moves the devices */
  STANDBY = 1,        /**< ready: nobody moves the devices */
  RUN = 2,            /**< the protocol tree moves them */
  RECOVERY = 4,       /**< the recovery of the protocol moves them, after the protocol failed */
  EMERGENCY_STOP = 5, /**< stopped until the operator resets */
};

/** @brief What can happen, with the values of horus_msgs/SupervisorState CAUSE_*. */
enum class Event
{
  EMERGENCY_STOP = 1, /**< somebody pressed the button */
  FAULT = 2,          /**< a critical source has an error or is silent */
  OPERATOR_LOST = 3,  /**< the operator is silent: the page, the console or a program */
  TREE_FAILED = 4,    /**< the tree of the mode failed */
  TREE_SUCCEEDED = 5, /**< the tree of the mode is done */
  READY = 6,          /**< everything that the start waits for is there */
  START = 7,          /**< the operator starts a protocol */
  STOP = 9,           /**< the operator stops what runs */
  RESET = 10,         /**< the operator releases the emergency stop */
};

/** @brief The mode, and how it changes. */
class ModeMachine
{
public:
  /**
   * @brief Handle one event.
   * @param event     What happened.
   * @param recovers  For TREE_FAILED in RUN: whether the protocol has a recovery.
   * @return False when the mode does not allow it. Then nothing changed.
   */
  bool handle(Event event, bool recovers = false);

  /**
   * @brief The mode now.
   * @return One of Mode.
   */
  [[nodiscard]] Mode mode() const { return mode_; }

  /**
   * @brief Whether somebody may move the devices now.
   * @return True in RUN and RECOVERY.
   */
  [[nodiscard]] bool motion() const;

  /**
   * @brief Name of a mode, for people.
   * @param mode  The mode.
   * @return For example "RUN".
   */
  static std::string name(Mode mode);

private:
  Mode mode_{Mode::INIT}; /**< now */
};

}  // namespace horus_supervisor

#endif  // HORUS_SUPERVISOR__MODE_MACHINE_HPP_
