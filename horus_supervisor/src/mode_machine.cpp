/**
 * @file mode_machine.cpp
 * @brief The transitions of ModeMachine.
 */

#include "horus_supervisor/mode_machine.hpp"

namespace horus_supervisor
{

bool ModeMachine::motion() const
{
  return mode_ == Mode::RUN || mode_ == Mode::RECOVERY;
}

bool ModeMachine::handle(Event event, bool recovers)
{
  /* Change to a mode if the condition holds. */
  const auto go = [this](bool allowed, Mode next) {
    if (allowed) {
      mode_ = next;
    }
    return allowed;
  };
  switch (event) {
    case Event::EMERGENCY_STOP:
    case Event::FAULT:
      return go(true, Mode::EMERGENCY_STOP);
    case Event::OPERATOR_LOST:
      return go(motion(), Mode::EMERGENCY_STOP);
    case Event::TREE_FAILED:
      /* Without a recovery nobody moves them. A recovery that fails is worse: nobody knows where they are. */
      return go(mode_ == Mode::RUN, recovers ? Mode::RECOVERY : Mode::STANDBY) ||
             go(mode_ == Mode::RECOVERY, Mode::EMERGENCY_STOP);
    case Event::TREE_SUCCEEDED:
      return go(mode_ == Mode::RUN || mode_ == Mode::RECOVERY, Mode::STANDBY);
    case Event::READY:
      return go(mode_ == Mode::INIT, Mode::STANDBY);
    case Event::START:
      return go(mode_ == Mode::STANDBY, Mode::RUN);
    case Event::STOP:
      return go(motion(), Mode::STANDBY);
    case Event::RESET:
      return go(
        mode_ == Mode::EMERGENCY_STOP,
        Mode::INIT); /* INIT ends when nothing is missing, as at the start */
  }
  return false;
}

std::string ModeMachine::name(Mode mode)
{
  switch (mode) {
    case Mode::INIT:
      return "INIT";
    case Mode::STANDBY:
      return "STANDBY";
    case Mode::RUN:
      return "RUN";
    case Mode::RECOVERY:
      return "RECOVERY";
    case Mode::EMERGENCY_STOP:
      return "EMERGENCY_STOP";
  }
  return "?";
}

}  // namespace horus_supervisor
