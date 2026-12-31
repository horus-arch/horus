/**
 * @file safety_state.cpp
 * @brief The rules of SafetyState.
 */

#include "horus_control/safety_controller/safety_state.hpp"

namespace horus_control
{

void SafetyState::configure(double reference_timeout, double supervisor_timeout)
{
  reference_timeout_ = reference_timeout;
  supervisor_timeout_ = supervisor_timeout;
}

void SafetyState::activate(bool command_lost)
{
  supervisor_ = Supervisor::NO_MOTION;
  supervisor_age_ = kNever;
  if (state_ == State::PASS) {
    state_ = State::IDLE;
    interrupted_ = true;
    reference_age_ = 0.0; /* it counts as over after a full timeout of silence, or when it ends */
    if (command_lost) {
      stop(Reason::COMMAND_LOST);
    }
  }
}

SafetyState::State SafetyState::update(const SafetyInputs & inputs)
{
  reference_age_ += inputs.period;
  supervisor_age_ += inputs.period;
  const bool ran = running_ && reference_age_ <= reference_timeout_; /* before what arrives now */

  if (inputs.supervisor != Supervisor::NONE) {
    supervisor_ = inputs.supervisor;
    supervisor_age_ = 0.0;
  }
  if (inputs.new_supervisor) {
    acknowledged_ = false; /* its first mode is no reset of the operator */
  }
  if (inputs.reference == Reference::VALUE) {
    running_ = true;
    reference_age_ = 0.0;
  } else if (inputs.reference == Reference::END) {
    running_ = false;
  }

  const bool reference_fresh = reference_age_ <= reference_timeout_;
  const bool supervisor_fresh = supervisor_age_ <= supervisor_timeout_;
  if (!running_ || !reference_fresh) {
    interrupted_ = false; /* the interrupted behavior is over: the next one may run */
    waiting_ = 0.0;
  }

  /* -- Stop ------------------------------------------------------------------ */
  if (inputs.emergency_stop || inputs.supervisor == Supervisor::EMERGENCY_STOP) {
    stop(Reason::EMERGENCY_STOP);
  } else if (state_ == State::PASS && inputs.broken != Reason::NONE) {
    stop(inputs.broken);
  } else if (state_ == State::PASS && running_ && !reference_fresh) {
    stop(Reason::REFERENCE_LOST);
  } else if (state_ == State::PASS && !supervisor_fresh) {
    stop(Reason::SUPERVISOR_LOST);
  }

  if (state_ == State::STOP) {
    if (inputs.supervisor == Supervisor::EMERGENCY_STOP) {
      acknowledged_ = true;
    } else if (acknowledged_ && inputs.supervisor != Supervisor::NONE) {
      state_ = State::IDLE; /* the operator reset the supervisor */
      reason_ = Reason::NONE;
    }
    /* what ran before may not continue after the reset; what starts in this same cycle may run */
    interrupted_ = ran && running_ && reference_fresh;
    return state_;
  }

  /* -- Idle or pass ---------------------------------------------------------- */
  const bool allowed = supervisor_ == Supervisor::MOTION && supervisor_fresh;
  if (running_ && reference_fresh && !allowed) {
    /* A new behavior may be a little earlier than the mode that allows it. One that runs longer without
     * permission was left behind, and must not start to move the device when the mode changes. */
    waiting_ += inputs.period;
    interrupted_ = interrupted_ || state_ == State::PASS || waiting_ > reference_timeout_;
  } else {
    waiting_ = 0.0;
  }
  const bool pass = running_ && reference_fresh && allowed && !interrupted_;
  state_ = pass ? State::PASS : State::IDLE;
  return state_;
}

void SafetyState::stop(Reason reason)
{
  if (state_ == State::STOP) {
    return; /* keep the first reason */
  }
  state_ = State::STOP;
  reason_ = reason;
  acknowledged_ = false;
}

}  // namespace horus_control
