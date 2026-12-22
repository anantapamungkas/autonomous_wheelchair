#include "SafetySupervisor.h"
#include <math.h>

SafetyState SafetySupervisor::update(const SafetyInput& in) {
  if (in.estop) {
    state_ = SafetyState::ESTOP;
    fault_ = Fault::NONE;  // siklus tekan-lepas E-stop = acknowledge fault
    needNeutral_ = true;
    return state_;
  }
  if (in.fault != Fault::NONE && state_ != SafetyState::FAULT) {
    state_ = SafetyState::FAULT;
    fault_ = in.fault;
    needNeutral_ = true;
  }

  switch (state_) {
    case SafetyState::ESTOP:
      state_ = SafetyState::DISABLED;
      break;
    case SafetyState::FAULT:
      break;
    case SafetyState::DISABLED:
      if (!in.cmdFresh) break;
      if (in.cmdZero) needNeutral_ = false;
      else if (!needNeutral_) state_ = SafetyState::ACTIVE;
      break;
    case SafetyState::ACTIVE:
      if (!in.cmdFresh) {
        state_ = SafetyState::STOPPING;
        stopSinceMs_ = in.nowMs;
        if (neutralAfterTimeout_) needNeutral_ = true;
      }
      break;
    case SafetyState::STOPPING:
      if (in.cmdFresh && in.cmdZero) needNeutral_ = false;
      if (in.cmdFresh && !in.cmdZero && !needNeutral_) {
        state_ = SafetyState::ACTIVE;
      } else if (in.wheelsStopped || in.nowMs - stopSinceMs_ >= stopTimeoutMs_) {
        state_ = SafetyState::DISABLED;
      }
      break;
  }
  return state_;
}

Fault WheelFaultMonitor::update(float sp, float meas, float effort, uint32_t dtMs) {
  const bool stall = fabsf(effort) > lim_.stallEffort && fabsf(meas) < lim_.stallSpeed;
  const bool wrong = sp * meas < 0.0f && fabsf(meas) > lim_.wrongDirSpeed;
  const bool over = fabsf(meas) > lim_.overspeed;
  stallT_ = stall ? stallT_ + dtMs : 0;
  dirT_ = wrong ? dirT_ + dtMs : 0;
  overT_ = over ? overT_ + dtMs : 0;
  if (overT_ >= lim_.overspeedMs) return Fault::OVERSPEED;
  if (dirT_ >= lim_.wrongDirMs) return Fault::WRONG_DIRECTION;
  if (stallT_ >= lim_.stallMs) return Fault::STALL;
  return Fault::NONE;
}
