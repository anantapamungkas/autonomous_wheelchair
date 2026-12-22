#include "VelocityPID.h"

static float clampf(float v, float lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

float LowPassFilter::update(float x, float dt) {
  const float rc = 1.0f / (6.2831853f * cutoffHz_);
  y_ += (dt / (rc + dt)) * (x - y_);
  return y_;
}

float VelocityPID::update(float sp, float meas, float dt) {
  if (dt <= 0.0f) return 0.0f;
  const float err = sp - meas;
  // Turunan dari pengukuran agar tidak ada "derivative kick"
  const float d = hasPrev_ ? (meas - prevMeas_) / dt : 0.0f;
  prevMeas_ = meas;
  hasPrev_ = true;

  const float candidate = clampf(integral_ + ki_ * err * dt, iLimit_);
  const float out = kff_ * sp + kp_ * err + candidate - kd_ * d;
  // Anti-windup: tahan integrator bila keluaran jenuh dan error memperparah
  const bool windingUp = (out > 1.0f && err > 0.0f) || (out < -1.0f && err < 0.0f);
  if (!windingUp) integral_ = candidate;
  return clampf(out, 1.0f);
}

void VelocityPID::reset() {
  integral_ = 0.0f;
  hasPrev_ = false;
}

void VelocityPID::setGains(float kp, float ki, float kd, float kff) {
  kp_ = kp; ki_ = ki; kd_ = kd; kff_ = kff;
  reset();
}
