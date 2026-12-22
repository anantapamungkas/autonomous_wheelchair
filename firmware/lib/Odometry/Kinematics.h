/** @file Kinematics.h  @brief Kinematika differential drive (tanpa dependensi Arduino). */
#pragma once

struct WheelSpeeds { float left; float right; };

/** @brief (v, w) -> kecepatan roda; diskalakan bersama agar kelengkungan terjaga. */
inline WheelSpeeds twistToWheels(float v, float w, float track, float maxWheel) {
  WheelSpeeds s{v - 0.5f * track * w, v + 0.5f * track * w};
  const float aL = s.left < 0 ? -s.left : s.left;
  const float aR = s.right < 0 ? -s.right : s.right;
  const float peak = aL > aR ? aL : aR;
  if (peak > maxWheel) {
    s.left *= maxWheel / peak;
    s.right *= maxWheel / peak;
  }
  return s;
}

/** @brief Ramp dengan akselerasi/deselerasi terpisah; balik arah selalu lewat nol. */
inline float rampToward(float cur, float target, float accel, float decel, float dt) {
  if (cur * target < 0.0f) target = 0.0f;
  const float aCur = cur < 0 ? -cur : cur;
  const float aTgt = target < 0 ? -target : target;
  const float step = (aTgt > aCur ? accel : decel) * dt;
  if (target > cur + step) return cur + step;
  if (target < cur - step) return cur - step;
  return target;
}
