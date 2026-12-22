/** @file VelocityPID.h  @brief Low-pass filter dan PID kecepatan (tanpa dependensi Arduino). */
#pragma once

/** @brief Low-pass filter orde satu. */
class LowPassFilter {
 public:
  explicit LowPassFilter(float cutoffHz) : cutoffHz_(cutoffHz) {}
  /** @brief Masukkan sampel baru, kembalikan nilai terfilter. */
  float update(float x, float dt);
 private:
  float cutoffHz_;
  float y_ = 0.0f;
};

/** @brief PID + feed-forward, keluaran [-1, 1], dengan anti-windup. */
class VelocityPID {
 public:
  VelocityPID(float kp, float ki, float kd, float kff, float iLimit)
      : kp_(kp), ki_(ki), kd_(kd), kff_(kff), iLimit_(iLimit) {}
  /** @brief Hitung effort. @param sp target (m/s) @param meas terukur (m/s) */
  float update(float sp, float meas, float dt);
  /** @brief Hapus integrator dan memori turunan. */
  void reset();
  /** @brief Ganti gain saat runtime (dipakai mode tuning). */
  void setGains(float kp, float ki, float kd, float kff);
 private:
  float kp_, ki_, kd_, kff_, iLimit_;
  float integral_ = 0.0f;
  float prevMeas_ = 0.0f;
  bool hasPrev_ = false;
};
