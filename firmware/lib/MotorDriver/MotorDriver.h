/** @file MotorDriver.h  @brief Dua BTS7960 dengan satu pin enable global. */
#pragma once
#include <Arduino.h>

struct MotorChannelPins { uint8_t rpwm, lpwm; int8_t sign; };

struct MotorDriverConfig {
  MotorChannelPins left, right;
  uint8_t enablePin;
  float pwmHz;
  uint8_t pwmBits;
  float maxDuty, deadband, slewPerSec;
};

class MotorDriver {
 public:
  explicit MotorDriver(const MotorDriverConfig& c) : cfg_(c) {}
  /** @brief Inisialisasi pin; motor nonaktif. Panggil paling awal di setup(). */
  void begin();
  /** @brief Aktif/nonaktifkan kedua driver. PWM dinolkan setiap transisi. */
  void enableMotors(bool enable);
  /** @brief EN = LOW seketika dan seluruh PWM nol. */
  void emergencyStop();
  /** @brief Perintah effort [-1,1] per roda, dengan slew limit dan deadband. */
  void setEffort(float left, float right, float dt);
 private:
  struct Channel { float effort = 0.0f; };
  void zeroOutputs();
  void drive(const MotorChannelPins& pins, Channel& ch, float target, float dt);
  MotorDriverConfig cfg_;
  Channel left_, right_;
  bool enabled_ = false;
};
