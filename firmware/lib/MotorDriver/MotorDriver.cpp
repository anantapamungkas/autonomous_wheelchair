#include "MotorDriver.h"

void MotorDriver::begin() {
  // EN dibuat LOW sebelum pin PWM disentuh
  pinMode(cfg_.enablePin, OUTPUT);
  digitalWriteFast(cfg_.enablePin, LOW);
  analogWriteResolution(cfg_.pwmBits);
  const uint8_t pins[] = {cfg_.left.rpwm, cfg_.left.lpwm, cfg_.right.rpwm, cfg_.right.lpwm};
  for (uint8_t p : pins) {
    pinMode(p, OUTPUT);
    analogWriteFrequency(p, cfg_.pwmHz);
    analogWrite(p, 0);
  }
  enabled_ = false;
}

void MotorDriver::zeroOutputs() {
  analogWrite(cfg_.left.rpwm, 0);
  analogWrite(cfg_.left.lpwm, 0);
  analogWrite(cfg_.right.rpwm, 0);
  analogWrite(cfg_.right.lpwm, 0);
  left_.effort = right_.effort = 0.0f;
}

void MotorDriver::enableMotors(bool enable) {
  // EN ditulis ulang tiap panggilan agar sinkron walau ISR E-stop sudah menurunkannya
  if (enable != enabled_) zeroOutputs();
  digitalWriteFast(cfg_.enablePin, enable ? HIGH : LOW);
  enabled_ = enable;
}

void MotorDriver::emergencyStop() {
  digitalWriteFast(cfg_.enablePin, LOW);
  zeroOutputs();
  enabled_ = false;
}

void MotorDriver::setEffort(float left, float right, float dt) {
  if (!enabled_) return;
  drive(cfg_.left, left_, left, dt);
  drive(cfg_.right, right_, right, dt);
}

void MotorDriver::drive(const MotorChannelPins& pins, Channel& ch, float target, float dt) {
  target = constrain(target, -1.0f, 1.0f);
  const float step = cfg_.slewPerSec * dt;
  float next = ch.effort + constrain(target - ch.effort, -step, step);
  if (next * ch.effort < 0.0f) next = 0.0f;  // satu siklus nol saat balik arah
  ch.effort = next;

  float duty = 0.0f;
  if (fabsf(next) > 0.01f) {
    duty = cfg_.deadband + fabsf(next) * (cfg_.maxDuty - cfg_.deadband);
  }
  const uint32_t raw = static_cast<uint32_t>(duty * ((1u << cfg_.pwmBits) - 1));
  const bool forward = next * pins.sign >= 0.0f;
  // Pin yang tidak dipakai SELALU dinolkan lebih dulu
  analogWrite(forward ? pins.lpwm : pins.rpwm, 0);
  analogWrite(forward ? pins.rpwm : pins.lpwm, raw);
}
