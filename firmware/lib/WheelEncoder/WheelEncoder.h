/** @file WheelEncoder.h  @brief Encoder quadrature berbasis interrupt. */
#pragma once
#include <Arduino.h>
#include <Encoder.h>

class WheelEncoder {
 public:
  WheelEncoder(uint8_t pinA, uint8_t pinB, int8_t sign, float countsPerRev, float radiusM)
      : enc_(pinA, pinB), sign_(sign), metersPerCount_(TWO_PI * radiusM / countsPerRev) {}
  /** @brief Jarak tempuh roda (m) sejak panggilan terakhir. */
  float readDeltaMeters();
  /** @brief Count kumulatif dengan tanda sudah dikoreksi. */
  int32_t ticks() const { return ticks_; }
  /** @brief Nolkan counter. */
  void reset();
 private:
  Encoder enc_;
  int8_t sign_;
  float metersPerCount_;
  int32_t lastRaw_ = 0;
  int32_t ticks_ = 0;
};
