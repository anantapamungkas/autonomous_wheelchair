#include "WheelEncoder.h"

float WheelEncoder::readDeltaMeters() {
  const int32_t raw = enc_.read();
  // Pengurangan unsigned aman terhadap overflow counter
  const int32_t delta = static_cast<int32_t>(static_cast<uint32_t>(raw) -
                                             static_cast<uint32_t>(lastRaw_)) * sign_;
  lastRaw_ = raw;
  ticks_ = static_cast<int32_t>(static_cast<uint32_t>(ticks_) + static_cast<uint32_t>(delta));
  return delta * metersPerCount_;
}

void WheelEncoder::reset() {
  enc_.write(0);
  lastRaw_ = ticks_ = 0;
}
