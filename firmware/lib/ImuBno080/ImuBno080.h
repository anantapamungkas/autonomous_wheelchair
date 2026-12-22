/** @file ImuBno080.h  @brief BNO080: Game Rotation Vector (tanpa magnetometer) + gyro. */
#pragma once
#include <Arduino.h>
#include <SparkFun_BNO080_Arduino_Library.h>

struct ImuData {
  float qx = 0, qy = 0, qz = 0, qw = 1;
  float gx = 0, gy = 0, gz = 0;  // rad/s, frame sensor
  float yaw = 0;                 // rad, tanda sudah dikoreksi
};

class ImuBno080 {
 public:
  ImuBno080(uint8_t address, uint8_t intPin, uint32_t i2cHz, int8_t yawSign)
      : address_(address), intPin_(intPin), i2cHz_(i2cHz), yawSign_(yawSign) {}
  /** @brief Inisialisasi. @return false bila sensor tidak terdeteksi. */
  bool begin();
  /** @brief Kuras paket yang tersedia (tidak menunggu bila INT tidak aktif). */
  void poll();
  /** @brief true bila orientasi diterima dalam maxAgeMs terakhir. */
  bool fresh(uint32_t maxAgeMs) const;
  const ImuData& data() const { return data_; }
 private:
  void enableReports();
  BNO080 imu_;
  uint8_t address_, intPin_;
  uint32_t i2cHz_;
  int8_t yawSign_;
  bool ok_ = false;
  bool hasData_ = false;
  uint32_t lastMs_ = 0;
  ImuData data_;
};
