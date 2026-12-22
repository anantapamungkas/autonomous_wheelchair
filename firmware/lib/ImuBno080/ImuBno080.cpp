#include "ImuBno080.h"
#include <Wire.h>

bool ImuBno080::begin() {
  pinMode(intPin_, INPUT_PULLUP);
  Wire.begin();
  Wire.setClock(i2cHz_);
  ok_ = imu_.begin(address_, Wire, intPin_);
  if (ok_) enableReports();
  return ok_;
}

void ImuBno080::enableReports() {
  imu_.enableGameRotationVector(10);  // periode ms -> 100 Hz
  imu_.enableGyro(10);
}

void ImuBno080::poll() {
  if (!ok_) return;
  // Maksimum 4 paket per siklus agar loop tidak tertahan
  for (int i = 0; i < 4 && digitalReadFast(intPin_) == LOW; ++i) {
    const uint16_t report = imu_.getReadings();
    if (imu_.hasReset()) enableReports();  // sensor reboot: aktifkan ulang report
    if (report == SENSOR_REPORTID_GAME_ROTATION_VECTOR) {
      data_.qx = imu_.getQuatI();
      data_.qy = imu_.getQuatJ();
      data_.qz = imu_.getQuatK();
      data_.qw = imu_.getQuatReal();
      data_.yaw = yawSign_ * atan2f(2.0f * (data_.qw * data_.qz + data_.qx * data_.qy),
                                    1.0f - 2.0f * (data_.qy * data_.qy + data_.qz * data_.qz));
      lastMs_ = millis();
      hasData_ = true;
    } else if (report == SENSOR_REPORTID_GYROSCOPE) {
      data_.gx = imu_.getGyroX();
      data_.gy = imu_.getGyroY();
      data_.gz = imu_.getGyroZ();
    }
  }
}

bool ImuBno080::fresh(uint32_t maxAgeMs) const {
  return hasData_ && (millis() - lastMs_) <= maxAgeMs;
}
