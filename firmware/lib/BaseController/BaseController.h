/** @file BaseController.h  @brief Menggabungkan encoder, PID, odometri, safety, dan motor. */
#pragma once
#include "ImuBno080.h"
#include "Kinematics.h"
#include "MotorDriver.h"
#include "Odometry.h"
#include "SafetySupervisor.h"
#include "VelocityPID.h"
#include "WheelEncoder.h"
#include "config.h"

class BaseController {
 public:
  BaseController();
  /** @brief Inisialisasi motor (nonaktif) dan pin E-stop. */
  void begin();
  /** @brief Perintah kecepatan (m/s, rad/s); NaN/Inf diabaikan, sisanya dibatasi. */
  void setCommand(float vx, float wz);
  /** @brief Satu siklus kontrol 100 Hz. */
  void update(float dt, const ImuBno080& imu);
  /** @brief Periksa E-stop; panggil setiap iterasi loop(). */
  void checkEstop();

  const Pose2D& pose() const { return odom_.pose(); }
  int32_t leftTicks() const { return encL_.ticks(); }
  int32_t rightTicks() const { return encR_.ticks(); }
  SafetyState state() const { return safety_.state(); }
  Fault fault() const { return safety_.fault(); }

 private:
  bool estopPressed() const;
  MotorDriver motors_;
  WheelEncoder encL_, encR_;
  LowPassFilter lpfL_, lpfR_;
  VelocityPID pidL_, pidR_;
  Odometry odom_;
  SafetySupervisor safety_;
  WheelFaultMonitor monL_, monR_;
  float cmdV_ = 0, cmdW_ = 0;  // perintah terakhir
  float setV_ = 0, setW_ = 0;  // setelah ramp
  float effL_ = 0, effR_ = 0;
  Fault pendingFault_ = Fault::NONE;
  bool hasCmd_ = false;
  uint32_t cmdMs_ = 0;
};
