/** @file Odometry.h  @brief Odometri differential drive dengan fusi yaw IMU. */
#pragma once

struct Pose2D {
  float x = 0, y = 0, theta = 0;  // m, m, rad
  float vx = 0, wz = 0;           // m/s, rad/s
};

/** @brief Masukan yaw dari IMU untuk satu siklus. */
struct ImuYaw {
  bool valid = false;
  float yaw = 0;  // rad, CCW positif
  float wz = 0;   // rad/s
};

class Odometry {
 public:
  /** @param track jarak antar roda (m) @param maxDisagree batas beda IMU vs encoder (rad) */
  Odometry(float track, float maxDisagree) : track_(track), maxDisagree_(maxDisagree) {}
  /** @brief Integrasikan jarak tempuh tiap roda (m) selama dt (s). */
  void update(float dLeft, float dRight, const ImuYaw& imu, float dt);
  const Pose2D& pose() const { return pose_; }
 private:
  float track_, maxDisagree_;
  float lastImuYaw_ = 0;
  bool hasImuYaw_ = false;
  Pose2D pose_;
};
