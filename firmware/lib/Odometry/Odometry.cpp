#include "Odometry.h"
#include <math.h>

static float wrapAngle(float a) { return atan2f(sinf(a), cosf(a)); }

void Odometry::update(float dLeft, float dRight, const ImuYaw& imu, float dt) {
  if (dt <= 0.0f) return;
  const float ds = 0.5f * (dLeft + dRight);
  const float dThetaEnc = (dRight - dLeft) / track_;
  float dTheta = dThetaEnc;
  bool useImu = false;

  if (imu.valid) {
    if (hasImuYaw_) {
      const float dImu = wrapAngle(imu.yaw - lastImuYaw_);
      // Lompatan (reset IMU/glitch) ditolak; selip roda kecil dikoreksi IMU
      if (fabsf(dImu - dThetaEnc) < maxDisagree_) {
        dTheta = dImu;
        useImu = true;
      }
    }
    lastImuYaw_ = imu.yaw;
    hasImuYaw_ = true;
  } else {
    hasImuYaw_ = false;  // rebase saat IMU kembali
  }

  const float mid = pose_.theta + 0.5f * dTheta;
  pose_.x += ds * cosf(mid);
  pose_.y += ds * sinf(mid);
  pose_.theta = wrapAngle(pose_.theta + dTheta);
  pose_.vx = ds / dt;
  pose_.wz = useImu ? imu.wz : dTheta / dt;
}
