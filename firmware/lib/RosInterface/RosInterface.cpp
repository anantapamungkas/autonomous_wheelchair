#include "RosInterface.h"

RosInterface::RosInterface(BaseController& base, const ImuBno080& imu)
    : base_(base),
      imu_(imu),
      cmdSub_("cmd_vel", &RosInterface::onCmdVel, this),
      odomPub_("odom", &odomMsg_),
      imuPub_("imu/data", &imuMsg_),
      ticksPub_("wheel_ticks", &ticksMsg_),
      statusPub_("base/status", &statusMsg_),
      // TransformBroadcaster bawaan hanya menerima NodeHandle default, jadi publish langsung
      tfPub_("/tf", &tfArray_) {}

void RosInterface::begin() {
  nh_.initNode();
  nh_.subscribe(cmdSub_);
  if (cfg::PUBLISH_ODOM) nh_.advertise(odomPub_);
  if (cfg::PUBLISH_IMU) nh_.advertise(imuPub_);
  if (cfg::PUBLISH_WHEEL_TICKS) nh_.advertise(ticksPub_);
  nh_.advertise(statusPub_);
  if (cfg::PUBLISH_TF) nh_.advertise(tfPub_);
  tfArray_.transforms = &tfMsg_;
  tfArray_.transforms_length = 1;

  odomMsg_.header.frame_id = cfg::FRAME_ODOM;
  odomMsg_.child_frame_id = cfg::FRAME_BASE;
  tfMsg_.header.frame_id = cfg::FRAME_ODOM;
  tfMsg_.child_frame_id = cfg::FRAME_BASE;
  imuMsg_.header.frame_id = cfg::FRAME_IMU;

  // Kovarians awal (diagonal); sesuaikan dari data uji. z/roll/pitch tidak diukur.
  const float poseVar[6] = {0.02f, 0.02f, 1e6f, 1e6f, 1e6f, 0.05f};
  const float twistVar[6] = {0.01f, 0.01f, 1e6f, 1e6f, 1e6f, 0.02f};
  for (int i = 0; i < 6; ++i) {
    odomMsg_.pose.covariance[i * 7] = poseVar[i];
    odomMsg_.twist.covariance[i * 7] = twistVar[i];
  }
  imuMsg_.orientation_covariance[0] = imuMsg_.orientation_covariance[4] = 0.01f;
  imuMsg_.orientation_covariance[8] = 0.02f;
  for (int i = 0; i < 9; i += 4) imuMsg_.angular_velocity_covariance[i] = 0.005f;
  imuMsg_.linear_acceleration_covariance[0] = -1;  // tidak tersedia

  ticksMsg_.data = ticks_;
  ticksMsg_.data_length = 2;
  statusMsg_.data = status_;
  statusMsg_.data_length = 2;
}

void RosInterface::onCmdVel(const geometry_msgs::Twist& msg) {
  base_.setCommand(msg.linear.x, msg.angular.z);
}

void RosInterface::publish() {
  if (!nh_.connected()) return;
  const ros::Time stamp = nh_.now();
  const Pose2D& p = base_.pose();
  const float qz = sinf(0.5f * p.theta), qw = cosf(0.5f * p.theta);

  if (cfg::PUBLISH_ODOM) {
    odomMsg_.header.stamp = stamp;
    odomMsg_.pose.pose.position.x = p.x;
    odomMsg_.pose.pose.position.y = p.y;
    odomMsg_.pose.pose.orientation.z = qz;
    odomMsg_.pose.pose.orientation.w = qw;
    odomMsg_.twist.twist.linear.x = p.vx;
    odomMsg_.twist.twist.angular.z = p.wz;
    odomPub_.publish(&odomMsg_);
  }
  if (cfg::PUBLISH_TF) {
    tfMsg_.header.stamp = stamp;
    tfMsg_.transform.translation.x = p.x;
    tfMsg_.transform.translation.y = p.y;
    tfMsg_.transform.rotation.z = qz;
    tfMsg_.transform.rotation.w = qw;
    tfPub_.publish(&tfArray_);
  }
  if (cfg::PUBLISH_WHEEL_TICKS) {
    ticks_[0] = base_.leftTicks();
    ticks_[1] = base_.rightTicks();
    ticksPub_.publish(&ticksMsg_);
  }
  if (cfg::PUBLISH_IMU && imu_.fresh(cfg::IMU_STALE_MS)) {
    const ImuData& d = imu_.data();
    imuMsg_.header.stamp = stamp;
    // Data mentah frame sensor; arah pasang IMU diatur lewat TF base_link -> imu_link
    imuMsg_.orientation.x = d.qx;
    imuMsg_.orientation.y = d.qy;
    imuMsg_.orientation.z = d.qz;
    imuMsg_.orientation.w = d.qw;
    imuMsg_.angular_velocity.x = d.gx;
    imuMsg_.angular_velocity.y = d.gy;
    imuMsg_.angular_velocity.z = d.gz;
    imuPub_.publish(&imuMsg_);
  }
  status_[0] = static_cast<uint8_t>(base_.state());
  status_[1] = static_cast<uint8_t>(base_.fault());
  statusPub_.publish(&statusMsg_);
}
