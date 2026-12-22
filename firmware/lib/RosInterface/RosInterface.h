/** @file RosInterface.h  @brief Jembatan rosserial (USB) <-> BaseController. */
#pragma once
#include <Arduino.h>  // harus sebelum ros.h (PROGMEM)
#include <ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/UInt8MultiArray.h>
#include <tf/tfMessage.h>
#include "BaseController.h"

class RosInterface {
 public:
  RosInterface(BaseController& base, const ImuBno080& imu);
  /** @brief Daftarkan publisher dan subscriber. */
  void begin();
  /** @brief Proses data masuk; panggil setiap iterasi loop(). */
  void spin() { nh_.spinOnce(); }
  /** @brief Publish odom, TF, tick, IMU, dan status (50 Hz). */
  void publish();
 private:
  void onCmdVel(const geometry_msgs::Twist& msg);
  // nav_msgs/Odometry ~720 byte: buffer keluaran default (512) TIDAK cukup
  ros::NodeHandle_<ArduinoHardware, 5, 8, 512, 2048> nh_;
  BaseController& base_;
  const ImuBno080& imu_;

  nav_msgs::Odometry odomMsg_;
  sensor_msgs::Imu imuMsg_;
  std_msgs::Int32MultiArray ticksMsg_;
  std_msgs::UInt8MultiArray statusMsg_;
  geometry_msgs::TransformStamped tfMsg_;
  tf::tfMessage tfArray_;
  int32_t ticks_[2] = {0, 0};
  uint8_t status_[2] = {0, 0};

  ros::Subscriber<geometry_msgs::Twist, RosInterface> cmdSub_;
  ros::Publisher odomPub_, imuPub_, ticksPub_, statusPub_, tfPub_;
};
