#include <unity.h>
#include "Kinematics.h"
#include "Odometry.h"
#include "SafetySupervisor.h"
#include "VelocityPID.h"

void setUp() {}
void tearDown() {}

static SafetyInput in(uint32_t t, bool fresh, bool zero, bool estop = false,
                      Fault f = Fault::NONE) {
  return SafetyInput{t, estop, fresh, zero, false, f};
}

void test_butuh_netral_setelah_boot() {
  SafetySupervisor s(2000, false);
  TEST_ASSERT_TRUE(s.update(in(0, true, false)) == SafetyState::DISABLED);
  s.update(in(10, true, true));
  TEST_ASSERT_TRUE(s.update(in(20, true, false)) == SafetyState::ACTIVE);
}

void test_timeout_ramp_lalu_disable() {
  SafetySupervisor s(2000, false);
  s.update(in(0, true, true));
  s.update(in(10, true, false));
  TEST_ASSERT_TRUE(s.update(in(600, false, false)) == SafetyState::STOPPING);
  TEST_ASSERT_TRUE(s.update(in(2700, false, false)) == SafetyState::DISABLED);
}

void test_fault_terkunci_sampai_estop() {
  SafetySupervisor s(2000, false);
  s.update(in(0, true, true, false, Fault::STALL));
  TEST_ASSERT_TRUE(s.update(in(10, true, true)) == SafetyState::FAULT);
  s.update(in(20, true, true, true));
  TEST_ASSERT_TRUE(s.update(in(30, false, true)) == SafetyState::DISABLED);
}

void test_encoder_putus_terdeteksi() {
  WheelFaultMonitor m({0.35f, 0.03f, 700, 0.15f, 300, 1.3f, 200});
  Fault f = Fault::NONE;
  for (int i = 0; i < 70; ++i) f = m.update(0.5f, 0.0f, 0.8f, 10);
  TEST_ASSERT_TRUE(f == Fault::STALL);
}

void test_kinematika_dibatasi() {
  const WheelSpeeds w = twistToWheels(1.0f, 2.0f, 0.5f, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, w.right);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / 3.0f, w.left);
}

void test_odometri_menolak_lompatan_imu() {
  Odometry o(0.55f, 0.2f);
  ImuYaw y;
  y.valid = true;
  o.update(0.01f, 0.01f, y, 0.01f);
  y.yaw = 2.0f;  // glitch: harus diabaikan
  o.update(0.01f, 0.01f, y, 0.01f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.02f, o.pose().x);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, o.pose().theta);
}

void test_pid_dibatasi_tanpa_windup() {
  VelocityPID p(1.0f, 5.0f, 0.0f, 0.0f, 0.5f);
  for (int i = 0; i < 500; ++i) TEST_ASSERT_TRUE(p.update(5.0f, 0.0f, 0.01f) <= 1.0f);
  TEST_ASSERT_TRUE(p.update(0.0f, 0.0f, 0.01f) <= 0.01f);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_butuh_netral_setelah_boot);
  RUN_TEST(test_timeout_ramp_lalu_disable);
  RUN_TEST(test_fault_terkunci_sampai_estop);
  RUN_TEST(test_encoder_putus_terdeteksi);
  RUN_TEST(test_kinematika_dibatasi);
  RUN_TEST(test_odometri_menolak_lompatan_imu);
  RUN_TEST(test_pid_dibatasi_tanpa_windup);
  return UNITY_END();
}
