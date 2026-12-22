/**
 * @file bringup.cpp
 * @brief Uji hardware lewat Serial Monitor (tanpa ROS). Ketik "h" untuk daftar perintah.
 * Gerakan berhenti otomatis setelah 3 detik. LAKUKAN DENGAN RODA TERANGKAT.
 */
#include <Arduino.h>
#include <Watchdog_t4.h>
#include "ImuBno080.h"
#include "MotorDriver.h"
#include "VelocityPID.h"
#include "WheelEncoder.h"
#include "config.h"

namespace {
constexpr uint32_t RUN_MS = 3000;
constexpr float OL_LIMIT = 0.5f;
constexpr float CL_LIMIT = 0.5f;  // m/s

MotorDriver motors({{cfg::PIN_LEFT_RPWM, cfg::PIN_LEFT_LPWM, cfg::LEFT_MOTOR_SIGN},
                    {cfg::PIN_RIGHT_RPWM, cfg::PIN_RIGHT_LPWM, cfg::RIGHT_MOTOR_SIGN},
                    cfg::MOTOR_EN_PIN, cfg::PWM_FREQUENCY_HZ, cfg::PWM_BITS,
                    cfg::PWM_MAX_DUTY, cfg::PWM_DEADBAND, cfg::PWM_SLEW_PER_S});
WheelEncoder encL(cfg::PIN_ENC_LEFT_A, cfg::PIN_ENC_LEFT_B, cfg::LEFT_ENCODER_SIGN,
                  cfg::COUNTS_PER_WHEEL_REV, cfg::WHEEL_RADIUS_M);
WheelEncoder encR(cfg::PIN_ENC_RIGHT_A, cfg::PIN_ENC_RIGHT_B, cfg::RIGHT_ENCODER_SIGN,
                  cfg::COUNTS_PER_WHEEL_REV, cfg::WHEEL_RADIUS_M);
ImuBno080 imu(cfg::IMU_I2C_ADDRESS, cfg::PIN_IMU_INT, cfg::IMU_I2C_HZ, cfg::IMU_YAW_SIGN);
LowPassFilter lpfL(cfg::VEL_LPF_CUTOFF_HZ), lpfR(cfg::VEL_LPF_CUTOFF_HZ);
VelocityPID pidL(cfg::LEFT_PID.kp, cfg::LEFT_PID.ki, cfg::LEFT_PID.kd, cfg::LEFT_PID.kff,
                 cfg::PID_I_LIMIT);
VelocityPID pidR(cfg::RIGHT_PID.kp, cfg::RIGHT_PID.ki, cfg::RIGHT_PID.kd, cfg::RIGHT_PID.kff,
                 cfg::PID_I_LIMIT);
WDT_T4<WDT1> wdt;

enum class Mode { IDLE, OPEN_LOOP, CLOSED_LOOP };
Mode mode = Mode::IDLE;
float targetL = 0, targetR = 0;
uint32_t startMs = 0, lastUs = 0, tick = 0;
bool monitor = false;
char line[64];
size_t len = 0;

bool estop() { return cfg::ESTOP_ENABLED && digitalReadFast(cfg::PIN_ESTOP) == HIGH; }

void stopAll() {
  motors.emergencyStop();
  mode = Mode::IDLE;
  targetL = targetR = 0;
}

void start(Mode m, float l, float r) {
  if (estop()) { Serial.println("E-STOP aktif"); return; }
  stopAll();
  pidL.reset(); pidR.reset();
  targetL = l; targetR = r;
  mode = m;
  startMs = millis();
  motors.enableMotors(true);
  if (m == Mode::CLOSED_LOOP) Serial.println("t_ms,sp_L,v_L,u_L,sp_R,v_R,u_R");
}

void help() {
  Serial.println("h               bantuan\n"
                 "s               STOP\n"
                 "m               monitor tick + yaw on/off\n"
                 "z               nolkan encoder\n"
                 "o L R           open loop, effort -0.5..0.5\n"
                 "v L R           closed loop, m/s (cetak CSV)\n"
                 "p kp ki kd kff  ubah gain kedua roda");
}

void handle(const char* cmd) {
  float a = 0, b = 0, c = 0, d = 0;
  const int n = sscanf(cmd + 1, "%f %f %f %f", &a, &b, &c, &d);
  switch (cmd[0]) {
    case 's': stopAll(); Serial.println("STOP"); break;
    case 'm': monitor = !monitor; break;
    case 'z': encL.reset(); encR.reset(); break;
    case 'o':
      if (n == 2) start(Mode::OPEN_LOOP, constrain(a, -OL_LIMIT, OL_LIMIT),
                        constrain(b, -OL_LIMIT, OL_LIMIT));
      break;
    case 'v':
      if (n == 2) start(Mode::CLOSED_LOOP, constrain(a, -CL_LIMIT, CL_LIMIT),
                        constrain(b, -CL_LIMIT, CL_LIMIT));
      break;
    case 'p':
      if (n == 4) {
        pidL.setGains(a, b, c, d);
        pidR.setGains(a, b, c, d);
        Serial.println("gain diperbarui (sementara; salin ke config.h)");
      }
      break;
    default: help();
  }
}

void readSerial() {
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { line[len] = '\0'; handle(line); len = 0; }
    } else if (len < sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
}
}  // namespace

void setup() {
  motors.begin();
  if (cfg::ESTOP_ENABLED) pinMode(cfg::PIN_ESTOP, INPUT_PULLUP);
  Serial.begin(115200);
  if (!imu.begin()) Serial.println("PERINGATAN: BNO080 tidak terdeteksi");
  WDT_timings_t t;
  t.timeout = cfg::HW_WATCHDOG_S;
  wdt.begin(t);
  lastUs = micros();
}

void loop() {
  if (estop() && mode != Mode::IDLE) { stopAll(); Serial.println("E-STOP"); }
  readSerial();

  const uint32_t now = micros();
  if (now - lastUs < cfg::CONTROL_PERIOD_US) return;
  const float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  wdt.feed();
  imu.poll();

  const float vL = lpfL.update(encL.readDeltaMeters() / dt, dt);
  const float vR = lpfR.update(encR.readDeltaMeters() / dt, dt);

  if (mode != Mode::IDLE && millis() - startMs >= RUN_MS) { stopAll(); Serial.println("selesai"); }

  float uL = targetL, uR = targetR;
  if (mode == Mode::CLOSED_LOOP) {
    uL = pidL.update(targetL, vL, dt);
    uR = pidR.update(targetR, vR, dt);
  }
  if (mode != Mode::IDLE) motors.setEffort(uL, uR, dt);

  ++tick;
  if (mode == Mode::CLOSED_LOOP && tick % 5 == 0 && Serial.availableForWrite() > 80) {
    Serial.printf("%lu,%.2f,%.3f,%.2f,%.2f,%.3f,%.2f\n",
                  static_cast<unsigned long>(millis() - startMs), targetL, vL, uL, targetR, vR, uR);
  } else if (monitor && tick % 20 == 0 && Serial.availableForWrite() > 80) {
    Serial.printf("tickL=%ld tickR=%ld vL=%.3f vR=%.3f yaw=%.1f deg (imu %s)\n",
                  static_cast<long>(encL.ticks()), static_cast<long>(encR.ticks()), vL, vR,
                  imu.data().yaw * RAD_TO_DEG, imu.fresh(cfg::IMU_STALE_MS) ? "ok" : "--");
  }
}
