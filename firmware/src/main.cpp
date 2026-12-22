/** @file main.cpp  @brief Firmware produksi: scheduler non-blocking. */
#include <Arduino.h>
#include <Watchdog_t4.h>
#include "BaseController.h"
#include "RosInterface.h"

namespace {
BaseController base;
ImuBno080 imu(cfg::IMU_I2C_ADDRESS, cfg::PIN_IMU_INT, cfg::IMU_I2C_HZ, cfg::IMU_YAW_SIGN);
RosInterface rosIf(base, imu);
WDT_T4<WDT1> wdt;

/** Tugas periodik berbasis micros(); tidak mengejar siklus yang terlewat. */
struct Periodic {
  uint32_t period;
  uint32_t last;
  bool due(uint32_t now) {
    const uint32_t elapsed = now - last;
    if (elapsed < period) return false;
    last = elapsed > 2 * period ? now : last + period;
    return true;
  }
};
Periodic imuTask{cfg::IMU_PERIOD_US, 0};
Periodic controlTask{cfg::CONTROL_PERIOD_US, 0};
Periodic publishTask{cfg::PUBLISH_PERIOD_US, 0};
uint32_t lastControlUs = 0;
bool imuOk = false;

/** LED: solid = aktif, kedip cepat = E-stop/fault, kedip 1 Hz = siaga, lambat = IMU gagal. */
void updateLed() {
  const SafetyState s = base.state();
  const uint32_t ms = millis();
  bool on = (ms / (imuOk ? 500 : 1500)) % 2;
  if (s == SafetyState::ACTIVE || s == SafetyState::STOPPING) on = true;
  if (s == SafetyState::ESTOP || s == SafetyState::FAULT) on = (ms / 100) % 2;
  digitalWriteFast(cfg::PIN_LED, on);
}
}  // namespace

void setup() {
  base.begin();  // paling awal: EN = LOW
  pinMode(cfg::PIN_LED, OUTPUT);
  imuOk = imu.begin();  // tanpa IMU, odometri memakai encoder saja
  rosIf.begin();

  WDT_timings_t t;
  t.timeout = cfg::HW_WATCHDOG_S;
  wdt.begin(t);
  imuTask.last = controlTask.last = publishTask.last = lastControlUs = micros();
}

void loop() {
  base.checkEstop();
  rosIf.spin();

  if (imuTask.due(micros())) imu.poll();

  if (controlTask.due(micros())) {
    const uint32_t now = micros();
    // dt dari waktu nyata antar siklus kontrol
    const float dt = constrain((now - lastControlUs) * 1e-6f, 0.001f, 0.1f);
    lastControlUs = now;
    base.update(dt, imu);
    wdt.feed();  // hanya bila loop kontrol benar-benar berjalan
  }

  if (publishTask.due(micros())) rosIf.publish();
  updateLed();
}
