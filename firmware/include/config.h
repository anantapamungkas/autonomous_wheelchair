/**
 * @file config.h
 * @brief Satu-satunya tempat untuk pinout, parameter fisik, tuning, dan toggle fitur.
 */
#pragma once
#include <stdint.h>

namespace cfg {

// ===== PINOUT (Teensy 4.1: logika 3.3 V, pin TIDAK 5 V tolerant) =====
constexpr uint8_t PIN_LEFT_RPWM  = 2;
constexpr uint8_t PIN_LEFT_LPWM  = 3;
constexpr uint8_t PIN_RIGHT_RPWM = 4;
constexpr uint8_t PIN_RIGHT_LPWM = 5;
constexpr uint8_t MOTOR_EN_PIN   = 6;   // R_EN + L_EN kedua BTS7960; WAJIB pull-down 10k
constexpr uint8_t PIN_ENC_LEFT_A  = 20;
constexpr uint8_t PIN_ENC_LEFT_B  = 21;
constexpr uint8_t PIN_ENC_RIGHT_A = 22;
constexpr uint8_t PIN_ENC_RIGHT_B = 23;
constexpr uint8_t PIN_IMU_INT = 17;     // SDA = 18, SCL = 19 (Wire)
constexpr uint8_t PIN_ESTOP = 9;        // kontak NC ke GND: LOW = aman, HIGH = ditekan/putus
constexpr uint8_t PIN_LED   = 13;

// ===== PARAMETER FISIK =====
constexpr float WHEEL_RADIUS_M     = 0.16f;
constexpr float WHEEL_SEPARATION_M = 0.55f;
constexpr float ENCODER_PPR        = 1000.0f;  // pulsa per putaran per channel
constexpr float GEAR_RATIO         = 1.0f;     // putaran encoder per 1 putaran roda
constexpr float COUNTS_PER_WHEEL_REV = ENCODER_PPR * 4.0f * GEAR_RATIO;  // decoding x4

// Tanda (+1/-1). Target: roda maju => count naik, dan perintah positif => maju
constexpr int8_t LEFT_ENCODER_SIGN  = 1;
constexpr int8_t RIGHT_ENCODER_SIGN = -1;
constexpr int8_t LEFT_MOTOR_SIGN    = 1;
constexpr int8_t RIGHT_MOTOR_SIGN   = -1;

// ===== BATAS GERAK (utamakan keselamatan penumpang) =====
constexpr float MAX_LINEAR_MPS  = 0.8f;
constexpr float MAX_ANGULAR_RPS = 0.8f;
constexpr float MAX_WHEEL_MPS   = 1.0f;
constexpr float LINEAR_ACCEL    = 0.4f;   // m/s^2
constexpr float LINEAR_DECEL    = 0.8f;
constexpr float ANGULAR_ACCEL   = 1.0f;   // rad/s^2
constexpr float ANGULAR_DECEL   = 2.0f;

// ===== PWM =====
constexpr float   PWM_FREQUENCY_HZ = 20000.0f;  // BTS7960 maks. 25 kHz
constexpr uint8_t PWM_BITS         = 12;
constexpr float   PWM_MAX_DUTY     = 0.60f;     // naikkan bertahap setelah lolos uji
constexpr float   PWM_DEADBAND     = 0.06f;     // duty minimum agar motor mulai berputar
constexpr float   PWM_SLEW_PER_S   = 4.0f;      // perubahan effort maksimum per detik

// ===== PID (effort -1..1 dari kecepatan m/s) =====
struct PidGains { float kp, ki, kd, kff; };
constexpr PidGains LEFT_PID  = {0.6f, 1.2f, 0.0f, 0.8f};
constexpr PidGains RIGHT_PID = {0.6f, 1.2f, 0.0f, 0.8f};
constexpr float PID_I_LIMIT       = 0.5f;
constexpr float VEL_LPF_CUTOFF_HZ = 10.0f;

// ===== TIMING (mikrodetik) =====
constexpr uint32_t CONTROL_PERIOD_US = 10000;  // 100 Hz
constexpr uint32_t IMU_PERIOD_US     = 10000;  // 100 Hz
constexpr uint32_t PUBLISH_PERIOD_US = 20000;  // 50 Hz

// ===== SAFETY =====
constexpr bool     ESTOP_ENABLED         = true;
constexpr uint32_t CMD_TIMEOUT_MS        = 500;
constexpr uint32_t STOP_TIMEOUT_MS       = 2000;   // batas ramp-down sebelum EN = LOW
constexpr bool     NEUTRAL_AFTER_TIMEOUT = false;  // true: wajib cmd nol setelah timeout
constexpr float    HW_WATCHDOG_S         = 0.5f;   // reset MCU bila loop macet
constexpr float    STALL_EFFORT          = 0.35f;  // effort besar tetapi roda diam
constexpr float    STALL_SPEED_MPS       = 0.03f;
constexpr uint32_t STALL_TIME_MS         = 700;
constexpr float    WRONG_DIR_SPEED_MPS   = 0.15f;  // arah ukur berlawanan dengan target
constexpr uint32_t WRONG_DIR_TIME_MS     = 300;
constexpr float    OVERSPEED_MPS         = 1.3f;
constexpr uint32_t OVERSPEED_TIME_MS     = 200;

// ===== IMU =====
constexpr uint8_t  IMU_I2C_ADDRESS = 0x4B;      // 0x4A bila jumper alamat diubah
constexpr uint32_t IMU_I2C_HZ      = 400000;
constexpr int8_t   IMU_YAW_SIGN    = 1;         // yaw harus naik saat putar CCW
constexpr uint32_t IMU_STALE_MS    = 100;
constexpr float    IMU_MAX_DISAGREE_RAD = 0.2f; // per siklus; di atas ini pakai encoder

// ===== ROS =====
constexpr bool PUBLISH_ODOM        = true;
constexpr bool PUBLISH_TF          = true;  // false bila robot_localization yang mengirim TF
constexpr bool PUBLISH_WHEEL_TICKS = true;
constexpr bool PUBLISH_IMU         = true;
constexpr const char* FRAME_ODOM = "odom";
constexpr const char* FRAME_BASE = "base_link";
constexpr const char* FRAME_IMU  = "imu_link";

}  // namespace cfg
