#include "BaseController.h"

namespace {
const MotorDriverConfig MOTOR_CFG = {
    {cfg::PIN_LEFT_RPWM, cfg::PIN_LEFT_LPWM, cfg::LEFT_MOTOR_SIGN},
    {cfg::PIN_RIGHT_RPWM, cfg::PIN_RIGHT_LPWM, cfg::RIGHT_MOTOR_SIGN},
    cfg::MOTOR_EN_PIN, cfg::PWM_FREQUENCY_HZ, cfg::PWM_BITS,
    cfg::PWM_MAX_DUTY, cfg::PWM_DEADBAND, cfg::PWM_SLEW_PER_S};

const FaultLimits FAULT_LIMITS = {
    cfg::STALL_EFFORT, cfg::STALL_SPEED_MPS, cfg::STALL_TIME_MS,
    cfg::WRONG_DIR_SPEED_MPS, cfg::WRONG_DIR_TIME_MS,
    cfg::OVERSPEED_MPS, cfg::OVERSPEED_TIME_MS};

// ISR: putus EN tanpa menunggu loop
void estopIsr() {
  if (digitalReadFast(cfg::PIN_ESTOP) == HIGH) digitalWriteFast(cfg::MOTOR_EN_PIN, LOW);
}
}  // namespace

BaseController::BaseController()
    : motors_(MOTOR_CFG),
      encL_(cfg::PIN_ENC_LEFT_A, cfg::PIN_ENC_LEFT_B, cfg::LEFT_ENCODER_SIGN,
            cfg::COUNTS_PER_WHEEL_REV, cfg::WHEEL_RADIUS_M),
      encR_(cfg::PIN_ENC_RIGHT_A, cfg::PIN_ENC_RIGHT_B, cfg::RIGHT_ENCODER_SIGN,
            cfg::COUNTS_PER_WHEEL_REV, cfg::WHEEL_RADIUS_M),
      lpfL_(cfg::VEL_LPF_CUTOFF_HZ),
      lpfR_(cfg::VEL_LPF_CUTOFF_HZ),
      pidL_(cfg::LEFT_PID.kp, cfg::LEFT_PID.ki, cfg::LEFT_PID.kd, cfg::LEFT_PID.kff,
            cfg::PID_I_LIMIT),
      pidR_(cfg::RIGHT_PID.kp, cfg::RIGHT_PID.ki, cfg::RIGHT_PID.kd, cfg::RIGHT_PID.kff,
            cfg::PID_I_LIMIT),
      odom_(cfg::WHEEL_SEPARATION_M, cfg::IMU_MAX_DISAGREE_RAD),
      safety_(cfg::STOP_TIMEOUT_MS, cfg::NEUTRAL_AFTER_TIMEOUT),
      monL_(FAULT_LIMITS),
      monR_(FAULT_LIMITS) {}

void BaseController::begin() {
  motors_.begin();
  if (cfg::ESTOP_ENABLED) {
    pinMode(cfg::PIN_ESTOP, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(cfg::PIN_ESTOP), estopIsr, RISING);
  }
}

bool BaseController::estopPressed() const {
  return cfg::ESTOP_ENABLED && digitalReadFast(cfg::PIN_ESTOP) == HIGH;
}

void BaseController::checkEstop() {
  if (estopPressed()) motors_.emergencyStop();
}

void BaseController::setCommand(float vx, float wz) {
  if (!isfinite(vx) || !isfinite(wz)) return;
  cmdV_ = constrain(vx, -cfg::MAX_LINEAR_MPS, cfg::MAX_LINEAR_MPS);
  cmdW_ = constrain(wz, -cfg::MAX_ANGULAR_RPS, cfg::MAX_ANGULAR_RPS);
  cmdMs_ = millis();
  hasCmd_ = true;
}

void BaseController::update(float dt, const ImuBno080& imu) {
  // 1. Pengukuran dan odometri (selalu jalan, termasuk saat motor mati)
  const float dL = encL_.readDeltaMeters();
  const float dR = encR_.readDeltaMeters();
  const float velL = lpfL_.update(dL / dt, dt);
  const float velR = lpfR_.update(dR / dt, dt);

  ImuYaw yaw;
  yaw.valid = imu.fresh(cfg::IMU_STALE_MS);
  yaw.yaw = imu.data().yaw;
  yaw.wz = cfg::IMU_YAW_SIGN * imu.data().gz;
  odom_.update(dL, dR, yaw, dt);

  // 2. Safety
  const uint32_t now = millis();
  SafetyInput in;
  in.nowMs = now;
  in.estop = estopPressed();
  in.cmdFresh = hasCmd_ && (now - cmdMs_) < cfg::CMD_TIMEOUT_MS;
  in.cmdZero = fabsf(cmdV_) < 0.01f && fabsf(cmdW_) < 0.01f;
  in.wheelsStopped = fabsf(setV_) < 0.01f && fabsf(setW_) < 0.01f &&
                     fabsf(velL) < 0.03f && fabsf(velR) < 0.03f;
  in.fault = pendingFault_;
  pendingFault_ = Fault::NONE;
  const SafetyState st = safety_.update(in);

  if (st != SafetyState::ACTIVE && st != SafetyState::STOPPING) {
    if (st == SafetyState::DISABLED) motors_.enableMotors(false);
    else motors_.emergencyStop();
    setV_ = setW_ = effL_ = effR_ = 0.0f;
    pidL_.reset(); pidR_.reset();
    monL_.reset(); monR_.reset();
    return;
  }

  // 3. Ramp pada twist, lalu konversi ke roda
  const bool active = st == SafetyState::ACTIVE;
  setV_ = rampToward(setV_, active ? cmdV_ : 0.0f, cfg::LINEAR_ACCEL, cfg::LINEAR_DECEL, dt);
  setW_ = rampToward(setW_, active ? cmdW_ : 0.0f, cfg::ANGULAR_ACCEL, cfg::ANGULAR_DECEL, dt);
  const WheelSpeeds sp =
      twistToWheels(setV_, setW_, cfg::WHEEL_SEPARATION_M, cfg::MAX_WHEEL_MPS);

  // 4. Deteksi fault memakai effort siklus sebelumnya
  const uint32_t dtMs = static_cast<uint32_t>(dt * 1000.0f + 0.5f);
  const Fault fL = monL_.update(sp.left, velL, effL_, dtMs);
  const Fault fR = monR_.update(sp.right, velR, effR_, dtMs);
  pendingFault_ = fL != Fault::NONE ? fL : fR;
  if (pendingFault_ != Fault::NONE) {
    motors_.emergencyStop();
    return;
  }

  // 5. Kontrol
  motors_.enableMotors(true);
  effL_ = pidL_.update(sp.left, velL, dt);
  effR_ = pidR_.update(sp.right, velR, dt);
  motors_.setEffort(effL_, effR_, dt);
}
