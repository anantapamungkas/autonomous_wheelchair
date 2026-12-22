/** @file SafetySupervisor.h  @brief State machine keselamatan dan deteksi fault roda. */
#pragma once
#include <stdint.h>

enum class SafetyState : uint8_t { DISABLED = 0, ACTIVE = 1, STOPPING = 2, ESTOP = 3, FAULT = 4 };
enum class Fault : uint8_t { NONE = 0, STALL = 1, WRONG_DIRECTION = 2, OVERSPEED = 3 };

struct SafetyInput {
  uint32_t nowMs;
  bool estop;          // tombol darurat ditekan
  bool cmdFresh;       // cmd_vel lebih baru dari timeout
  bool cmdZero;        // cmd_vel bernilai nol
  bool wheelsStopped;  // setpoint dan kecepatan ukur ~0
  Fault fault;
};

/**
 * @brief Menentukan kapan motor boleh aktif.
 * Setelah boot, E-stop, atau fault, gerak baru boleh dimulai sesudah cmd_vel nol diterima.
 * FAULT terkunci sampai E-stop ditekan lalu dilepas (atau reset daya).
 */
class SafetySupervisor {
 public:
  SafetySupervisor(uint32_t stopTimeoutMs, bool neutralAfterTimeout)
      : stopTimeoutMs_(stopTimeoutMs), neutralAfterTimeout_(neutralAfterTimeout) {}
  /** @brief Jalankan satu transisi. @return state baru */
  SafetyState update(const SafetyInput& in);
  SafetyState state() const { return state_; }
  Fault fault() const { return fault_; }
 private:
  uint32_t stopTimeoutMs_;
  bool neutralAfterTimeout_;
  SafetyState state_ = SafetyState::DISABLED;
  Fault fault_ = Fault::NONE;
  bool needNeutral_ = true;
  uint32_t stopSinceMs_ = 0;
};

struct FaultLimits {
  float stallEffort, stallSpeed;
  uint32_t stallMs;
  float wrongDirSpeed;
  uint32_t wrongDirMs;
  float overspeed;
  uint32_t overspeedMs;
};

/** @brief Deteksi encoder putus, arah terbalik, dan kecepatan berlebih pada satu roda. */
class WheelFaultMonitor {
 public:
  explicit WheelFaultMonitor(const FaultLimits& l) : lim_(l) {}
  /** @brief Perbarui timer fault. @return jenis fault bila terkonfirmasi */
  Fault update(float setpoint, float measured, float effort, uint32_t dtMs);
  void reset() { stallT_ = dirT_ = overT_ = 0; }
 private:
  FaultLimits lim_;
  uint32_t stallT_ = 0, dirT_ = 0, overT_ = 0;
};
