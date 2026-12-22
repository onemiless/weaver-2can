#pragma once
#include <stdint.h>
#include <string.h>

// Speed orchestration (practical Party CAN A + Chassis CAN B profile):
// - Editable per-limit offset profile for fused speed limits 5..145 km/h (step 5),
//   offsets -30..+30 km/h (step 5), resulting target 5..145 km/h; INT8_MAX = unconfigured.
// - Reads Party CAN A core speed/safety streams (0x39B, 0x286, 0x118, 0x257, 0x145,
//   0x155, 0x2B9) with automatic 0x399 fallback whenever 0x39B is stale, and Chassis
//   CAN B 0x3C2 MUX 1 switch status.
// - Malformed frames (DLC, checksum, SNA/fault/reserved values) are dropped before they touch
//   any state or freshness stamp; the last good value then simply ages out.
// - Requests +5 / -5 km/h via right-wheel tilt (0x59 / 0x56) when |delta| >= 5 km/h,
//   and +1 / -1 km/h via single right-wheel scroll tick for < 5 km/h final trim.
// - Closed loop on 0x286: any set-speed change ends the pending step, and the next step is
//   recomputed from the real set speed after 500 ms. There are no hard locks:
//   * TX failure, missing feedback and CAN recovery only back off, and a retry always needs
//     a 0x286 received after the back-off began.
//   * Driver wheel input, 3 consecutive steps without feedback, or more than 3 unexplained
//     speed corrections pause the current speed-limit zone only. The pause ends on a new
//     fused limit, cruise exit (cruise_state 0/1/5), UP<->DOWN gesture, Resume or disable.

static constexpr uint8_t SPEED_ORCH_RULE_COUNT = 29u; // 5..145 km/h in steps of 5
static constexpr int8_t SPEED_ORCH_OFFSET_UNSET = 127;
static constexpr int8_t SPEED_ORCH_OFFSET_MIN = -30;
static constexpr int8_t SPEED_ORCH_OFFSET_MAX = 30;
static constexpr uint8_t SPEED_ORCH_MIN_KPH = 5u;
static constexpr uint8_t SPEED_ORCH_MAX_KPH = 145u;

static constexpr uint32_t SPEED_ORCH_IDLE_FRESH_MS = 1500u;     // 0x3C2 MUX 1
static constexpr uint32_t SPEED_ORCH_DAS_FRESH_MS = 2000u;      // 0x39B / 0x399 (2 Hz)
static constexpr uint32_t SPEED_ORCH_DI_STATE_FRESH_MS = 1000u; // 0x286 (10 Hz)
static constexpr uint32_t SPEED_ORCH_FAST_FRESH_MS = 500u;      // 0x118 0x257 0x145 0x155 0x2B9
static constexpr uint32_t SPEED_ORCH_EVAL_INTERVAL_MS = 20u;
static constexpr uint32_t SPEED_ORCH_STEP_INTERVAL_MS = 500u;
static constexpr uint32_t SPEED_ORCH_FEEDBACK_TIMEOUT_MS = 1200u;
static constexpr uint32_t SPEED_ORCH_RETRY_MS = 2000u;          // no feedback / TX error
static constexpr uint32_t SPEED_ORCH_TX_BUSY_RETRY_MS = 500u;   // TWAI queue full
static constexpr uint32_t SPEED_ORCH_RECOVERY_QUIET_MS = 1200u; // after CAN recovery
static constexpr uint32_t SPEED_ORCH_RESUME_GESTURE_MS = 1500u; // dev-sp UP<->DOWN gesture window
static constexpr uint32_t SPEED_ORCH_GUARD_MS = 1200u;          // absorb the car's own set-speed ramp
static constexpr uint8_t SPEED_ORCH_ZONE_MAX_FAILURES = 3u;     // consecutive, per limit zone
static constexpr uint8_t SPEED_ORCH_ZONE_MAX_CORRECTIONS = 3u;  // per limit zone

static constexpr uint8_t SPEED_ORCH_PEDAL_PRESSED_RAW = 5u;     // 0x118 pedal deadband
static constexpr uint8_t SPEED_ORCH_AP_ACTIVE_FSD = 6u;
static constexpr uint8_t SPEED_ORCH_GEAR_D = 4u;

enum SpeedOrchBlockReasonPure : uint8_t {
  SPEED_ORCH_BLOCK_NONE = 0,
  SPEED_ORCH_BLOCK_MANUAL_WHEEL = 1,
  SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT = 2,
  SPEED_ORCH_BLOCK_DRIVER_OVERRIDE = 4
};

enum SpeedOrchGateReasonPure : uint8_t {
  SPEED_ORCH_GATE_READY = 0,
  SPEED_ORCH_GATE_DISABLED = 1,
  SPEED_ORCH_GATE_BUS_NOT_READY = 2,
  SPEED_ORCH_GATE_BLOCKED = 3,
  SPEED_ORCH_GATE_NO_SWITCH_IDLE = 4,
  SPEED_ORCH_GATE_NO_DAS = 5,
  SPEED_ORCH_GATE_NO_FSD = 6,
  SPEED_ORCH_GATE_NO_LIMIT = 7,
  SPEED_ORCH_GATE_NO_RULE = 8,
  SPEED_ORCH_GATE_NO_DI_STATE = 9,
  SPEED_ORCH_GATE_NOT_KPH = 10,
  SPEED_ORCH_GATE_NO_CRUISE = 11,
  SPEED_ORCH_GATE_STOCK_PARKING = 12,
  SPEED_ORCH_GATE_AEB = 13,
  SPEED_ORCH_GATE_NO_GEAR_D = 14,
  SPEED_ORCH_GATE_PEDAL_PRESSED = 15,
  SPEED_ORCH_GATE_BRAKE_OR_STOP = 16,
  SPEED_ORCH_GATE_SIGNAL_STALE = 17,
  SPEED_ORCH_GATE_PENDING_FEEDBACK = 18,
  SPEED_ORCH_GATE_STABILIZING = 19,
  SPEED_ORCH_GATE_AT_TARGET = 20,
  SPEED_ORCH_GATE_RETRY_BACKOFF = 21
};

enum SpeedOrchApplyResultPure : uint8_t {
  SPEED_ORCH_APPLY_OK = 0,
  SPEED_ORCH_APPLY_INVALID = 1,
  SPEED_ORCH_APPLY_SAVE_FAILED = 2
};

struct SpeedOrchConfigPure {
  bool enabled;
  int8_t offsets[SPEED_ORCH_RULE_COUNT];
};

static inline void speedOrchConfigInitPure(SpeedOrchConfigPure &cfg) {
  cfg.enabled = false;
  memset(cfg.offsets, SPEED_ORCH_OFFSET_UNSET, sizeof(cfg.offsets));
}

static inline bool speedOrchOffsetValidPure(uint8_t limitKph, int8_t offset) {
  if (limitKph < SPEED_ORCH_MIN_KPH || limitKph > SPEED_ORCH_MAX_KPH || (limitKph % 5u) != 0u) {
    return false;
  }
  if (offset == SPEED_ORCH_OFFSET_UNSET) return true;
  if (offset < SPEED_ORCH_OFFSET_MIN || offset > SPEED_ORCH_OFFSET_MAX || (offset % 5) != 0) {
    return false;
  }
  const int target = (int)limitKph + (int)offset;
  return target >= (int)SPEED_ORCH_MIN_KPH && target <= (int)SPEED_ORCH_MAX_KPH;
}

static inline bool speedOrchConfigValidPure(const SpeedOrchConfigPure &cfg) {
  for (uint8_t i = 0; i < SPEED_ORCH_RULE_COUNT; ++i) {
    const uint8_t limitKph = (uint8_t)((i + 1u) * 5u);
    if (!speedOrchOffsetValidPure(limitKph, cfg.offsets[i])) return false;
  }
  return true;
}

static inline uint8_t speedOrchRuleCountPure(const SpeedOrchConfigPure &cfg) {
  uint8_t count = 0;
  for (uint8_t i = 0; i < SPEED_ORCH_RULE_COUNT; ++i) {
    if (cfg.offsets[i] != SPEED_ORCH_OFFSET_UNSET) ++count;
  }
  return count;
}

static inline uint8_t speedOrchTargetKphPure(const SpeedOrchConfigPure &cfg, uint8_t limitKph) {
  if (limitKph < SPEED_ORCH_MIN_KPH || limitKph > SPEED_ORCH_MAX_KPH || (limitKph % 5u) != 0u) {
    return 0u;
  }
  const int8_t offset = cfg.offsets[(limitKph / 5u) - 1u];
  if (offset == SPEED_ORCH_OFFSET_UNSET) return 0u;
  const int target = (int)limitKph + (int)offset;
  if (target < (int)SPEED_ORCH_MIN_KPH || target > (int)SPEED_ORCH_MAX_KPH) return 0u;
  return (uint8_t)target;
}

static inline bool speedOrchIsDriverPausePure(uint8_t blockReason) {
  return blockReason == SPEED_ORCH_BLOCK_MANUAL_WHEEL ||
         blockReason == SPEED_ORCH_BLOCK_DRIVER_OVERRIDE;
}

struct SpeedOrchRxSlotPure {
  bool seen;
  uint32_t lastMs;
  uint32_t rxOk;
};

static inline void speedOrchSlotTouchPure(SpeedOrchRxSlotPure &slot, uint32_t nowMs) {
  slot.seen = true;
  slot.lastMs = nowMs;
  ++slot.rxOk;
}

static inline bool speedOrchSlotFreshPure(const SpeedOrchRxSlotPure &slot, uint32_t nowMs,
                                          uint32_t maxAgeMs) {
  return slot.seen && (uint32_t)(nowMs - slot.lastMs) <= maxAgeMs;
}

// Fallback priority order; index into SpeedOrchSignalsPure::das is source - 1.
enum SpeedOrchDasSourcePure : uint8_t {
  SPEED_ORCH_DAS_NONE = 0,
  SPEED_ORCH_DAS_PARTY_39B = 1,
  SPEED_ORCH_DAS_CHASSIS_399 = 2,
  SPEED_ORCH_DAS_PARTY_399 = 3 // 8-byte Party 0x399, e.g. Model YL
};

struct SpeedOrchDasPure {
  SpeedOrchRxSlotPure slot;
  uint8_t apState;
  uint8_t limitKph;
  uint32_t limitMs; // last frame that carried a known limit
};

struct SpeedOrchSignalsPure {
  SpeedOrchDasPure das[3];
  SpeedOrchRxSlotPure diState;   // Party CAN A 0x286
  SpeedOrchRxSlotPure diSys;     // Party CAN A 0x118
  SpeedOrchRxSlotPure diSpeed;   // Party CAN A 0x257
  SpeedOrchRxSlotPure espStatus; // Party CAN A 0x145
  SpeedOrchRxSlotPure espB;      // Party CAN A 0x155
  SpeedOrchRxSlotPure dasCtrl;   // Party CAN A 0x2B9

  uint8_t cruiseState;
  uint16_t digitalSpeedHalf;
  bool speedUnitsKph;
  bool summonActive;
  bool summonPrev;
  bool cruiseEnabledPrev;

  uint8_t gear;
  uint8_t accelPedalPosRaw;
  uint16_t vehicleSpeedRaw;
  bool brakePressed;
  bool standstill;
  uint8_t dasAebEvent;
  bool autoparkActive;
};

struct SpeedOrchWheelStatePure {
  bool idleValid;
  uint8_t idleTail; // byte 7 of the live idle frame; bytes 0..6 are constant
  uint32_t idleMs;
  uint32_t rx3c2Count;
  int8_t wheelDir;  // last physical scroll direction (+1 up / -1 down) for UP<->DOWN resume
  uint32_t wheelMs;
  bool resumeWaitIdle;
  bool seenIdleInCruise;

  uint8_t target;
  uint16_t observedHalf;
  uint32_t sinceMs;
  int8_t pending; // signed km/h (+5, -5, +1, -1) awaiting 0x286 readback
  uint32_t diSeq; // accepted 0x286 frames; survives CAN recovery
  uint32_t refDiSeq; // diSeq when the pending step or back-off began

  bool blocked;
  uint8_t blockReason;
  uint8_t zoneLimitKph; // last known fused limit; a pause and the counters below belong to it
  uint8_t zoneFailures;
  uint8_t zoneCorrections;

  uint32_t holdMs; // back-off length, 0 = none
  uint32_t holdStartMs;
  uint32_t guardStartMs;
  int8_t guardDir; // direction absorbed by the guard, 0 = both

  uint8_t gateReason;
  int8_t lastSentStep;
  uint32_t txAttempt;
  uint32_t txOk;
  uint32_t txFail;
  uint32_t feedbackMatched;
};

struct SpeedOrchRuntimePure {
  SpeedOrchSignalsPure sig;
  SpeedOrchWheelStatePure wheel;
};

static inline void speedOrchRuntimeResetPure(SpeedOrchRuntimePure &rt) {
  rt = SpeedOrchRuntimePure{};
  rt.wheel.gateReason = SPEED_ORCH_GATE_DISABLED;
}

// Clears any pause, back-off and in-flight step. The live 0x3C2 idle template and lifetime
// counters stay.
static inline void speedOrchResumePure(SpeedOrchWheelStatePure &w) {
  w.blocked = false;
  w.blockReason = SPEED_ORCH_BLOCK_NONE;
  w.zoneFailures = 0u;
  w.zoneCorrections = 0u;
  w.pending = 0;
  w.target = 0u;
  w.holdMs = 0u;
  w.wheelDir = 0;
  w.resumeWaitIdle = false;
}

// Saving a config keeps an active pause; disabling clears it.
static inline void speedOrchWheelConfigUpdatedPure(SpeedOrchWheelStatePure &w, bool enabled) {
  w.target = 0u;
  if (!enabled) {
    speedOrchResumePure(w);
    w.gateReason = SPEED_ORCH_GATE_DISABLED;
  }
}

static inline void speedOrchHoldPure(SpeedOrchWheelStatePure &w, uint32_t nowMs, uint32_t holdMs) {
  w.pending = 0;
  w.target = 0u;
  w.holdMs = holdMs;
  w.holdStartMs = nowMs;
  w.refDiSeq = w.diSeq;
}

// CAN recovery: drop only the evidence owned by the recovered bus, then stay quiet until the
// set speed has settled and been read again.
static inline void speedOrchRuntimeInvalidatePure(SpeedOrchRuntimePure &rt, bool partyA,
                                                  bool chassisB, uint32_t nowMs) {
  SpeedOrchDasPure &chassisDas = rt.sig.das[SPEED_ORCH_DAS_CHASSIS_399 - 1u];
  if (chassisB) {
    chassisDas = SpeedOrchDasPure{};
    rt.wheel.idleValid = false;
    rt.wheel.seenIdleInCruise = false;
  }
  if (partyA) {
    const SpeedOrchDasPure keep = chassisDas;
    rt.sig = SpeedOrchSignalsPure{};
    chassisDas = keep;
  }
  speedOrchHoldPure(rt.wheel, nowMs, SPEED_ORCH_RECOVERY_QUIET_MS);
}

static inline bool speedOrchIsAutoparkAccStatePure(uint8_t accState) {
  return accState == 5u || accState == 6u || accState == 9u || accState == 11u;
}

static inline bool speedOrchIsCruiseEnabledStatePure(uint8_t cruiseState) {
  return cruiseState == 2u || cruiseState == 3u || cruiseState == 4u ||
         cruiseState == 6u || cruiseState == 7u;
}

static inline bool speedOrchStockParkingPure(const SpeedOrchSignalsPure &s) {
  return s.summonActive || s.autoparkActive;
}

struct SpeedOrchDasViewPure {
  uint8_t source; // SPEED_ORCH_DAS_NONE = nothing fresh
  uint8_t apState;
  uint8_t limitKph; // 0 = unknown
};

static inline SpeedOrchDasViewPure speedOrchActiveDasPure(const SpeedOrchSignalsPure &s,
                                                          uint32_t nowMs) {
  for (uint8_t i = 0; i < 3u; ++i) {
    const SpeedOrchDasPure &d = s.das[i];
    if (!speedOrchSlotFreshPure(d.slot, nowMs, SPEED_ORCH_DAS_FRESH_MS)) continue;
    const bool limitFresh = (uint32_t)(nowMs - d.limitMs) <= SPEED_ORCH_DAS_FRESH_MS;
    return {(uint8_t)(i + 1u), d.apState, limitFresh ? d.limitKph : (uint8_t)0u};
  }
  return {SPEED_ORCH_DAS_NONE, 0xFFu, 0u};
}

static inline void speedOrchPauseZonePure(SpeedOrchRuntimePure &rt, uint8_t reason,
                                          uint32_t nowMs) {
  auto &w = rt.wheel;
  const uint8_t limitKph = speedOrchActiveDasPure(rt.sig, nowMs).limitKph;
  if (limitKph != 0u) w.zoneLimitKph = limitKph;
  w.blocked = true;
  w.blockReason = reason;
  w.pending = 0;
  w.target = 0u;
}

enum SpeedOrchWheelInputPure : uint8_t {
  SPEED_ORCH_WHEEL_IDLE = 0,
  SPEED_ORCH_WHEEL_OTHER_SWITCH = 1, // right wheel idle, another switch active
  SPEED_ORCH_WHEEL_PRESS = 2,        // does not change the set speed
  SPEED_ORCH_WHEEL_TILT = 3,
  SPEED_ORCH_WHEEL_SCROLL = 4
};

// Decoded, fully validated frame. Only the fields of its id are meaningful.
struct SpeedOrchFramePure {
  uint16_t id;
  uint8_t apState;
  uint8_t limitKph; // 0 = unknown
  uint8_t cruiseState;
  uint8_t autoparkState;
  uint16_t speedHalf;
  bool speedUnitsKph;
  uint8_t gear;
  uint8_t accelRaw;
  uint16_t vehicleSpeedRaw;
  bool brakePressed;
  bool standstill;
  uint8_t accState;
  uint8_t aebEvent;
  uint8_t wheelInput;
  int8_t wheelDir;
  uint8_t idleTail;
};

// Stateless, so callers run it outside the lock. Returns false for unrelated or bad frames,
// which must then be dropped.
static inline bool speedOrchDecodePure(bool chassisB, uint16_t id, uint8_t dlc,
                                       const uint8_t *data, SpeedOrchFramePure &f) {
  uint8_t checksumByte;
  switch (id) {
    case 0x3C2u: checksumByte = 8u; break; // carries no checksum
    case 0x399u: case 0x39Bu: case 0x155u: case 0x2B9u: checksumByte = 7u; break;
    case 0x286u: case 0x118u: case 0x257u: case 0x145u: checksumByte = 0u; break;
    default: return false;
  }
  if (id != 0x399u && chassisB != (id == 0x3C2u)) return false;
  if (!data || dlc != 8u) return false;
  if (checksumByte < 8u) {
    uint8_t sum = (uint8_t)((id & 0xFFu) + (id >> 8));
    for (uint8_t i = 0; i < 8u; ++i) {
      if (i != checksumByte) sum = (uint8_t)(sum + data[i]);
    }
    if (sum != data[checksumByte]) return false;
  }

  f = SpeedOrchFramePure{};
  f.id = id;
  switch (id) {
    case 0x39Bu:
    case 0x399u: {
      f.apState = (uint8_t)(data[0] & 0x0Fu);
      const uint8_t rawLimit = (uint8_t)(data[1] & 0x1Fu);
      f.limitKph = rawLimit == 31u ? 0u : (uint8_t)(rawLimit * 5u);
      return f.apState != 15u;
    }
    case 0x286u:
      f.cruiseState = (uint8_t)((data[1] >> 4) & 0x07u);
      f.autoparkState = (uint8_t)((data[3] >> 1) & 0x0Fu);
      f.speedHalf = (uint16_t)(((uint16_t)data[2] << 1) | (uint16_t)(data[1] >> 7));
      f.speedUnitsKph = (data[3] & 0x01u) != 0u;
      return f.cruiseState != 2u || (f.speedHalf != 0u && f.speedHalf <= 300u);
    case 0x118u:
      f.gear = (uint8_t)((data[2] >> 5) & 0x07u);
      f.accelRaw = data[4];
      return f.gear >= 1u && f.gear <= 4u && f.accelRaw != 255u;
    case 0x257u:
      // DI_vehicleSpeed: Intel bit 12, len 12, scale 0.08 km/h, offset -40 km/h (500 = 0 km/h, 0xFFF = SNA).
      // Note: bit 34 (data[4] >> 2) is DI_uiSpeedHighSpeed LSB, NOT an accelerator pedal flag.
      f.vehicleSpeedRaw = (uint16_t)(((uint16_t)(data[1] >> 4) & 0x0Fu) | ((uint16_t)data[2] << 4));
      return f.vehicleSpeedRaw != 0x0FFFu;
    case 0x145u: {
      const uint8_t brakeApply = (uint8_t)((data[3] >> 5) & 0x03u);
      f.brakePressed = brakeApply == 2u;
      return brakeApply == 1u || brakeApply == 2u;
    }
    case 0x155u:
      f.standstill = (data[5] & 0x02u) != 0u;
      return (data[5] & 0x01u) != 0u;
    case 0x2B9u:
      f.accState = (uint8_t)(data[1] >> 4);
      f.aebEvent = (uint8_t)(data[2] & 0x03u);
      return f.aebEvent != 3u;
    default: { // 0x3C2
      if ((data[0] & 0x03u) != 1u) return false;
      // Three 2-bit switches (tilt, tilt, press): 1 = off, 2 = on, 0 = SNA, 3 = fault.
      const uint8_t sw = (uint8_t)(data[1] & 0x3Fu);
      if (((sw ^ (sw >> 1)) & 0x15u) != 0x15u) return false;
      const uint8_t tick = (uint8_t)(data[3] & 0x3Fu);
      if (tick != 0u) {
        f.wheelInput = SPEED_ORCH_WHEEL_SCROLL;
        f.wheelDir = (tick & 0x20u) ? -1 : 1;
      } else if ((sw & 0x0Fu) != 0x05u) {
        f.wheelInput = SPEED_ORCH_WHEEL_TILT;
      } else if (sw != 0x15u) {
        f.wheelInput = SPEED_ORCH_WHEEL_PRESS;
      } else if (data[0] == 0x29u && data[1] == 0x55u && data[2] == 0u && data[3] == 0u &&
                 data[4] == 0u && data[5] == 0u && data[6] == 0u &&
                 (data[7] == 0x80u || data[7] == 0x40u)) {
        f.wheelInput = SPEED_ORCH_WHEEL_IDLE;
        f.idleTail = data[7];
      } else {
        f.wheelInput = SPEED_ORCH_WHEEL_OTHER_SWITCH;
      }
      return true;
    }
  }
}

static inline void speedOrchArmGuardPure(SpeedOrchWheelStatePure &w, uint32_t nowMs, int8_t dir) {
  w.guardStartMs = nowMs;
  w.guardDir = dir;
}

// Set speed moved against us without wheel input: re-stabilize, but stop fighting the car
// after a few attempts in one limit zone.
static inline void speedOrchCountCorrectionPure(SpeedOrchRuntimePure &rt, uint32_t nowMs,
                                                int8_t moveDir) {
  if (++rt.wheel.zoneCorrections > SPEED_ORCH_ZONE_MAX_CORRECTIONS) {
    speedOrchPauseZonePure(rt, SPEED_ORCH_BLOCK_DRIVER_OVERRIDE, nowMs);
  } else {
    speedOrchArmGuardPure(rt.wheel, nowMs, moveDir);
  }
}

static inline void speedOrchCruiseSpeedChangedPure(SpeedOrchRuntimePure &rt, uint32_t nowMs) {
  auto &w = rt.wheel;
  const uint16_t speed = rt.sig.digitalSpeedHalf;
  const int8_t moveDir = speed > w.observedHalf ? 1 : -1;
  const int8_t step = w.pending;
  w.pending = 0;
  w.observedHalf = speed;
  w.sinceMs = nowMs;
  if (step != 0 && (step > 0) == (moveDir > 0)) {
    ++w.feedbackMatched;
    w.zoneFailures = 0u;
    const int remaining = (int)w.target * 2 - (int)speed;
    if (w.target != 0u && remaining * moveDir <= -2) {
      speedOrchCountCorrectionPure(rt, nowMs, moveDir); // overshoot: bound any oscillation
    } else {
      speedOrchArmGuardPure(w, nowMs, moveDir); // rest of a multi-frame ramp
    }
    return;
  }
  const bool absorbed = (uint32_t)(nowMs - w.guardStartMs) < SPEED_ORCH_GUARD_MS &&
                        (w.guardDir == 0 || w.guardDir == moveDir);
  if (!absorbed) speedOrchCountCorrectionPure(rt, nowMs, moveDir);
}

static inline void speedOrchObserveWheelPure(SpeedOrchRuntimePure &rt,
                                             const SpeedOrchConfigPure &cfg,
                                             const SpeedOrchFramePure &f, uint32_t nowMs) {
  auto &s = rt.sig;
  auto &w = rt.wheel;
  ++w.rx3c2Count;
  if (f.wheelInput <= SPEED_ORCH_WHEEL_OTHER_SWITCH) {
    w.resumeWaitIdle = false;
    if (f.wheelInput == SPEED_ORCH_WHEEL_OTHER_SWITCH) return;
    w.idleTail = f.idleTail;
    w.idleValid = true;
    w.idleMs = nowMs;
    if (s.cruiseState == 2u &&
        speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS)) {
      w.seenIdleInCruise = true;
    }
    return;
  }
  w.idleValid = false;
  if (f.wheelInput == SPEED_ORCH_WHEEL_PRESS || w.resumeWaitIdle) return;
  // Only input that competes with an active rule pauses it.
  const SpeedOrchDasViewPure das = speedOrchActiveDasPure(s, nowMs);
  if (!cfg.enabled || s.cruiseState != 2u || !w.seenIdleInCruise ||
      das.apState != SPEED_ORCH_AP_ACTIVE_FSD ||
      speedOrchTargetKphPure(cfg, das.limitKph) == 0u) {
    return;
  }
  if (w.blocked && w.wheelDir != 0 && f.wheelDir == -w.wheelDir &&
      (uint32_t)(nowMs - w.wheelMs) <= SPEED_ORCH_RESUME_GESTURE_MS) {
    // dev-sp UP->DOWN or DOWN->UP gesture; ignore its trailing frames until idle returns.
    speedOrchResumePure(w);
    w.resumeWaitIdle = true;
    return;
  }
  w.wheelDir = f.wheelDir; // 0 for tilt, which never starts a gesture
  w.wheelMs = nowMs;
  speedOrchPauseZonePure(rt, SPEED_ORCH_BLOCK_MANUAL_WHEEL, nowMs);
}

// Apply a frame accepted by speedOrchDecodePure().
static inline void speedOrchObservePure(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg,
                                        bool chassisB, const SpeedOrchFramePure &f,
                                        uint32_t nowMs) {
  auto &s = rt.sig;
  auto &w = rt.wheel;
  switch (f.id) {
    case 0x39Bu:
    case 0x399u: {
      const uint8_t source = f.id == 0x39Bu ? SPEED_ORCH_DAS_PARTY_39B
                             : chassisB     ? SPEED_ORCH_DAS_CHASSIS_399
                                            : SPEED_ORCH_DAS_PARTY_399;
      SpeedOrchDasPure &d = s.das[source - 1u];
      speedOrchSlotTouchPure(d.slot, nowMs);
      d.apState = f.apState;
      // An unknown limit must not hide a real AP state change; the old limit ages out by itself.
      if (f.limitKph != 0u) {
        d.limitKph = f.limitKph;
        d.limitMs = nowMs;
      }
      break;
    }
    case 0x286u: {
      const bool cruiseEnabled = speedOrchIsCruiseEnabledStatePure(f.cruiseState);
      // After boot or CAN recovery there is no previous frame: judge by the current cruise state.
      const bool cruiseWasEnabled = s.diState.seen ? s.cruiseEnabledPrev : cruiseEnabled;
      const bool summonNow = f.autoparkState == 3u || f.autoparkState == 4u || f.autoparkState == 9u;
      if (!summonNow) s.summonActive = false;
      else if (!s.summonPrev && !cruiseWasEnabled) s.summonActive = true;
      s.summonPrev = summonNow;
      speedOrchSlotTouchPure(s.diState, nowMs);
      s.cruiseState = f.cruiseState;
      s.digitalSpeedHalf = f.speedHalf;
      s.speedUnitsKph = f.speedUnitsKph;
      s.cruiseEnabledPrev = cruiseEnabled && !speedOrchStockParkingPure(s);
      ++w.diSeq;

      if (f.cruiseState != 2u) {
        w.seenIdleInCruise = false;
        w.pending = 0;
        w.target = 0u;
        if (f.cruiseState == 0u || f.cruiseState == 1u || f.cruiseState == 5u) {
          speedOrchResumePure(w);
        }
      } else if ((w.pending != 0 || w.target != 0u) && f.speedHalf != w.observedHalf) {
        speedOrchCruiseSpeedChangedPure(rt, nowMs);
      }
      break;
    }
    case 0x118u:
      speedOrchSlotTouchPure(s.diSys, nowMs);
      s.gear = f.gear;
      s.accelPedalPosRaw = f.accelRaw;
      break;
    case 0x257u:
      speedOrchSlotTouchPure(s.diSpeed, nowMs);
      s.vehicleSpeedRaw = f.vehicleSpeedRaw;
      break;
    case 0x145u:
      speedOrchSlotTouchPure(s.espStatus, nowMs);
      s.brakePressed = f.brakePressed;
      break;
    case 0x155u:
      speedOrchSlotTouchPure(s.espB, nowMs);
      s.standstill = f.standstill;
      break;
    case 0x2B9u:
      speedOrchSlotTouchPure(s.dasCtrl, nowMs);
      s.dasAebEvent = f.aebEvent;
      s.autoparkActive = speedOrchIsAutoparkAccStatePure(f.accState);
      break;
    case 0x3C2u:
      speedOrchObserveWheelPure(rt, cfg, f, nowMs);
      break;
    default:
      break;
  }
}

// Advance timers and gates. Returns the signed km/h step that is ready to send, or 0.
// Does not arm a step, so it is safe to call without the TX barrier.
static inline int8_t speedOrchEvaluatePure(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg,
                                           bool busReady, uint32_t nowMs) {
  auto &s = rt.sig;
  auto &w = rt.wheel;

  if (w.pending != 0 && (uint32_t)(nowMs - w.sinceMs) >= SPEED_ORCH_FEEDBACK_TIMEOUT_MS) {
    // Without any 0x286 since the step we were blind; that is no evidence the car ignored it.
    if (w.diSeq != w.refDiSeq) ++w.zoneFailures;
    if (w.zoneFailures >= SPEED_ORCH_ZONE_MAX_FAILURES) {
      speedOrchPauseZonePure(rt, SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT, nowMs);
    } else {
      speedOrchHoldPure(w, nowMs, SPEED_ORCH_RETRY_MS);
    }
  }

  const SpeedOrchDasViewPure das = speedOrchActiveDasPure(s, nowMs);
  if (das.limitKph != 0u && das.limitKph != w.zoneLimitKph) {
    // A pause taken before any limit was known adopts the first known one.
    const bool newZone = w.zoneLimitKph != 0u;
    w.zoneLimitKph = das.limitKph;
    if (newZone) {
      w.zoneFailures = 0u;
      w.zoneCorrections = 0u;
      if (w.blocked) speedOrchResumePure(w);
    }
  }

#define SPEED_ORCH_GATE(reason) do { w.target = 0u; w.gateReason = (reason); return 0; } while (0)
  if (!cfg.enabled) SPEED_ORCH_GATE(SPEED_ORCH_GATE_DISABLED);
  if (!busReady) SPEED_ORCH_GATE(SPEED_ORCH_GATE_BUS_NOT_READY);
  if (w.blocked) SPEED_ORCH_GATE(SPEED_ORCH_GATE_BLOCKED);
  if (w.holdMs != 0u) {
    if ((uint32_t)(nowMs - w.holdStartMs) < w.holdMs || w.diSeq == w.refDiSeq) {
      SPEED_ORCH_GATE(SPEED_ORCH_GATE_RETRY_BACKOFF);
    }
    w.holdMs = 0u;
  }
  if (!w.idleValid || (uint32_t)(nowMs - w.idleMs) > SPEED_ORCH_IDLE_FRESH_MS) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_SWITCH_IDLE);
  }
  if (das.source == SPEED_ORCH_DAS_NONE) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_DAS);
  if (das.apState != SPEED_ORCH_AP_ACTIVE_FSD) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_FSD);
  if (das.limitKph == 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_LIMIT);
  const uint8_t targetKph = speedOrchTargetKphPure(cfg, das.limitKph);
  if (targetKph == 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_RULE);
  if (!speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS)) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_DI_STATE);
  }
  if (!s.speedUnitsKph) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NOT_KPH);
  if (s.cruiseState != 2u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_CRUISE);
  if (speedOrchStockParkingPure(s)) SPEED_ORCH_GATE(SPEED_ORCH_GATE_STOCK_PARKING);
  if (!speedOrchSlotFreshPure(s.dasCtrl, nowMs, SPEED_ORCH_FAST_FRESH_MS)) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_SIGNAL_STALE);
  }
  if (s.dasAebEvent != 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_AEB);
  if (!speedOrchSlotFreshPure(s.diSys, nowMs, SPEED_ORCH_FAST_FRESH_MS) ||
      s.gear != SPEED_ORCH_GEAR_D) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_GEAR_D);
  }
  if (s.accelPedalPosRaw >= SPEED_ORCH_PEDAL_PRESSED_RAW) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_PEDAL_PRESSED);
  }
  const bool movingConfirmed =
      speedOrchSlotFreshPure(s.espB, nowMs, SPEED_ORCH_FAST_FRESH_MS)
          ? !s.standstill
          : (speedOrchSlotFreshPure(s.diSpeed, nowMs, SPEED_ORCH_FAST_FRESH_MS) &&
             s.vehicleSpeedRaw > 500u);
  if (!speedOrchSlotFreshPure(s.espStatus, nowMs, SPEED_ORCH_FAST_FRESH_MS) ||
      s.brakePressed || !movingConfirmed) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_BRAKE_OR_STOP);
  }
#undef SPEED_ORCH_GATE

  if (w.pending != 0) {
    w.gateReason = SPEED_ORCH_GATE_PENDING_FEEDBACK;
    return 0;
  }
  if (targetKph != w.target) {
    w.target = targetKph;
    w.observedHalf = s.digitalSpeedHalf;
    w.sinceMs = nowMs;
    // The car may move its own set speed right after a limit change.
    speedOrchArmGuardPure(w, nowMs, 0);
    w.gateReason = SPEED_ORCH_GATE_STABILIZING;
    return 0;
  }
  const int delta = (int)targetKph * 2 - (int)s.digitalSpeedHalf;
  if (delta > -2 && delta < 2) {
    w.gateReason = SPEED_ORCH_GATE_AT_TARGET;
    return 0;
  }
  if ((uint32_t)(nowMs - w.sinceMs) < SPEED_ORCH_STEP_INTERVAL_MS) {
    w.gateReason = SPEED_ORCH_GATE_STABILIZING;
    return 0;
  }
  w.gateReason = SPEED_ORCH_GATE_READY;
  const int8_t magnitude = (delta >= 10 || delta <= -10) ? 5 : 1;
  return delta > 0 ? magnitude : (int8_t)-magnitude;
}

// Re-evaluate and, when ready, fill outData[8] and arm the pending step BEFORE
// twai_transmit(). Run this under the TX barrier; if the transmit fails, call
// speedOrchRollbackTxPure() with the txAttempt value seen here.
static inline bool speedOrchStepPure(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg,
                                     bool busReady, uint32_t nowMs, uint8_t outData[8]) {
  const int8_t step = speedOrchEvaluatePure(rt, cfg, busReady, nowMs);
  if (step == 0) return false;
  auto &w = rt.wheel;
  w.pending = step;
  w.sinceMs = nowMs;
  w.refDiSeq = w.diSeq;
  w.lastSentStep = step;
  ++w.txAttempt;

  // fsd-hybrid m3.3.4 encoding: +/-5 = right-switch tilt (0x59 / 0x56),
  // +/-1 = one scroll tick in byte 3 (6-bit signed).
  const uint8_t idle[8] = {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0u, w.idleTail};
  memcpy(outData, idle, sizeof(idle));
  if (step == 5) outData[1] = 0x59u;
  else if (step == -5) outData[1] = 0x56u;
  else outData[3] = (uint8_t)((uint8_t)step & 0x3Fu);
  return true;
}

// The frame was never queued. A step already ended by Resume, disable or driver input
// (or replaced by a newer one) is only counted.
static inline void speedOrchRollbackTxPure(SpeedOrchRuntimePure &rt, uint32_t attempt, bool busy,
                                           uint32_t nowMs) {
  auto &w = rt.wheel;
  ++w.txFail;
  if (w.pending == 0 || w.txAttempt != attempt) return;
  speedOrchHoldPure(w, nowMs, busy ? SPEED_ORCH_TX_BUSY_RETRY_MS : SPEED_ORCH_RETRY_MS);
}

static inline const char *speedOrchBlockReasonNamePure(uint8_t reason) {
  switch (reason) {
    case SPEED_ORCH_BLOCK_NONE: return "NONE";
    case SPEED_ORCH_BLOCK_MANUAL_WHEEL: return "MANUAL_WHEEL";
    case SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT: return "FEEDBACK_TIMEOUT";
    case SPEED_ORCH_BLOCK_DRIVER_OVERRIDE: return "DRIVER_OVERRIDE";
    default: return "UNKNOWN";
  }
}

static inline const char *speedOrchGateReasonNamePure(uint8_t reason) {
  switch (reason) {
    case SPEED_ORCH_GATE_READY: return "READY";
    case SPEED_ORCH_GATE_DISABLED: return "OFF";
    case SPEED_ORCH_GATE_BUS_NOT_READY: return "BUS_NOT_READY";
    case SPEED_ORCH_GATE_BLOCKED: return "BLOCKED";
    case SPEED_ORCH_GATE_NO_SWITCH_IDLE: return "NO_SWITCH_IDLE";
    case SPEED_ORCH_GATE_NO_DAS: return "NO_DAS";
    case SPEED_ORCH_GATE_NO_FSD: return "NO_FSD";
    case SPEED_ORCH_GATE_NO_LIMIT: return "NO_LIMIT";
    case SPEED_ORCH_GATE_NO_RULE: return "NO_RULE";
    case SPEED_ORCH_GATE_NO_DI_STATE: return "NO_DI_STATE";
    case SPEED_ORCH_GATE_NOT_KPH: return "NOT_KPH";
    case SPEED_ORCH_GATE_NO_CRUISE: return "NO_CRUISE";
    case SPEED_ORCH_GATE_STOCK_PARKING: return "STOCK_PARKING";
    case SPEED_ORCH_GATE_AEB: return "AEB";
    case SPEED_ORCH_GATE_NO_GEAR_D: return "NO_GEAR_D";
    case SPEED_ORCH_GATE_PEDAL_PRESSED: return "PEDAL_PRESSED";
    case SPEED_ORCH_GATE_BRAKE_OR_STOP: return "BRAKE_OR_STOP";
    case SPEED_ORCH_GATE_SIGNAL_STALE: return "SIGNAL_STALE";
    case SPEED_ORCH_GATE_PENDING_FEEDBACK: return "PENDING_FEEDBACK";
    case SPEED_ORCH_GATE_STABILIZING: return "STABILIZING";
    case SPEED_ORCH_GATE_AT_TARGET: return "AT_TARGET";
    case SPEED_ORCH_GATE_RETRY_BACKOFF: return "RETRY_BACKOFF";
    default: return "UNKNOWN";
  }
}
