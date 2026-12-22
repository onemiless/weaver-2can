#pragma once
#include <stdint.h>
#include <string.h>
#include "tesla_can_fields_pure.h"

// Speed orchestration (practical Party CAN A + Chassis CAN B profile):
// - Editable per-limit offset profile for fused speed limits 5..145 km/h (step 5),
//   offsets -30..+30 km/h (step 5), resulting target 5..145 km/h; INT8_MAX = unconfigured.
// - Reads Party CAN A core speed/safety streams (0x39B, 0x286, 0x118, 0x257, 0x145,
//   0x155, 0x2B9) with automatic Chassis CAN B 0x399 fallback whenever 0x39B is stale,
//   and Chassis CAN B 0x3C2 MUX 1 switch status.
// - Practical freshness windows (500..2000 ms) and checksum+QF validity tolerate
//   occasional single-frame MCP2515 SPI drops without resetting the state machine.
// - Requests +5 / -5 km/h via right-wheel tilt (0x59 / 0x56) when |delta| >= 5 km/h,
//   and +1 / -1 km/h via single right-wheel scroll tick for < 5 km/h final trim.
// - Closed-loop 0x286 feedback within 1200 ms, 500 ms stabilization and step spacing:
//   * Driver wheel / manual speed override pauses only the current speed-limit zone and
//     auto-resumes on a new fused speed limit, confirmed cruise exit (cruise_state == 1),
//     or explicit user Resume.
//   * Feedback timeout, feedback mismatch, or real TWAI TX failure stays locked until
//     confirmed cruise exit (cruise_state == 1) or explicit user Resume.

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
static constexpr uint32_t SPEED_ORCH_STEP_INTERVAL_MS = 500u;
static constexpr uint32_t SPEED_ORCH_FEEDBACK_TIMEOUT_MS = 1200u;
static constexpr uint32_t SPEED_ORCH_RESUME_GESTURE_MS = 1500u; // dev-sp UP<->DOWN gesture window
static constexpr uint32_t SPEED_ORCH_RESUME_GUARD_MS = 1200u;   // ignore gesture's own 0x286 tick

static constexpr uint8_t SPEED_ORCH_AP_ACTIVE_FSD = 6u;
static constexpr uint8_t SPEED_ORCH_GEAR_D = 4u;

enum SpeedOrchBlockReasonPure : uint8_t {
  SPEED_ORCH_BLOCK_NONE = 0,
  SPEED_ORCH_BLOCK_MANUAL_WHEEL = 1,
  SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT = 2,
  SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH = 3,
  SPEED_ORCH_BLOCK_DRIVER_OVERRIDE = 4,
  SPEED_ORCH_BLOCK_TX_FAILED = 5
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
  SPEED_ORCH_GATE_AT_TARGET = 20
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
  bool valid;
  uint8_t lastCounter;
  uint32_t lastMs;
  uint32_t rxOk;
  uint32_t rxBad;
};

// Checksum + QF validated frame acceptance. Occasional single-frame drops on MCP2515
// do not invalidate an otherwise valid, fresh stream.
static inline bool speedOrchSlotAcceptPure(SpeedOrchRxSlotPure &slot, uint16_t id,
                                           const uint8_t *data, uint8_t dlc,
                                           uint8_t checksumByte, uint8_t counter,
                                           uint8_t maxCounter, bool qfOk,
                                           uint32_t nowMs) {
  if (!data || dlc != 8u || checksumByte >= 8u) {
    ++slot.rxBad;
    return false;
  }
  uint8_t sum = (uint8_t)((id & 0xFFu) + ((id >> 8) & 0xFFu));
  for (uint8_t i = 0; i < 8u; ++i) {
    if (i != checksumByte) sum = (uint8_t)(sum + data[i]);
  }
  if (sum != data[checksumByte]) {
    ++slot.rxBad;
    return false;
  }
  if (!qfOk) {
    ++slot.rxBad;
    slot.valid = false;
    return false;
  }
  slot.seen = true;
  slot.valid = true;
  slot.lastCounter = (uint8_t)(counter & maxCounter);
  slot.lastMs = nowMs;
  ++slot.rxOk;
  return true;
}

static inline bool speedOrchSlotFreshPure(const SpeedOrchRxSlotPure &slot, uint32_t nowMs,
                                          uint32_t maxAgeMs) {
  return slot.seen && slot.valid && (uint32_t)(nowMs - slot.lastMs) <= maxAgeMs;
}

struct SpeedOrchSignalsPure {
  SpeedOrchRxSlotPure das39b;      // Party CAN A 0x39B (primary)
  SpeedOrchRxSlotPure das399;      // Chassis CAN B 0x399 (fallback 1)
  SpeedOrchRxSlotPure das399Party; // Party CAN A 0x399/8 (fallback 2, e.g. YL)
  SpeedOrchRxSlotPure diState;     // Party CAN A 0x286
  SpeedOrchRxSlotPure diSys;       // Party CAN A 0x118
  SpeedOrchRxSlotPure diSpeed;     // Party CAN A 0x257
  SpeedOrchRxSlotPure espStatus;   // Party CAN A 0x145
  SpeedOrchRxSlotPure espB;        // Party CAN A 0x155
  SpeedOrchRxSlotPure dasCtrl;     // Party CAN A 0x2B9

  uint8_t das39bApState;
  uint8_t das39bFusedLimitKph;
  uint8_t das399ApState;
  uint8_t das399FusedLimitKph;
  uint8_t das399PartyApState;
  uint8_t das399PartyFusedLimitKph;

  uint8_t cruiseState;
  uint8_t autoparkState;
  uint16_t digitalSpeedHalf;
  bool speedUnitsKph;
  bool summonActive;
  bool summonPrev;
  bool cruiseEnabledPrev;
  uint32_t diSeq;

  uint8_t gear;
  uint8_t accelPedalPosRaw;
  bool accelPedalValid;

  uint16_t vehicleSpeedRaw;
  bool vehicleSpeedValid;
  bool brakePressed;
  bool standstill;

  uint8_t dasAccState;
  uint8_t dasAebEvent;
  bool autoparkActive;
};

struct SpeedOrchWheelStatePure {
  bool idleValid;
  uint8_t idle[8];
  uint32_t idleMs;
  uint32_t rx3c2Count;

  uint32_t sinceMs;
  uint32_t sentDiSeq;
  uint8_t target;
  uint16_t observedHalf;
  int8_t pending; // signed km/h (+5, -5, +1, -1) awaiting 0x286 readback
  bool blocked;
  uint8_t blockReason;
  uint8_t pausedLimitKph; // fused limit when driver pause occurred
  int8_t wheelDir;        // last physical scroll direction (+1 up / -1 down) for UP<->DOWN resume
  uint32_t wheelMs;
  bool resumeWaitIdle;
  bool seenIdleInCruise;
  bool resumeGuardActive;
  uint32_t resumeGuardStartMs;
  uint8_t txBusyStreak;
  uint8_t gateReason;
  int8_t lastSentStep;
  uint32_t lastSentMs;
  uint32_t txAttempt;
  uint32_t txOk;
  uint32_t txFail;
  uint32_t feedbackMatched;
};

struct SpeedOrchRuntimePure {
  SpeedOrchSignalsPure sig;
  SpeedOrchWheelStatePure wheel;
};

static inline void speedOrchWheelResetPure(SpeedOrchWheelStatePure &w, bool keepCounters) {
  const uint32_t rx3c2 = w.rx3c2Count;
  const uint32_t txAttempt = w.txAttempt;
  const uint32_t txOk = w.txOk;
  const uint32_t txFail = w.txFail;
  const uint32_t matched = w.feedbackMatched;
  const int8_t lastStep = w.lastSentStep;
  const uint32_t lastMs = w.lastSentMs;
  w = SpeedOrchWheelStatePure{};
  w.gateReason = SPEED_ORCH_GATE_DISABLED;
  if (keepCounters) {
    w.rx3c2Count = rx3c2;
    w.txAttempt = txAttempt;
    w.txOk = txOk;
    w.txFail = txFail;
    w.feedbackMatched = matched;
    w.lastSentStep = lastStep;
    w.lastSentMs = lastMs;
  }
}

static inline void speedOrchRuntimeResetPure(SpeedOrchRuntimePure &rt, bool keepCounters) {
  rt.sig = SpeedOrchSignalsPure{};
  speedOrchWheelResetPure(rt.wheel, keepCounters);
}

static inline bool speedOrchResumeGuardActivePure(const SpeedOrchWheelStatePure &w, uint32_t nowMs) {
  return w.resumeGuardActive && (uint32_t)(nowMs - w.resumeGuardStartMs) < SPEED_ORCH_RESUME_GUARD_MS;
}

// Explicit user Resume (or limit-zone change / UP<->DOWN gesture / cruise exit):
// clears pause/lock while keeping the live 0x3C2 idle template and lifetime counters intact.
static inline void speedOrchResumePure(SpeedOrchWheelStatePure &w, uint32_t nowMs = 0u,
                                       bool armGuard = false, bool keepWaitIdle = false) {
  w.blocked = false;
  w.blockReason = SPEED_ORCH_BLOCK_NONE;
  w.pausedLimitKph = 0u;
  w.pending = 0;
  w.target = 0u;
  w.observedHalf = 0u;
  w.sinceMs = 0u;
  w.wheelDir = 0;
  w.txBusyStreak = 0u;
  if (!keepWaitIdle) w.resumeWaitIdle = false;
  w.resumeGuardActive = armGuard;
  w.resumeGuardStartMs = nowMs;
}

// Config update: restart stabilization without clearing any safety lock or active pending
// feedback wait (saving config must never bypass a lock or discard an in-flight step).
static inline void speedOrchWheelConfigUpdatedPure(SpeedOrchWheelStatePure &w, bool enabled) {
  if (!enabled) {
    w.target = 0u;
    w.observedHalf = 0u;
    if (w.pending == 0) w.sinceMs = 0u;
  } else {
    w.target = 0u;
    if (w.pending == 0) w.sinceMs = 0u;
  }
}

// CAN A/B/full recovery: drop stale signal evidence and idle template, keep any active
// lock, and latch FEEDBACK_TIMEOUT if a transmitted step was still awaiting 0x286 readback.
static inline void speedOrchRuntimeInvalidatePure(SpeedOrchRuntimePure &rt) {
  rt.sig = SpeedOrchSignalsPure{};
  if (rt.wheel.pending != 0) {
    rt.wheel.blocked = true;
    rt.wheel.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT;
    rt.wheel.pausedLimitKph = 0u;
    rt.wheel.pending = 0;
  }
  rt.wheel.target = 0u;
  rt.wheel.sinceMs = 0u;
  rt.wheel.idleValid = false;
  rt.wheel.seenIdleInCruise = false;
  rt.wheel.txBusyStreak = 0u;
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

enum SpeedOrchDasSourcePure : uint8_t {
  SPEED_ORCH_DAS_NONE = 0,
  SPEED_ORCH_DAS_PARTY_39B = 1,
  SPEED_ORCH_DAS_CHASSIS_399 = 2,
  SPEED_ORCH_DAS_PARTY_399 = 3
};

static inline bool speedOrchActiveDasSourcePure(const SpeedOrchSignalsPure &s, uint32_t nowMs,
                                                uint8_t &apStateOut, uint8_t &limitKphOut,
                                                uint8_t &sourceOut) {
  if (speedOrchSlotFreshPure(s.das39b, nowMs, SPEED_ORCH_DAS_FRESH_MS)) {
    apStateOut = s.das39bApState;
    limitKphOut = s.das39bFusedLimitKph;
    sourceOut = SPEED_ORCH_DAS_PARTY_39B;
    return true;
  }
  if (speedOrchSlotFreshPure(s.das399, nowMs, SPEED_ORCH_DAS_FRESH_MS)) {
    apStateOut = s.das399ApState;
    limitKphOut = s.das399FusedLimitKph;
    sourceOut = SPEED_ORCH_DAS_CHASSIS_399;
    return true;
  }
  if (speedOrchSlotFreshPure(s.das399Party, nowMs, SPEED_ORCH_DAS_FRESH_MS)) {
    apStateOut = s.das399PartyApState;
    limitKphOut = s.das399PartyFusedLimitKph;
    sourceOut = SPEED_ORCH_DAS_PARTY_399;
    return true;
  }
  apStateOut = 0xFFu;
  limitKphOut = 0u;
  sourceOut = SPEED_ORCH_DAS_NONE;
  return false;
}

static inline bool speedOrchActiveDasPure(const SpeedOrchSignalsPure &s, uint32_t nowMs,
                                          uint8_t &apStateOut, uint8_t &limitKphOut,
                                          bool &from39bOut) {
  uint8_t src = SPEED_ORCH_DAS_NONE;
  const bool ok = speedOrchActiveDasSourcePure(s, nowMs, apStateOut, limitKphOut, src);
  from39bOut = (src == SPEED_ORCH_DAS_PARTY_39B);
  return ok;
}

static inline uint8_t speedOrchCurrentLimitKphPure(const SpeedOrchSignalsPure &s, uint32_t nowMs) {
  uint8_t ap = 0xFFu, lim = 0u;
  bool from39b = false;
  return speedOrchActiveDasPure(s, nowMs, ap, lim, from39b) ? lim : 0u;
}

static inline void speedOrchSetDriverPausePure(SpeedOrchRuntimePure &rt, uint8_t reason,
                                               uint32_t nowMs) {
  auto &w = rt.wheel;
  // Never downgrade a fault lock (timeout/mismatch/TX fail) into an auto-resuming driver pause.
  if (w.blocked && !speedOrchIsDriverPausePure(w.blockReason)) return;
  w.blocked = true;
  w.blockReason = reason;
  w.pausedLimitKph = speedOrchCurrentLimitKphPure(rt.sig, nowMs);
  w.pending = 0;
  w.target = 0u;
}

// Observe a validated standard 11-bit DATA frame from Party CAN A.
static inline void speedOrchObservePartyFramePure(SpeedOrchRuntimePure &rt, uint16_t id,
                                                  uint8_t dlc, const uint8_t *data,
                                                  uint32_t nowMs, bool enabled = true) {
  if (!data || dlc != 8u) return;
  auto &s = rt.sig;
  auto &w = rt.wheel;
  switch (id) {
    case 0x39Bu: {
      const uint8_t cnt = (uint8_t)(data[6] >> 4);
      if (speedOrchSlotAcceptPure(s.das39b, id, data, dlc, 7u, cnt, 15u, true, nowMs)) {
        s.das39bApState = (uint8_t)(data[0] & 0x0Fu);
        const uint8_t rawLimit = (uint8_t)(data[1] & 0x1Fu);
        s.das39bFusedLimitKph = (rawLimit == 0u || rawLimit >= 30u)
                                    ? 0u
                                    : (uint8_t)(rawLimit * 5u);
      }
      break;
    }
    case 0x399u: {
      // 8-byte checksum-validated Party 0x399 fallback (e.g., Model YL; 3-byte 3/Y frames rejected by dlc != 8).
      const uint8_t cnt = (uint8_t)(data[6] >> 4);
      if (speedOrchSlotAcceptPure(s.das399Party, id, data, dlc, 7u, cnt, 15u, true, nowMs)) {
        s.das399PartyApState = (uint8_t)(data[0] & 0x0Fu);
        const uint8_t rawLimit = (uint8_t)(data[1] & 0x1Fu);
        s.das399PartyFusedLimitKph = (rawLimit == 0u || rawLimit >= 30u)
                                         ? 0u
                                         : (uint8_t)(rawLimit * 5u);
      }
      break;
    }
    case 0x286u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      if (speedOrchSlotAcceptPure(s.diState, id, data, dlc, 0u, cnt, 15u, true, nowMs)) {
        const uint8_t cruise = (uint8_t)((data[1] >> 4) & 0x07u);
        const uint8_t autopark = (uint8_t)((data[3] >> 1) & 0x0Fu);
        const bool summonNow = (autopark == 3u || autopark == 4u || autopark == 9u);
        if (summonNow && !s.summonPrev && !s.cruiseEnabledPrev) {
          s.summonActive = true;
        }
        if (!summonNow) {
          s.summonActive = false;
        }
        s.summonPrev = summonNow;
        s.cruiseState = cruise;
        s.autoparkState = autopark;
        s.digitalSpeedHalf = (uint16_t)(((uint16_t)data[2] << 1) | (uint16_t)(data[1] >> 7));
        s.speedUnitsKph = (data[3] & 0x01u) != 0u;
        s.cruiseEnabledPrev = speedOrchIsCruiseEnabledStatePure(cruise) && !speedOrchStockParkingPure(s);
        ++s.diSeq;

        if (cruise != 2u) {
          w.seenIdleInCruise = false;
        }
        // Confirmed exit from cruise releases any pause or fault lock (preserve live idle template).
        if (cruise == 1u) {
          speedOrchResumePure(w, nowMs, true, false);
          break;
        }
        // Check pending feedback timeout BEFORE accepting a late 0x286 frame.
        if (w.pending != 0) {
          if ((uint32_t)(nowMs - w.sinceMs) >= SPEED_ORCH_FEEDBACK_TIMEOUT_MS) {
            w.blocked = true;
            w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT;
            w.pausedLimitKph = 0u;
            w.pending = 0;
          } else if (s.digitalSpeedHalf != w.observedHalf && s.diSeq != w.sentDiSeq) {
            if ((int)s.digitalSpeedHalf - (int)w.observedHalf != 2 * (int)w.pending) {
              w.blocked = true;
              w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH;
              w.pausedLimitKph = 0u;
            } else {
              ++w.feedbackMatched;
            }
            w.pending = 0;
            w.observedHalf = s.digitalSpeedHalf;
          }
        } else if (enabled && cruise == 2u && w.target != 0u && w.observedHalf != 0u &&
                   s.digitalSpeedHalf != w.observedHalf) {
          if (speedOrchResumeGuardActivePure(w, nowMs)) {
            w.observedHalf = s.digitalSpeedHalf;
            w.sinceMs = nowMs;
          } else {
            w.resumeGuardActive = false;
            // Unexpected cruise speed change while actively tracking: pause this limit zone.
            speedOrchSetDriverPausePure(rt, SPEED_ORCH_BLOCK_DRIVER_OVERRIDE, nowMs);
            w.observedHalf = s.digitalSpeedHalf;
          }
        } else if (w.target == 0u) {
          w.observedHalf = s.digitalSpeedHalf;
        }
      }
      break;
    }
    case 0x118u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      if (speedOrchSlotAcceptPure(s.diSys, id, data, dlc, 0u, cnt, 15u, true, nowMs)) {
        s.gear = (uint8_t)((data[2] >> 5) & 0x07u);
        s.accelPedalPosRaw = data[4];
        s.accelPedalValid = (data[4] != 255u);
      }
      break;
    }
    case 0x257u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      if (speedOrchSlotAcceptPure(s.diSpeed, id, data, dlc, 0u, cnt, 15u, true, nowMs)) {
        // DI_vehicleSpeed: Intel bit 12, len 12, scale 0.08 km/h, offset -40 km/h (500 = 0 km/h, 0xFFF = SNA).
        // Note: bit 34 (data[4] >> 2) is DI_uiSpeedHighSpeed LSB, NOT an accelerator pedal flag.
        const uint16_t raw = (uint16_t)(((uint16_t)(data[1] >> 4) & 0x0Fu) | ((uint16_t)data[2] << 4));
        s.vehicleSpeedValid = (raw != 0x0FFFu);
        if (s.vehicleSpeedValid) s.vehicleSpeedRaw = raw;
      }
      break;
    }
    case 0x145u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      const uint8_t brakeApply = (uint8_t)((data[3] >> 5) & 0x03u);
      const bool qfOk = (brakeApply != 0u && brakeApply != 3u);
      if (speedOrchSlotAcceptPure(s.espStatus, id, data, dlc, 0u, cnt, 15u, qfOk, nowMs)) {
        s.brakePressed = (brakeApply == 2u);
      }
      break;
    }
    case 0x155u: {
      const uint8_t cnt = (uint8_t)(data[6] >> 4);
      const bool wheelQf = (data[5] & 0x01u) != 0u;
      if (speedOrchSlotAcceptPure(s.espB, id, data, dlc, 7u, cnt, 15u, wheelQf, nowMs)) {
        s.standstill = ((data[5] >> 1) & 0x01u) != 0u;
      }
      break;
    }
    case 0x2B9u: {
      const uint8_t cnt = (uint8_t)(data[6] >> 5);
      if (speedOrchSlotAcceptPure(s.dasCtrl, id, data, dlc, 7u, cnt, 7u, true, nowMs)) {
        s.dasAccState = (uint8_t)(data[1] >> 4);
        s.dasAebEvent = (uint8_t)(data[2] & 0x03u);
        s.autoparkActive = speedOrchIsAutoparkAccStatePure(s.dasAccState);
      }
      break;
    }
    default:
      break;
  }
}

// Observe a validated standard 11-bit DATA frame from Chassis CAN B.
// Handles 0x3C2 MUX 1 (idle template & physical override) and 0x399 fallback.
static inline void speedOrchObserveChassisFramePure(SpeedOrchRuntimePure &rt, uint16_t id,
                                                    uint8_t dlc, const uint8_t *data,
                                                    uint32_t nowMs, bool enabled = true) {
  if (!data || dlc != 8u) return;
  auto &s = rt.sig;
  auto &w = rt.wheel;
  if (id == 0x3C2u) {
    if ((data[0] & 0x03u) != 1u) return;
    ++w.rx3c2Count;
    const uint8_t rawTick = (uint8_t)(data[3] & 0x3Fu);
    const uint8_t swBits = (uint8_t)(data[1] & 0x3Fu);
    const bool cruiseActive = speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS) &&
                              s.cruiseState == 2u;
    if (rawTick == 0u && swBits == 0x15u) {
      w.resumeWaitIdle = false;
      if (data[0] != 0x29u || data[1] != 0x55u || data[2] != 0u ||
          data[3] != 0u || data[4] != 0u || data[5] != 0u || data[6] != 0u ||
          (data[7] != 0x80u && data[7] != 0x40u)) {
        // Never copy an unrelated switch action into an outgoing event.
        w.idleValid = false;
      } else {
        memcpy(w.idle, data, 8u);
        w.idleValid = true;
        w.idleMs = nowMs;
        if (cruiseActive) w.seenIdleInCruise = true;
      }
    } else if (rawTick != 0u) {
      w.idleValid = false;
      if (!enabled || s.cruiseState != 2u || !w.seenIdleInCruise) return;
      if (w.resumeWaitIdle) return; // trailing frames of the UP<->DOWN resume gesture
      const int8_t dir = (rawTick & 0x20u) ? -1 : 1;
      if (w.wheelDir != 0 && dir != w.wheelDir &&
          (uint32_t)(nowMs - w.wheelMs) <= SPEED_ORCH_RESUME_GESTURE_MS) {
        // dev-sp UP->DOWN or DOWN->UP gesture within 1.5 s resumes from driver pause.
        w.resumeWaitIdle = true;
        w.wheelDir = 0;
        if (w.blocked && speedOrchIsDriverPausePure(w.blockReason)) {
          speedOrchResumePure(w, nowMs, true, true);
        }
      } else {
        w.wheelDir = dir;
        w.wheelMs = nowMs;
        w.resumeGuardActive = false;
        speedOrchSetDriverPausePure(rt, SPEED_ORCH_BLOCK_MANUAL_WHEEL, nowMs);
      }
    } else {
      // Right wheel tilt or press (swBits != 0x15): pause current limit zone only after
      // idle has been observed in cruise (so engaging FSD via wheel press does not self-pause).
      w.idleValid = false;
      if (!enabled || s.cruiseState != 2u || !w.seenIdleInCruise) return;
      w.wheelDir = 0;
      w.resumeGuardActive = false;
      speedOrchSetDriverPausePure(rt, SPEED_ORCH_BLOCK_MANUAL_WHEEL, nowMs);
    }
  } else if (id == 0x399u) {
    const uint8_t cnt = (uint8_t)(data[6] >> 4);
    if (speedOrchSlotAcceptPure(s.das399, id, data, dlc, 7u, cnt, 15u, true, nowMs)) {
      s.das399ApState = (uint8_t)(data[0] & 0x0Fu);
      const uint8_t rawLimit = (uint8_t)(data[1] & 0x1Fu);
      s.das399FusedLimitKph = (rawLimit == 0u || rawLimit >= 30u)
                                  ? 0u
                                  : (uint8_t)(rawLimit * 5u);
    }
  }
}

// Evaluate state machine and, when ready to transmit, populate outData[8] and arm pending
// feedback tracking (pending / sinceMs / sentDiSeq) atomically BEFORE twai_transmit().
// Callers must run this under the TX barrier so no concurrent cancellation or stale gate
// can transmit; if twai_transmit() itself fails, call speedOrchRollbackTxFailPure().
static inline bool speedOrchStepPure(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg,
                                     bool busReady, uint32_t nowMs, uint8_t outData[8]) {
  auto &s = rt.sig;
  auto &w = rt.wheel;

  if (w.idleValid && (uint32_t)(nowMs - w.idleMs) > SPEED_ORCH_IDLE_FRESH_MS) {
    w.idleValid = false;
    w.target = 0u;
  }

  const uint32_t elapsed = (uint32_t)(nowMs - w.sinceMs);
  if (w.pending != 0 && elapsed >= SPEED_ORCH_FEEDBACK_TIMEOUT_MS) {
    w.blocked = true;
    w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT;
    w.pausedLimitKph = 0u;
    w.pending = 0;
  }

  uint8_t apState = 0xFFu;
  uint8_t fusedLimit = 0u;
  bool dasFrom39b = false;
  const bool dasFresh = speedOrchActiveDasPure(s, nowMs, apState, fusedLimit, dasFrom39b);

  // Smart resume: a driver pause (manual wheel / override) applies only to the speed-limit
  // zone where the driver intervened and clears automatically when the fused limit changes.
  // If paused while fusedLimit was 0, adopt the first known limit so the next change resumes.
  if (w.blocked && speedOrchIsDriverPausePure(w.blockReason) &&
      dasFresh && fusedLimit != 0u) {
    if (w.pausedLimitKph == 0u) {
      w.pausedLimitKph = fusedLimit;
    } else if (fusedLimit != w.pausedLimitKph) {
      speedOrchResumePure(w, nowMs, true, false);
    }
  }

#define SPEED_ORCH_GATE(reason) do { w.target = 0u; w.gateReason = (reason); return false; } while (0)
  if (!cfg.enabled) SPEED_ORCH_GATE(SPEED_ORCH_GATE_DISABLED);
  if (!busReady) SPEED_ORCH_GATE(SPEED_ORCH_GATE_BUS_NOT_READY);
  if (w.blocked) SPEED_ORCH_GATE(SPEED_ORCH_GATE_BLOCKED);
  if (!w.idleValid) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_SWITCH_IDLE);
  if (!dasFresh) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_DAS);
  if (apState != SPEED_ORCH_AP_ACTIVE_FSD) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_FSD);
  if (fusedLimit == 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_LIMIT);
  const uint8_t targetKph = speedOrchTargetKphPure(cfg, fusedLimit);
  if (targetKph < SPEED_ORCH_MIN_KPH || targetKph > SPEED_ORCH_MAX_KPH) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_RULE);
  }
  const bool diFresh = speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS);
  if (!diFresh) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_DI_STATE);
  if (!s.speedUnitsKph) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NOT_KPH);
  const uint16_t speed = s.digitalSpeedHalf;
  if (s.cruiseState != 2u || speed == 0u || speed > 300u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_CRUISE);
  if (speedOrchStockParkingPure(s)) SPEED_ORCH_GATE(SPEED_ORCH_GATE_STOCK_PARKING);
  if (!speedOrchSlotFreshPure(s.dasCtrl, nowMs, SPEED_ORCH_FAST_FRESH_MS)) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_SIGNAL_STALE);
  }
  if (s.dasAebEvent != 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_AEB);
  if (!speedOrchSlotFreshPure(s.diSys, nowMs, SPEED_ORCH_FAST_FRESH_MS) ||
      s.gear != SPEED_ORCH_GEAR_D) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_GEAR_D);
  }
  if (!s.accelPedalValid || s.accelPedalPosRaw != 0u) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_PEDAL_PRESSED);
  }
  const bool espBFresh = speedOrchSlotFreshPure(s.espB, nowMs, SPEED_ORCH_FAST_FRESH_MS);
  const bool diSpeedFresh = speedOrchSlotFreshPure(s.diSpeed, nowMs, SPEED_ORCH_FAST_FRESH_MS) &&
                            s.vehicleSpeedValid;
  const bool movingConfirmed = espBFresh ? !s.standstill
                                         : (diSpeedFresh && s.vehicleSpeedRaw > 500u);
  if (!speedOrchSlotFreshPure(s.espStatus, nowMs, SPEED_ORCH_FAST_FRESH_MS) ||
      s.brakePressed || !movingConfirmed) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_BRAKE_OR_STOP);
  }
#undef SPEED_ORCH_GATE

  if (w.pending != 0) {
    w.gateReason = SPEED_ORCH_GATE_PENDING_FEEDBACK;
    return false;
  }
  if (targetKph != w.target) {
    w.target = targetKph;
    w.observedHalf = speed;
    w.sinceMs = nowMs;
    // Absorb the car's own set-speed transition following a limit/target change without
    // latching DRIVER_OVERRIDE; physical 0x3C2 input still clears the guard immediately.
    w.resumeGuardActive = true;
    w.resumeGuardStartMs = nowMs;
    w.gateReason = SPEED_ORCH_GATE_STABILIZING;
    return false;
  }
  const int delta = (int)targetKph * 2 - (int)speed;
  if (delta > -2 && delta < 2) {
    w.gateReason = SPEED_ORCH_GATE_AT_TARGET;
    return false;
  }
  if (elapsed < SPEED_ORCH_STEP_INTERVAL_MS) {
    w.gateReason = SPEED_ORCH_GATE_STABILIZING;
    return false;
  }

  // Exact fsd-hybrid m3.3.4 step encoding:
  // |delta| >= 10 half-km/h (5 km/h) -> right-switch tilt (+5: 0x59, -5: 0x56).
  // Otherwise -> single 1 km/h scroll tick in byte 3 (6-bit signed).
  const bool tilt = (delta >= 10) || (delta <= -10);
  const int8_t step = (int8_t)((delta > 0 ? 1 : -1) * (tilt ? 5 : 1));
  w.pending = step;
  w.sinceMs = nowMs;
  w.sentDiSeq = s.diSeq;
  w.lastSentStep = step;
  w.lastSentMs = nowMs;
  w.gateReason = SPEED_ORCH_GATE_READY;
  ++w.txAttempt;

  if (outData) {
    memcpy(outData, w.idle, 8u);
    if (tilt) {
      outData[1] = (delta > 0) ? 0x59u : 0x56u;
    } else {
      outData[3] = (uint8_t)((uint8_t)step & 0x3Fu);
    }
  }
  return true;
}

static inline void speedOrchRecordTxOkPure(SpeedOrchRuntimePure &rt) {
  ++rt.wheel.txOk;
  rt.wheel.txBusyStreak = 0u;
}

// Transient TWAI queue full (ESP_ERR_TIMEOUT): frame was not queued. Clear pending and
// retry after the normal step interval; hard-lock TX_FAILED after 3 consecutive timeouts.
static inline void speedOrchRollbackTxBusyPure(SpeedOrchRuntimePure &rt, uint32_t nowMs) {
  auto &w = rt.wheel;
  ++w.txFail;
  w.pending = 0;
  w.sinceMs = nowMs;
  if (++w.txBusyStreak >= 3u) {
    w.blocked = true;
    w.blockReason = SPEED_ORCH_BLOCK_TX_FAILED;
    w.pausedLimitKph = 0u;
  }
}

// Called when twai_transmit() fails with a real error after speedOrchStepPure() returned true.
static inline void speedOrchRollbackTxFailPure(SpeedOrchRuntimePure &rt) {
  auto &w = rt.wheel;
  ++w.txFail;
  w.pending = 0;
  w.txBusyStreak = 0u;
  w.blocked = true;
  w.blockReason = SPEED_ORCH_BLOCK_TX_FAILED;
  w.pausedLimitKph = 0u;
}

static inline const char *speedOrchBlockReasonNamePure(uint8_t reason) {
  switch (reason) {
    case SPEED_ORCH_BLOCK_NONE: return "NONE";
    case SPEED_ORCH_BLOCK_MANUAL_WHEEL: return "MANUAL_WHEEL";
    case SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT: return "FEEDBACK_TIMEOUT";
    case SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH: return "FEEDBACK_MISMATCH";
    case SPEED_ORCH_BLOCK_DRIVER_OVERRIDE: return "DRIVER_OVERRIDE";
    case SPEED_ORCH_BLOCK_TX_FAILED: return "TX_FAILED";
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
    default: return "UNKNOWN";
  }
}
