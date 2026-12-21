#pragma once
#include <stdint.h>
#include <string.h>
#include "tesla_can_fields_pure.h"

// Speed orchestration (matching fsd-hybrid m3.3.4 speed_wheel.h):
// - Editable per-limit offset profile for fused speed limits 5..145 km/h (step 5),
//   offsets -30..+30 km/h (step 5), resulting target 5..145 km/h; INT8_MAX = unconfigured.
// - Reads Party CAN A safety & telemetry streams (0x39B, 0x286, 0x118, 0x257, 0x145,
//   0x155, 0x2B9, 0x221) with optional Chassis CAN B 0x399 / 0x2B9 fallback, and
//   Chassis CAN B 0x3C2 MUX 1 switch status.
// - Requests +5 / -5 km/h via right-wheel tilt (0x59 / 0x56) when |delta| >= 5 km/h,
//   and +1 / -1 km/h via single right-wheel scroll tick for < 5 km/h final trim.
// - Closed-loop 0x286 feedback within 1200 ms, 500 ms stabilization and step spacing;
//   driver wheel input, unexpected speed change, missing feedback, or TX failure locks
//   until a confirmed fresh 0x286 cruise_state == 1 exit.

static constexpr uint8_t SPEED_ORCH_RULE_COUNT = 29u; // 5..145 km/h in steps of 5
static constexpr int8_t SPEED_ORCH_OFFSET_UNSET = 127;
static constexpr int8_t SPEED_ORCH_OFFSET_MIN = -30;
static constexpr int8_t SPEED_ORCH_OFFSET_MAX = 30;
static constexpr uint8_t SPEED_ORCH_MIN_KPH = 5u;
static constexpr uint8_t SPEED_ORCH_MAX_KPH = 145u;

static constexpr uint32_t SPEED_ORCH_IDLE_FRESH_MS = 1500u;
static constexpr uint32_t SPEED_ORCH_DAS_FRESH_MS = 1500u;
static constexpr uint32_t SPEED_ORCH_DI_STATE_FRESH_MS = 500u;
static constexpr uint32_t SPEED_ORCH_GEAR_FRESH_MS = 100u;
static constexpr uint32_t SPEED_ORCH_FAST_FRESH_MS = 200u;
static constexpr uint32_t SPEED_ORCH_LV_FRESH_MS = 1000u;
static constexpr uint32_t SPEED_ORCH_STEP_INTERVAL_MS = 500u;
static constexpr uint32_t SPEED_ORCH_FEEDBACK_TIMEOUT_MS = 1200u;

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
  SPEED_ORCH_GATE_NO_LV_DRIVE = 12,
  SPEED_ORCH_GATE_STOCK_PARKING = 13,
  SPEED_ORCH_GATE_AEB = 14,
  SPEED_ORCH_GATE_NO_GEAR_D = 15,
  SPEED_ORCH_GATE_PEDAL_PRESSED = 16,
  SPEED_ORCH_GATE_BRAKE_OR_STOP = 17,
  SPEED_ORCH_GATE_SIGNAL_STALE = 18,
  SPEED_ORCH_GATE_PENDING_FEEDBACK = 19,
  SPEED_ORCH_GATE_STABILIZING = 20,
  SPEED_ORCH_GATE_AT_TARGET = 21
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

struct SpeedOrchRxSlotPure {
  bool seen;
  bool valid;
  uint8_t lastCounter;
  uint8_t validSamples;
  uint32_t lastMs;
  uint32_t rxOk;
  uint32_t rxBad;
};

static inline bool speedOrchSlotAcceptPure(SpeedOrchRxSlotPure &slot, uint16_t id,
                                           const uint8_t *data, uint8_t dlc,
                                           uint8_t checksumByte, uint8_t counter,
                                           uint8_t maxCounter, uint32_t maxGapMs,
                                           bool qfOk, uint32_t nowMs) {
  if (!data || dlc != 8u || checksumByte >= 8u) {
    ++slot.rxBad;
    slot.valid = false;
    slot.validSamples = 0;
    return false;
  }
  uint8_t sum = (uint8_t)((id & 0xFFu) + ((id >> 8) & 0xFFu));
  for (uint8_t i = 0; i < 8u; ++i) {
    if (i != checksumByte) sum = (uint8_t)(sum + data[i]);
  }
  if (sum != data[checksumByte] || !qfOk) {
    ++slot.rxBad;
    slot.valid = false;
    slot.validSamples = 0;
    return false;
  }
  const bool continuous = slot.seen &&
      (uint32_t)(nowMs - slot.lastMs) <= maxGapMs &&
      (((uint8_t)(slot.lastCounter + 1u)) & maxCounter) == (counter & maxCounter);
  slot.seen = true;
  slot.lastCounter = (uint8_t)(counter & maxCounter);
  slot.lastMs = nowMs;
  ++slot.rxOk;
  if (continuous) {
    if (slot.validSamples < 255u) ++slot.validSamples;
  } else {
    slot.validSamples = 1u;
  }
  slot.valid = true;
  return true;
}

static inline bool speedOrchSlotFreshPure(const SpeedOrchRxSlotPure &slot, uint32_t nowMs,
                                          uint32_t maxAgeMs, uint8_t minSamples) {
  return slot.seen && slot.valid && slot.validSamples >= minSamples &&
         (uint32_t)(nowMs - slot.lastMs) <= maxAgeMs;
}

struct SpeedOrchSignalsPure {
  SpeedOrchRxSlotPure das39b;    // Party CAN A 0x39B (primary)
  SpeedOrchRxSlotPure das399;    // Chassis CAN B 0x399 (fallback if 0x39B absent)
  SpeedOrchRxSlotPure diState;   // Party CAN A 0x286
  SpeedOrchRxSlotPure diSys;     // Party CAN A 0x118
  SpeedOrchRxSlotPure diSpeed;   // Party CAN A 0x257
  SpeedOrchRxSlotPure espStatus; // Party CAN A 0x145
  SpeedOrchRxSlotPure espB;      // Party CAN A 0x155
  SpeedOrchRxSlotPure dasCtrl;   // Party CAN A 0x2B9 (or Chassis 0x2B9 fallback)
  SpeedOrchRxSlotPure lvPower;   // Party CAN A 0x221

  uint8_t das39bApState;
  uint8_t das39bFusedLimitKph;
  uint8_t das399ApState;
  uint8_t das399FusedLimitKph;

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

  bool gasPressed;
  bool brakePressed;
  bool standstill;

  uint8_t dasAccState;
  uint8_t dasAebEvent;
  bool autoparkActive;

  bool driveActive;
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

// Observe a validated standard 11-bit DATA frame from Party CAN A.
static inline void speedOrchObservePartyFramePure(SpeedOrchRuntimePure &rt, uint16_t id,
                                                  uint8_t dlc, const uint8_t *data,
                                                  uint32_t nowMs) {
  if (!data || dlc != 8u) return;
  auto &s = rt.sig;
  switch (id) {
    case 0x39Bu: {
      const uint8_t cnt = (uint8_t)(data[6] >> 4);
      if (speedOrchSlotAcceptPure(s.das39b, id, data, dlc, 7u, cnt, 15u,
                                  SPEED_ORCH_DAS_FRESH_MS, true, nowMs)) {
        s.das39bApState = (uint8_t)(data[0] & 0x0Fu);
        const uint8_t rawLimit = (uint8_t)(data[1] & 0x1Fu);
        s.das39bFusedLimitKph = (rawLimit == 0u || rawLimit >= 30u)
                                    ? 0u
                                    : (uint8_t)(rawLimit * 5u);
      }
      break;
    }
    case 0x286u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      if (speedOrchSlotAcceptPure(s.diState, id, data, dlc, 0u, cnt, 15u,
                                  SPEED_ORCH_DI_STATE_FRESH_MS, true, nowMs)) {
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
        // Confirmed exit from cruise releases any latched driver override or feedback lock.
        if (cruise == 1u) {
          speedOrchWheelResetPure(rt.wheel, true);
        }
      }
      break;
    }
    case 0x118u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      if (speedOrchSlotAcceptPure(s.diSys, id, data, dlc, 0u, cnt, 15u,
                                  SPEED_ORCH_FAST_FRESH_MS, true, nowMs)) {
        s.gear = (uint8_t)((data[2] >> 5) & 0x07u);
        s.accelPedalPosRaw = data[4];
        s.accelPedalValid = (data[4] != 255u);
      }
      break;
    }
    case 0x257u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      if (speedOrchSlotAcceptPure(s.diSpeed, id, data, dlc, 0u, cnt, 15u,
                                  SPEED_ORCH_FAST_FRESH_MS, true, nowMs)) {
        s.gasPressed = ((data[4] >> 2) & 0x01u) != 0u;
      }
      break;
    }
    case 0x145u: {
      const uint8_t cnt = (uint8_t)(data[1] & 0x0Fu);
      const uint8_t brakeApply = (uint8_t)((data[3] >> 5) & 0x03u);
      const bool qfOk = (brakeApply != 0u && brakeApply != 3u);
      if (speedOrchSlotAcceptPure(s.espStatus, id, data, dlc, 0u, cnt, 15u,
                                  SPEED_ORCH_FAST_FRESH_MS, qfOk, nowMs)) {
        s.brakePressed = (brakeApply == 2u);
      }
      break;
    }
    case 0x155u: {
      const uint8_t cnt = (uint8_t)(data[6] >> 4);
      const bool wheelQf = (data[5] & 0x01u) != 0u;
      if (speedOrchSlotAcceptPure(s.espB, id, data, dlc, 7u, cnt, 15u,
                                  SPEED_ORCH_FAST_FRESH_MS, wheelQf, nowMs)) {
        s.standstill = ((data[5] >> 1) & 0x01u) != 0u;
      }
      break;
    }
    case 0x2B9u: {
      const uint8_t cnt = (uint8_t)(data[6] >> 5);
      if (speedOrchSlotAcceptPure(s.dasCtrl, id, data, dlc, 7u, cnt, 7u,
                                  SPEED_ORCH_FAST_FRESH_MS, true, nowMs)) {
        s.dasAccState = (uint8_t)(data[1] >> 4);
        s.dasAebEvent = (uint8_t)(data[2] & 0x03u);
        s.autoparkActive = speedOrchIsAutoparkAccStatePure(s.dasAccState);
      }
      break;
    }
    case 0x221u: {
      const uint8_t cnt = (uint8_t)(data[6] >> 4);
      if (speedOrchSlotAcceptPure(s.lvPower, id, data, dlc, 7u, cnt, 15u,
                                  SPEED_ORCH_LV_FRESH_MS, true, nowMs)) {
        s.driveActive = ((data[0] >> 5) & 0x03u) == 3u;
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
                                                    uint32_t nowMs) {
  if (!data || dlc != 8u) return;
  auto &s = rt.sig;
  auto &w = rt.wheel;
  if (id == 0x3C2u) {
    if ((data[0] & 0x03u) != 1u) return;
    ++w.rx3c2Count;
    // Exact match to fsd-hybrid speed_wheel.h:
    // Any right scroll tick, right tilt, or right press (all three 2-bit switches
    // must report OFF = 01 -> 0x15) immediately blocks until cruise exits.
    if (((data[3] & 0x3Fu) != 0u) || ((data[1] & 0x3Fu) != 0x15u)) {
      w.blocked = true;
      w.blockReason = SPEED_ORCH_BLOCK_MANUAL_WHEEL;
      w.idleValid = false;
    } else if (data[0] != 0x29u || data[1] != 0x55u || data[2] != 0u ||
               data[3] != 0u || data[4] != 0u || data[5] != 0u || data[6] != 0u ||
               (data[7] != 0x80u && data[7] != 0x40u)) {
      // Never copy an unrelated switch action into an outgoing event.
      w.idleValid = false;
    } else {
      memcpy(w.idle, data, 8u);
      w.idleValid = true;
      w.idleMs = nowMs;
    }
  } else if (id == 0x399u) {
    const uint8_t cnt = (uint8_t)(data[6] >> 4);
    if (speedOrchSlotAcceptPure(s.das399, id, data, dlc, 7u, cnt, 15u,
                                SPEED_ORCH_DAS_FRESH_MS, true, nowMs)) {
      s.das399ApState = (uint8_t)(data[0] & 0x0Fu);
      const uint8_t rawLimit = (uint8_t)(data[1] & 0x1Fu);
      s.das399FusedLimitKph = (rawLimit == 0u || rawLimit >= 30u)
                                  ? 0u
                                  : (uint8_t)(rawLimit * 5u);
    }
  }
}

static inline bool speedOrchActiveDasPure(const SpeedOrchSignalsPure &s, uint32_t nowMs,
                                          uint8_t &apStateOut, uint8_t &limitKphOut,
                                          bool &from39bOut) {
  if (speedOrchSlotFreshPure(s.das39b, nowMs, SPEED_ORCH_DAS_FRESH_MS, 2u)) {
    apStateOut = s.das39bApState;
    limitKphOut = s.das39bFusedLimitKph;
    from39bOut = true;
    return true;
  }
  if (speedOrchSlotFreshPure(s.das399, nowMs, SPEED_ORCH_DAS_FRESH_MS, 2u)) {
    apStateOut = s.das399ApState;
    limitKphOut = s.das399FusedLimitKph;
    from39bOut = false;
    return true;
  }
  apStateOut = 0xFFu;
  limitKphOut = 0u;
  from39bOut = false;
  return false;
}

// Evaluate state machine and optionally build one 8-byte 0x3C2 TX frame.
// Returns true iff a 0x3C2 frame should be transmitted now.
static inline bool speedOrchStepPure(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg,
                                     bool busReady, uint32_t nowMs, uint8_t outData[8]) {
  auto &s = rt.sig;
  auto &w = rt.wheel;

  const bool diFresh = speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS, 2u);
  if (diFresh && s.cruiseState == 1u) {
    speedOrchWheelResetPure(w, true);
    w.gateReason = cfg.enabled ? SPEED_ORCH_GATE_NO_CRUISE : SPEED_ORCH_GATE_DISABLED;
    return false;
  }

  if (w.idleValid && (uint32_t)(nowMs - w.idleMs) > SPEED_ORCH_IDLE_FRESH_MS) {
    w.idleValid = false;
    w.target = 0u;
  }

  const uint16_t speed = s.digitalSpeedHalf;
  const uint32_t elapsed = (uint32_t)(nowMs - w.sinceMs);
  if (w.pending != 0) {
    if (elapsed >= SPEED_ORCH_FEEDBACK_TIMEOUT_MS) {
      w.blocked = true;
      w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT;
      w.pending = 0;
    } else if (speed != w.observedHalf && diFresh && s.diSeq != w.sentDiSeq) {
      if ((int)speed - (int)w.observedHalf != 2 * (int)w.pending) {
        w.blocked = true;
        w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH;
      } else {
        ++w.feedbackMatched;
      }
      w.pending = 0;
      w.observedHalf = speed;
    }
  } else if (w.observedHalf != 0u && speed != w.observedHalf && diFresh) {
    w.blocked = true;
    w.blockReason = SPEED_ORCH_BLOCK_DRIVER_OVERRIDE;
  }

  if (!cfg.enabled) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_DISABLED;
    return false;
  }
  if (!busReady) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_BUS_NOT_READY;
    return false;
  }
  if (w.blocked) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_BLOCKED;
    return false;
  }
  if (!w.idleValid) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_SWITCH_IDLE;
    return false;
  }

  uint8_t apState = 0xFFu;
  uint8_t fusedLimit = 0u;
  bool dasFrom39b = false;
  if (!speedOrchActiveDasPure(s, nowMs, apState, fusedLimit, dasFrom39b)) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_DAS;
    return false;
  }
  if (apState != SPEED_ORCH_AP_ACTIVE_FSD) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_FSD;
    return false;
  }
  if (fusedLimit == 0u) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_LIMIT;
    return false;
  }
  const uint8_t targetKph = speedOrchTargetKphPure(cfg, fusedLimit);
  if (targetKph < SPEED_ORCH_MIN_KPH || targetKph > SPEED_ORCH_MAX_KPH) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_RULE;
    return false;
  }
  if (!diFresh) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_DI_STATE;
    return false;
  }
  if (!s.speedUnitsKph) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NOT_KPH;
    return false;
  }
  if (s.cruiseState != 2u || speed == 0u || speed > 300u) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_CRUISE;
    return false;
  }
  if (!speedOrchSlotFreshPure(s.lvPower, nowMs, SPEED_ORCH_LV_FRESH_MS, 1u) || !s.driveActive) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_LV_DRIVE;
    return false;
  }
  if (speedOrchStockParkingPure(s)) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_STOCK_PARKING;
    return false;
  }
  if (!speedOrchSlotFreshPure(s.dasCtrl, nowMs, SPEED_ORCH_FAST_FRESH_MS, 2u)) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_SIGNAL_STALE;
    return false;
  }
  if (s.dasAebEvent != 0u) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_AEB;
    return false;
  }
  if (!speedOrchSlotFreshPure(s.diSys, nowMs, SPEED_ORCH_GEAR_FRESH_MS, 2u) ||
      s.gear != SPEED_ORCH_GEAR_D) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_NO_GEAR_D;
    return false;
  }
  if (!s.accelPedalValid || s.accelPedalPosRaw != 0u ||
      !speedOrchSlotFreshPure(s.diSpeed, nowMs, SPEED_ORCH_FAST_FRESH_MS, 2u) ||
      s.gasPressed) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_PEDAL_PRESSED;
    return false;
  }
  if (!speedOrchSlotFreshPure(s.espStatus, nowMs, SPEED_ORCH_FAST_FRESH_MS, 2u) ||
      s.brakePressed ||
      !speedOrchSlotFreshPure(s.espB, nowMs, SPEED_ORCH_FAST_FRESH_MS, 2u) ||
      s.standstill) {
    w.target = 0u;
    w.gateReason = SPEED_ORCH_GATE_BRAKE_OR_STOP;
    return false;
  }

  if (w.pending != 0) {
    w.gateReason = SPEED_ORCH_GATE_PENDING_FEEDBACK;
    return false;
  }
  if (targetKph != w.target) {
    w.target = targetKph;
    w.observedHalf = speed;
    w.sinceMs = nowMs;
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
  w.pending = (int8_t)((delta > 0 ? 1 : -1) * (tilt ? 5 : 1));
  w.sinceMs = nowMs;
  w.sentDiSeq = s.diSeq;
  w.lastSentStep = w.pending;
  w.lastSentMs = nowMs;
  w.gateReason = SPEED_ORCH_GATE_READY;
  ++w.txAttempt;

  if (outData) {
    memcpy(outData, w.idle, 8u);
    if (tilt) {
      outData[1] = (delta > 0) ? 0x59u : 0x56u;
    } else {
      outData[3] = (uint8_t)((uint8_t)w.pending & 0x3Fu);
    }
  }
  return true;
}

static inline void speedOrchRecordTxResultPure(SpeedOrchRuntimePure &rt, bool ok) {
  auto &w = rt.wheel;
  if (ok) {
    ++w.txOk;
  } else {
    ++w.txFail;
    w.pending = 0;
    w.blocked = true;
    w.blockReason = SPEED_ORCH_BLOCK_TX_FAILED;
  }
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
    case SPEED_ORCH_GATE_NO_LV_DRIVE: return "NO_LV_DRIVE";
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
