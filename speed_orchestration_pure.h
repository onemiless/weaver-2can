#pragma once
#include <stdint.h>
#include <string.h>
#include "tesla_can_fields_pure.h"

// Speed orchestration (matching fsd-hybrid m3.3.4 speed_wheel.h):
// - Editable per-limit offset profile for fused speed limits 5..145 km/h (step 5),
//   offsets -30..+30 km/h (step 5), resulting target 5..145 km/h; INT8_MAX = unconfigured.
// - Reads Party CAN A safety & telemetry streams (0x39B, 0x286, 0x118, 0x257, 0x145,
//   0x155, 0x2B9, 0x221, 0x370, 0x488), Chassis CAN B 0x399 only while 0x39B has never
//   been seen this epoch, and Chassis CAN B 0x3C2 MUX 1 switch status.
// - Requests +5 / -5 km/h via right-wheel tilt (0x59 / 0x56) when |delta| >= 5 km/h,
//   and +1 / -1 km/h via single right-wheel scroll tick for < 5 km/h final trim.
// - Closed-loop 0x286 feedback within 1200 ms, 500 ms stabilization and step spacing;
//   driver wheel input, unexpected speed change, missing feedback, or TX failure locks
//   until a confirmed continuous, fresh 0x286 cruise_state == 1 exit. Config updates and
//   CAN recovery never clear the lock.

static constexpr uint8_t SPEED_ORCH_RULE_COUNT = 29u; // 5..145 km/h in steps of 5
static constexpr int8_t SPEED_ORCH_OFFSET_UNSET = 127;
static constexpr int8_t SPEED_ORCH_OFFSET_MIN = -30;
static constexpr int8_t SPEED_ORCH_OFFSET_MAX = 30;
static constexpr uint8_t SPEED_ORCH_MIN_KPH = 5u;
static constexpr uint8_t SPEED_ORCH_MAX_KPH = 145u;

static constexpr uint32_t SPEED_ORCH_IDLE_FRESH_MS = 1500u;
// Freshness deadlines / continuous sample minimums (fsd-hybrid core/safety_limits.h).
static constexpr uint32_t SPEED_ORCH_DAS_FRESH_MS = 1200u;      // 0x39B / 0x399
static constexpr uint8_t SPEED_ORCH_MIN_SAMPLES_DAS = 3u;
static constexpr uint32_t SPEED_ORCH_DI_STATE_FRESH_MS = 500u;  // 0x286
static constexpr uint8_t SPEED_ORCH_MIN_SAMPLES_DI_STATE = 3u;
static constexpr uint32_t SPEED_ORCH_FAST_FRESH_MS = 100u;      // 0x118 0x257 0x145 0x155 0x370 0x488
static constexpr uint8_t SPEED_ORCH_MIN_SAMPLES_FAST = 5u;
static constexpr uint32_t SPEED_ORCH_DAS_CTRL_FRESH_MS = 200u;  // 0x2B9
static constexpr uint8_t SPEED_ORCH_MIN_SAMPLES_DAS_CTRL = 5u;
static constexpr uint32_t SPEED_ORCH_LV_FRESH_MS = 1000u;       // 0x221
static constexpr uint8_t SPEED_ORCH_MIN_SAMPLES_LV = 2u;
// Any accepted Party/Chassis safety frame this recent counts as live vehicle evidence.
static constexpr uint32_t SPEED_ORCH_LIVE_EVIDENCE_MS = 2000u;
static constexpr uint32_t SPEED_ORCH_STEP_INTERVAL_MS = 500u;
static constexpr uint32_t SPEED_ORCH_FEEDBACK_TIMEOUT_MS = 1200u;

static constexpr uint8_t SPEED_ORCH_AP_ACTIVE_FSD = 6u;
static constexpr uint8_t SPEED_ORCH_GEAR_P = 1u;
static constexpr uint8_t SPEED_ORCH_GEAR_D = 4u;
static constexpr uint8_t SPEED_ORCH_EAC_FAULT = 3u;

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
  SPEED_ORCH_GATE_AT_TARGET = 21,
  SPEED_ORCH_GATE_DAS_CONFLICT = 22,
  SPEED_ORCH_GATE_STEERING = 23
};

enum SpeedOrchTxResultPure : uint8_t {
  SPEED_ORCH_TX_OK = 0,
  SPEED_ORCH_TX_FAILED = 1,      // real driver transmit error: latches TX_FAILED
  SPEED_ORCH_TX_NOT_ADMITTED = 2 // barrier contention / admission closed / hold / cancel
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
                                           bool qfOk, uint32_t nowMs,
                                           uint8_t expectedDlc = 8u) {
  if (!data || dlc != expectedDlc || checksumByte >= dlc) {
    ++slot.rxBad;
    slot.valid = false;
    slot.validSamples = 0;
    return false;
  }
  uint8_t sum = (uint8_t)((id & 0xFFu) + ((id >> 8) & 0xFFu));
  for (uint8_t i = 0; i < dlc; ++i) {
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

// Any frame (valid or corrupt) of this ID was observed this epoch.
static inline bool speedOrchSlotEverSeenPure(const SpeedOrchRxSlotPure &slot) {
  return slot.seen || slot.rxBad != 0u;
}

static inline bool speedOrchSlotRecentPure(const SpeedOrchRxSlotPure &slot, uint32_t nowMs) {
  return slot.seen && (uint32_t)(nowMs - slot.lastMs) <= SPEED_ORCH_LIVE_EVIDENCE_MS;
}

struct SpeedOrchSignalsPure {
  SpeedOrchRxSlotPure das39b;    // Party CAN A 0x39B (primary)
  SpeedOrchRxSlotPure das399;    // Chassis CAN B 0x399 (fallback only if 0x39B never seen)
  SpeedOrchRxSlotPure diState;   // Party CAN A 0x286
  SpeedOrchRxSlotPure diSys;     // Party CAN A 0x118
  SpeedOrchRxSlotPure diSpeed;   // Party CAN A 0x257
  SpeedOrchRxSlotPure espStatus; // Party CAN A 0x145
  SpeedOrchRxSlotPure espB;      // Party CAN A 0x155
  SpeedOrchRxSlotPure dasCtrl;   // Party CAN A 0x2B9
  SpeedOrchRxSlotPure lvPower;   // Party CAN A 0x221
  SpeedOrchRxSlotPure epas;      // Party CAN A 0x370 (steering_fault / EAC fault => invalid)
  SpeedOrchRxSlotPure dasSteer;  // Party CAN A 0x488 (DLC 4)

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
  int8_t pending; // signed km/h (+5, -5, +1, -1) admitted to TWAI, awaiting 0x286 readback
  int8_t inFlight; // step chosen by speedOrchStepPure, not yet admitted to TWAI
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

// Config update: restart stabilization, keep safety lock, baseline, idle template, counters.
static inline void speedOrchWheelSoftResetPure(SpeedOrchWheelStatePure &w) {
  w.pending = 0;
  w.inFlight = 0;
  w.target = 0u;
  w.sinceMs = 0u;
}

// CAN A/B/full recovery: drop all signal evidence and the idle template but keep the
// safety lock and observed 0x286 baseline (only a confirmed cruise exit clears them).
static inline void speedOrchRuntimeInvalidatePure(SpeedOrchRuntimePure &rt) {
  rt.sig = SpeedOrchSignalsPure{};
  speedOrchWheelSoftResetPure(rt.wheel);
  rt.wheel.idleValid = false;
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

// Observe a standard 11-bit DATA frame from Party CAN A. `data` must point at an
// 8-byte buffer; DLC mismatches are counted as corrupt frames for that ID.
static inline void speedOrchObservePartyFramePure(SpeedOrchRuntimePure &rt, uint16_t id,
                                                  uint8_t dlc, const uint8_t *data,
                                                  uint32_t nowMs) {
  if (!data) return;
  auto &s = rt.sig;
  auto &w = rt.wheel;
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
        // Evaluated on every validated, continuous 0x286 frame so no intermediate
        // set-speed change between service ticks can be missed.
        if (speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS,
                                   SPEED_ORCH_MIN_SAMPLES_DI_STATE)) {
          if (cruise == 1u) {
            // Confirmed exit from cruise releases any latched lock.
            speedOrchWheelResetPure(w, true);
          } else {
            const uint16_t speed = s.digitalSpeedHalf;
            if (w.pending != 0) {
              if (speed != w.observedHalf && s.diSeq != w.sentDiSeq) {
                if ((int)speed - (int)w.observedHalf != 2 * (int)w.pending) {
                  w.blocked = true;
                  w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH;
                } else {
                  ++w.feedbackMatched;
                }
                w.pending = 0;
                w.observedHalf = speed;
              }
            } else if (w.observedHalf != 0u && speed != w.observedHalf) {
              // Includes changes seen while a step is chosen but not yet admitted.
              w.blocked = true;
              w.blockReason = SPEED_ORCH_BLOCK_DRIVER_OVERRIDE;
            }
          }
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
                                  SPEED_ORCH_DAS_CTRL_FRESH_MS, true, nowMs)) {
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
    case 0x370u: {
      const uint8_t cnt = (uint8_t)(data[6] & 0x0Fu);
      const bool steeringFault = ((data[0] >> 2) & 0x01u) != 0u;
      const uint8_t eacStatus = (uint8_t)((data[6] >> 5) & 0x07u);
      (void)speedOrchSlotAcceptPure(s.epas, id, data, dlc, 7u, cnt, 15u,
                                    SPEED_ORCH_FAST_FRESH_MS,
                                    !steeringFault && eacStatus != SPEED_ORCH_EAC_FAULT, nowMs);
      break;
    }
    case 0x488u: {
      const uint8_t cnt = (uint8_t)(data[2] & 0x0Fu);
      (void)speedOrchSlotAcceptPure(s.dasSteer, id, data, dlc, 3u, cnt, 15u,
                                    SPEED_ORCH_FAST_FRESH_MS, true, nowMs, 4u);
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

// Selects the DAS status source. Returns SPEED_ORCH_GATE_READY, NO_DAS or DAS_CONFLICT.
// Chassis 0x399 is used only while Party 0x39B has never been seen (valid or corrupt) on
// this epoch; a stale/corrupt 0x39B fails closed instead of silently falling back.
static inline uint8_t speedOrchActiveDasPure(const SpeedOrchSignalsPure &s, uint32_t nowMs,
                                             uint8_t &apStateOut, uint8_t &limitKphOut,
                                             bool &from39bOut) {
  apStateOut = 0xFFu;
  limitKphOut = 0u;
  from39bOut = false;
  const bool fresh39b = speedOrchSlotFreshPure(s.das39b, nowMs, SPEED_ORCH_DAS_FRESH_MS,
                                               SPEED_ORCH_MIN_SAMPLES_DAS);
  const bool fresh399 = speedOrchSlotFreshPure(s.das399, nowMs, SPEED_ORCH_DAS_FRESH_MS,
                                               SPEED_ORCH_MIN_SAMPLES_DAS);
  if (speedOrchSlotEverSeenPure(s.das39b)) {
    if (!fresh39b) return SPEED_ORCH_GATE_NO_DAS;
    if (fresh399 && (s.das399ApState != s.das39bApState ||
                     s.das399FusedLimitKph != s.das39bFusedLimitKph)) {
      return SPEED_ORCH_GATE_DAS_CONFLICT;
    }
    apStateOut = s.das39bApState;
    limitKphOut = s.das39bFusedLimitKph;
    from39bOut = true;
    return SPEED_ORCH_GATE_READY;
  }
  if (!fresh399) return SPEED_ORCH_GATE_NO_DAS;
  apStateOut = s.das399ApState;
  limitKphOut = s.das399FusedLimitKph;
  return SPEED_ORCH_GATE_READY;
}

// fsd-hybrid core/host_gate.h fsd_host_maintenance_unlocked() parity, plus "no live
// driving evidence at all" (car asleep / harness unplugged) as the other safe case.
static inline bool speedOrchConfigChangeAllowedPure(const SpeedOrchSignalsPure &s,
                                                    uint32_t nowMs) {
  const SpeedOrchRxSlotPure *const live[] = {
    &s.das39b, &s.das399, &s.diState, &s.diSys, &s.diSpeed, &s.espStatus,
    &s.espB, &s.dasCtrl, &s.lvPower, &s.epas, &s.dasSteer
  };
  bool anyLive = false;
  for (const SpeedOrchRxSlotPure *slot : live) anyLive = anyLive || speedOrchSlotRecentPure(*slot, nowMs);
  if (!anyLive) return true;

  const bool espBFresh = speedOrchSlotFreshPure(s.espB, nowMs, SPEED_ORCH_FAST_FRESH_MS,
                                                SPEED_ORCH_MIN_SAMPLES_FAST);
  if (!espBFresh || !s.standstill) return false;
  if (speedOrchSlotFreshPure(s.lvPower, nowMs, SPEED_ORCH_LV_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_LV) &&
      !s.driveActive) {
    return true;
  }
  if (!speedOrchSlotFreshPure(s.diSys, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST) ||
      s.gear != SPEED_ORCH_GEAR_P) {
    return false;
  }
  // Cruise and AP must be positively idle.
  if (!speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS,
                              SPEED_ORCH_MIN_SAMPLES_DI_STATE) ||
      speedOrchIsCruiseEnabledStatePure(s.cruiseState)) {
    return false;
  }
  uint8_t apState = 0xFFu, limit = 0u;
  bool from39b = false;
  const uint8_t das = speedOrchActiveDasPure(s, nowMs, apState, limit, from39b);
  if (das == SPEED_ORCH_GATE_DAS_CONFLICT) return false;
  // AP states 3..6 = ACTIVE_NOMINAL..ACTIVE_FSD.
  return !(das == SPEED_ORCH_GATE_READY && apState >= 3u && apState <= SPEED_ORCH_AP_ACTIVE_FSD);
}

// Evaluate state machine and optionally build one 8-byte 0x3C2 TX frame.
// Returns true iff a 0x3C2 frame should be transmitted now; the caller must then report
// the outcome via speedOrchRecordTxResultPure(). 0x286 feedback / override is evaluated
// in speedOrchObservePartyFramePure() on every validated frame.
static inline bool speedOrchStepPure(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg,
                                     bool busReady, uint32_t nowMs, uint8_t outData[8]) {
  auto &s = rt.sig;
  auto &w = rt.wheel;

  const bool diFresh = speedOrchSlotFreshPure(s.diState, nowMs, SPEED_ORCH_DI_STATE_FRESH_MS,
                                              SPEED_ORCH_MIN_SAMPLES_DI_STATE);

  if (w.idleValid && (uint32_t)(nowMs - w.idleMs) > SPEED_ORCH_IDLE_FRESH_MS) {
    w.idleValid = false;
    w.target = 0u;
  }

  const uint16_t speed = s.digitalSpeedHalf;
  const uint32_t elapsed = (uint32_t)(nowMs - w.sinceMs);
  if (w.pending != 0 && elapsed >= SPEED_ORCH_FEEDBACK_TIMEOUT_MS) {
    w.blocked = true;
    w.blockReason = SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT;
    w.pending = 0;
  }

#define SPEED_ORCH_GATE(reason) do { w.target = 0u; w.gateReason = (reason); return false; } while (0)
  if (!cfg.enabled) SPEED_ORCH_GATE(SPEED_ORCH_GATE_DISABLED);
  if (!busReady) SPEED_ORCH_GATE(SPEED_ORCH_GATE_BUS_NOT_READY);
  if (w.blocked) SPEED_ORCH_GATE(SPEED_ORCH_GATE_BLOCKED);
  if (!w.idleValid) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_SWITCH_IDLE);

  uint8_t apState = 0xFFu;
  uint8_t fusedLimit = 0u;
  bool dasFrom39b = false;
  const uint8_t dasGate = speedOrchActiveDasPure(s, nowMs, apState, fusedLimit, dasFrom39b);
  if (dasGate != SPEED_ORCH_GATE_READY) SPEED_ORCH_GATE(dasGate);
  if (apState != SPEED_ORCH_AP_ACTIVE_FSD) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_FSD);
  if (fusedLimit == 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_LIMIT);
  const uint8_t targetKph = speedOrchTargetKphPure(cfg, fusedLimit);
  if (targetKph < SPEED_ORCH_MIN_KPH || targetKph > SPEED_ORCH_MAX_KPH) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_RULE);
  }
  if (!diFresh) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_DI_STATE);
  if (!s.speedUnitsKph) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NOT_KPH);
  if (s.cruiseState != 2u || speed == 0u || speed > 300u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_CRUISE);
  if (!speedOrchSlotFreshPure(s.lvPower, nowMs, SPEED_ORCH_LV_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_LV) ||
      !s.driveActive) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_LV_DRIVE);
  }
  if (speedOrchStockParkingPure(s)) SPEED_ORCH_GATE(SPEED_ORCH_GATE_STOCK_PARKING);
  if (!speedOrchSlotFreshPure(s.dasCtrl, nowMs, SPEED_ORCH_DAS_CTRL_FRESH_MS,
                              SPEED_ORCH_MIN_SAMPLES_DAS_CTRL)) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_SIGNAL_STALE);
  }
  if (s.dasAebEvent != 0u) SPEED_ORCH_GATE(SPEED_ORCH_GATE_AEB);
  if (!speedOrchSlotFreshPure(s.epas, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST) ||
      !speedOrchSlotFreshPure(s.dasSteer, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST)) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_STEERING);
  }
  if (!speedOrchSlotFreshPure(s.diSys, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST) ||
      s.gear != SPEED_ORCH_GEAR_D) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_NO_GEAR_D);
  }
  if (!s.accelPedalValid || s.accelPedalPosRaw != 0u ||
      !speedOrchSlotFreshPure(s.diSpeed, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST) ||
      s.gasPressed) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_PEDAL_PRESSED);
  }
  if (!speedOrchSlotFreshPure(s.espStatus, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST) ||
      s.brakePressed ||
      !speedOrchSlotFreshPure(s.espB, nowMs, SPEED_ORCH_FAST_FRESH_MS, SPEED_ORCH_MIN_SAMPLES_FAST) ||
      s.standstill) {
    SPEED_ORCH_GATE(SPEED_ORCH_GATE_BRAKE_OR_STOP);
  }
#undef SPEED_ORCH_GATE

  if (w.pending != 0 || w.inFlight != 0) {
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
  w.inFlight = (int8_t)((delta > 0 ? 1 : -1) * (tilt ? 5 : 1));
  w.gateReason = SPEED_ORCH_GATE_READY;
  ++w.txAttempt;

  if (outData) {
    memcpy(outData, w.idle, 8u);
    if (tilt) {
      outData[1] = (delta > 0) ? 0x59u : 0x56u;
    } else {
      outData[3] = (uint8_t)((uint8_t)w.inFlight & 0x3Fu);
    }
  }
  return true;
}

// Record the outcome of the frame returned by speedOrchStepPure(). Feedback tracking
// (pending / sentDiSeq / sinceMs) starts only once TWAI actually admitted the frame, so a
// 0x286 update that arrived before admission can never count as feedback. Only a real
// driver transmit error latches TX_FAILED; a not-admitted frame was never sent.
static inline void speedOrchRecordTxResultPure(SpeedOrchRuntimePure &rt, uint8_t result,
                                               uint32_t nowMs) {
  auto &w = rt.wheel;
  const int8_t step = w.inFlight;
  w.inFlight = 0;
  if (result == SPEED_ORCH_TX_OK) {
    ++w.txOk;
    w.lastSentStep = step;
    w.lastSentMs = nowMs;
    // A confirmed cruise exit between step and admission already reset the wheel.
    if (step != 0) {
      w.pending = step;
      w.sinceMs = nowMs;
      w.sentDiSeq = rt.sig.diSeq;
    }
  } else if (result == SPEED_ORCH_TX_FAILED) {
    ++w.txFail;
    w.pending = 0;
    w.blocked = true;
    w.blockReason = SPEED_ORCH_BLOCK_TX_FAILED;
  } else {
    w.pending = 0;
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
    case SPEED_ORCH_GATE_DAS_CONFLICT: return "DAS_CONFLICT";
    case SPEED_ORCH_GATE_STEERING: return "STEERING";
    default: return "UNKNOWN";
  }
}

enum SpeedOrchApplyResultPure : uint8_t {
  SPEED_ORCH_APPLY_OK = 0,
  SPEED_ORCH_APPLY_INVALID = 1,
  SPEED_ORCH_APPLY_LOCKED_DRIVING = 2,
  SPEED_ORCH_APPLY_SAVE_FAILED = 3
};
