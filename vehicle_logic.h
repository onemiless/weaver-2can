#include "tesla_can_fields_pure.h"
#include "vision_speed_control_pure.h"
#pragma once

static bool dmsApplyFinal(uint8_t *data);
static portMUX_TYPE dmsMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t dmsTxOk = 0;
static volatile uint32_t dmsTxFail = 0;
static volatile bool dmsStockValid = false;
static volatile uint8_t dmsStockBit43 = 0;
static volatile bool dmsLastTxValid = false;
// Bumped on recovery/config change so in-flight Mux1 display clones are dropped.
static volatile uint32_t mux1DisplayGeneration = 1u;

// VEHICLE FEATURE LOGIC / DMS / SUMMON / ALC / VH RECORDER
// Kept in the same translation unit to preserve proven runtime behavior.


static portMUX_TYPE visionControlMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool visionControlRequestDisabledState = false;
static volatile uint8_t visionControlBus = VISION_CONTROL_CHASSIS_PURE;
static VisionControlStockPure visionControlStock[2] = {};
static volatile uint32_t visionControlTxOk = 0u, visionControlTxFail = 0u;
static volatile uint32_t visionControlGeneration = 1u;
static bool visionControlApplyFinal(uint8_t *data, uint8_t bus);
static void visionControlRecordTx(bool changed, uint8_t bus, bool ok);
static void visionControlCacheStock(uint8_t bus, const uint8_t *raw, uint32_t epoch, uint32_t receivedMs);


// ═══════════════════════════════════════════════════════════════
// SUMMON MONITOR / VH OVERLAYS (CAN B - TWAI)
// ═══════════════════════════════════════════════════════════════

static inline uint8_t readMuxID(const uint8_t *data) {
    return data[0] & 0x07;
}

static inline bool getBit(const uint8_t *data, int bit) {
    return (data[bit / 8] >> (bit % 8)) & 0x01;
}
static inline void setBit(uint8_t *data, int bit, bool val) {
    uint8_t mask = (uint8_t)(1U << (bit % 8));
    if (val) data[bit / 8] |=  mask;
    else     data[bit / 8] &= ~mask;
}


static bool autopilotControlTransportReady() {
  return twaiReady;
}
static bool autopilotControlAdmissionOpen() {
  return twaiNonSummonAdmissionOpen();
}
// Caller holds canTxBarrierMutex. Never re-enter the barrier through a send wrapper.
static esp_err_t autopilotControlTransmitLocked(const twai_message_t *msg, uint16_t waitMs) {
  return twai_transmit(msg, pdMS_TO_TICKS(waitMs));
}

// Profile autopilot-control clones on CAN B.
// The display-only/DMS stock clones use the ordinary epoch/freshness and
// non-Summon admission rules.
static esp_err_t mux1DisplayTransmit(const twai_message_t *msg,
                                     uint32_t expectedEpoch,
                                     uint8_t requiredFreshMask,
                                     bool requireVisionChange,
                                     uint32_t receivedMs = (uint32_t)millis(),
                                     bool requireDms = false) {
  if (!msg || msg->extd || msg->rtr || msg->identifier != activeAutopilotControlId() ||
      msg->data_length_code != 8u || readMuxID(msg->data) != 1u) return ESP_ERR_INVALID_ARG;
  const uint32_t displayGeneration = __atomic_load_n(&mux1DisplayGeneration, __ATOMIC_ACQUIRE);
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE)
    return ESP_ERR_INVALID_STATE;
  twai_message_t out = *msg;
  esp_err_t err = ESP_ERR_INVALID_STATE;
  if (!canTxAdministrativeHold && autopilotControlTransportReady() &&
      vehicleProfileTopologyValid(activeVehicleProfile, activeVehicleTopology) &&
      canTxBarrierAllowsMaskedPure(canTxBarrierState, expectedEpoch, requiredFreshMask) &&
      autopilotControlAdmissionOpen()) {
    const bool displayGenerationValid = displayGeneration ==
        __atomic_load_n(&mux1DisplayGeneration, __ATOMIC_ACQUIRE);
    const bool stockFresh = (uint32_t)((uint32_t)millis() - receivedMs) <= VISION_CONTROL_FRESH_MS_PURE;
    const bool visionChanged = stockFresh && visionControlApplyFinal(out.data, VISION_CONTROL_CHASSIS_PURE);
    const bool dmsChanged = dmsApplyFinal(out.data);
    if ((!requireDms || dmsChanged) && (!requireVisionChange || (displayGenerationValid && visionChanged))) {
      err = autopilotControlTransmitLocked(&out, 0);
      canBTraceRecordTx(&out, err);

      visionControlRecordTx(visionChanged, VISION_CONTROL_CHASSIS_PURE, err == ESP_OK);
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
  return err;
}

// canTxBarrierMutex is held by the caller.
static void mux1CancelPendingLocked() {
  __atomic_add_fetch(&mux1DisplayGeneration, 1u, __ATOMIC_ACQ_REL);
}

static bool driverMonitoringControlSnapshot() {
  portENTER_CRITICAL(&driverMonitoringControlMux);
  const bool enabled = driverMonitoringDisableEnabled;
  portEXIT_CRITICAL(&driverMonitoringControlMux);
  return enabled;
}

static bool isaSuppressionControlSnapshot() {
  portENTER_CRITICAL(&isaSuppressionControlMux);
  const bool enabled = isaSuppressionEnabled;
  portEXIT_CRITICAL(&isaSuppressionControlMux);
  return enabled;
}

static void isaSuppressionControlSnapshot(bool &enabledOut,
                                          uint32_t &generationOut) {
  portENTER_CRITICAL(&isaSuppressionControlMux);
  enabledOut = isaSuppressionEnabled;
  generationOut = __atomic_load_n(
      &isaSuppressionGeneration, __ATOMIC_ACQUIRE);
  portEXIT_CRITICAL(&isaSuppressionControlMux);
}

static bool isaSuppressionControlActive() {
  bool apValid, apActive;
  nagApGateSnapshot(apValid, apActive);
  return isaSuppressionControlSnapshot() && activeProfileIsaSuppressionSupported() &&
      apValid && apActive;
}

static bool dmsControlActive() {
  bool apValid, apActive;
  nagApGateSnapshot(apValid, apActive);
  return driverMonitoringDisablePolicyActivePure(
      driverMonitoringControlSnapshot(), activeProfileDmsNagSupported(),
      apValid, apActive);
}

static inline bool dmsApplyFinal(uint8_t *data) {
  return driverMonitoringApplyOverlayPure(data, dmsControlActive());
}


static inline uint8_t readVehicleGear(const uint8_t *data) {
    return (data[2] >> 5) & 0x07;
}
static inline int gearState(uint8_t gear) {
    if (gear == TESLA_GEAR_P) return 1;
    if (gear == TESLA_GEAR_R || gear == TESLA_GEAR_N || gear == TESLA_GEAR_D) return 0;
    return -1;
}
static inline uint8_t readDASState4(const uint8_t *data) {
    return dasStatus399ReadApStatePure(data);
}
// Public Tesla DBCs map DAS_autoLaneChangeState to little-endian bit 46, len 5
// in DAS_status (0x399 / decimal 921). For an 8-byte frame this is:
//   data[5] bits 6..7 -> state bits 0..1
//   data[6] bits 0..2 -> state bits 2..4
static inline uint8_t readDASAutoLaneChangeState(const uint8_t *data) {
    return das399ReadAlcPure(data);
}


static volatile bool gateAPActive  = false;
static volatile bool gateNOAActive = false;   // raw DAS_autopilotState == ACTIVE_NAV (5)
static volatile uint8_t dasAutopilotState4 = 0xFF; // low nibble of Party-CAN 0x399 byte0
static volatile uint8_t dasBlindSpotRearLeft = 3;
static volatile uint8_t dasBlindSpotRearRight = 3;
static volatile bool dasAutopilotStateValid = false; // latched until CAN A recovery / next valid 0x399
static volatile uint32_t lastDASStatusMillis = 0;  // diagnostic age only; not a functional AP timeout
// Presentation-only cache. Hard CAN reinitialization may retain the last
// confirmed AP label briefly while every functional AP gate remains invalid.
static ApDisplayHoldPure apDisplayHold = {};

// NAG right-speed assistance. Torque mode restores the former independently
// configurable periodic pulse and can use either the four-step V8.2 waveform
// or the compact +1/-1 pair. TSL9 periodic injection is opt-in and only valid
// while Right Speed is selected. The timer-owned TSL9 input scheduler is the
// sole producer for both methods so warning, periodic, cleanup, and retries
// cannot overlap.
static constexpr uint8_t NAG_RIGHT_SCROLL_PATTERN_FOUR_STEP = 0u;
static constexpr uint8_t NAG_RIGHT_SCROLL_PATTERN_PAIR = 1u;
static constexpr uint8_t NAG_RIGHT_SCROLL_PATTERN_DEFAULT =
    NAG_RIGHT_SCROLL_PATTERN_PAIR;
static portMUX_TYPE nagRightScrollMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool nagTorqueRightScrollEnabled = false;
static volatile uint16_t nagTorqueRightScrollIntervalSeconds =
    AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE;
static volatile uint8_t nagTorqueRightScrollPattern =
    NAG_RIGHT_SCROLL_PATTERN_DEFAULT;
static volatile bool nagTsl9RightPeriodicEnabled = false;
static volatile uint16_t nagTsl9RightPeriodicIntervalSeconds =
    AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE;

static inline uint8_t nagRightScrollPatternSanitize(uint8_t pattern) {
  return pattern == NAG_RIGHT_SCROLL_PATTERN_FOUR_STEP
      ? NAG_RIGHT_SCROLL_PATTERN_FOUR_STEP
      : NAG_RIGHT_SCROLL_PATTERN_PAIR;
}

static volatile bool gateParked    = true;
static volatile bool gateSummoning = false;
static volatile bool sprSeen  = false;
static volatile bool lastAca  = false;
static volatile bool acaValid = false;
static volatile uint32_t lastAcaMillis = 0;
static volatile bool sprValid = false;
static volatile uint32_t lastSprMillis = 0;
static volatile uint8_t lastSprRaw = 0;
static volatile uint32_t last280Millis = 0;
static constexpr uint32_t PARKED_TIMEOUT_MS = 5000;
static volatile uint8_t summonGearSource = SUMMON_GEAR_NONE;
static volatile uint32_t summonGearObservedMs = 0;
// Confirmed gear is RAM-only and scoped to the current MCU boot/profile. A real
// decoded P or D/R/N updates it; source silence and local CAN recovery do not.
// This preserves remote wake compatibility without ever letting timeout turn a
// confirmed D/R/N back into PARK.
static SummonConfirmedGearLatchPure summonConfirmedGearLatch = {};
static volatile uint32_t summonConfirmedGearTransitions = 0;

// Fresh source observations remain explicit. These windows only classify
// remote Summon startup evidence for CAN-B transport priority.
static constexpr uint32_t SUMMON_GEAR_FRESH_MS = 3000;
static constexpr uint32_t SUMMON_ACA_FRESH_MS = 750;
static constexpr uint32_t SUMMON_SPR_FRESH_MS = 2500;

// Raw gear observations used by Summon diagnostics and transport priority.
// 0x118 is primary; 0x186 is profile-gated fallback.
static volatile int8_t gear118State = -1;
static volatile int8_t gear186State = -1;
static volatile uint8_t gear118Raw = TESLA_GEAR_INVALID;
static volatile uint8_t gear186Raw = TESLA_GEAR_INVALID;
static volatile uint32_t gear118Ms = 0;
static volatile uint32_t gear186Ms = 0;


static volatile uint32_t sumTxOk     = 0;
static volatile uint32_t sumTxFail   = 0;
static volatile uint32_t sumRx280    = 0;
static volatile uint32_t sumRx390    = 0;
static volatile uint32_t sumRx921    = 0;
static volatile uint32_t sumRx1016   = 0;
// ═══════════════════════════════════════════════════════════════
// CAN IDS
//   0x3F8 UI_driverAssistControl (Summon SPR), 0x3C2 VCLEFT_switchStatus
// ═══════════════════════════════════════════════════════════════

#define DRIVER_ASSIST_ID  0x3F8
#define VCLEFT_SWITCH_ID   0x3C2





// 0x238 UI_driverAssistMapData road-context telemetry (VH/Chassis CAN).
// Public Tesla DBC layout is used as a reference interpretation and is monitored
// independently from the existing ALC geometry investigation.
static portMUX_TYPE roadContextMux = portMUX_INITIALIZER_UNLOCKED;
static constexpr uint32_t ROAD_CONTEXT_FRESH_MS = 2000;
static volatile bool roadContextValid = false;
static volatile uint8_t roadContextRoadClass = 0;
static volatile bool roadContextGpsRoadMatch = false;
static volatile bool roadContextNavRouteActive = false;
static volatile bool roadContextControlledAccess = false;
static volatile bool roadContextLeftOffRamp = false;
static volatile bool roadContextRightOffRamp = false;
static volatile uint32_t roadContextLastRxMs = 0;
static volatile uint32_t roadContextRxCount = 0;
static volatile uint16_t roadContextCountryCode = 0;
static volatile uint8_t roadContextDlc = 0;
static uint8_t roadContextRaw[8] = {};


// Read-only turn / lane-change intent (LAB): 0x249 SCCM_leftStalk on Body
// CAN A and 0x24A DAS_visualDebug on Chassis CAN B. Observation only, no TX.
#define LEFTSTALK_ID      0x249
#define VISUAL_DEBUG_ID   0x24A
static constexpr uint32_t VISUAL_DEBUG_FRESH_MS = 2000;
static portMUX_TYPE turnIntentMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t visualBehaviorType = 0;
static volatile uint32_t visualDebugRxCount = 0;
static volatile uint32_t visualDebugLastMs = 0;
static volatile bool seen249 = false;
static volatile uint8_t realTurn = 0;
static volatile bool cksumSelfTest = false;
static volatile uint8_t realDlc = 0;
static uint8_t realRaw249[8] = {};

static void turnIntentObserve249(const uint8_t *data, uint8_t dlc) {
  if (!data || dlc < 3) return;
  const uint8_t safeDlc = dlc > 8 ? 8 : dlc;
  // The checksum needs all four stock bytes; a short frame cannot pass.
  const bool ckOk = dlc >= 4 && leftStalkChecksumPure(data, data[1] & 0x0F) == data[0];
  portENTER_CRITICAL(&turnIntentMux);
  realDlc = safeDlc;
  memset(realRaw249, 0, sizeof(realRaw249));
  memcpy(realRaw249, data, safeDlc);
  realTurn = data[2] & 0x0F;
  cksumSelfTest = ckOk;
  seen249 = true;
  portEXIT_CRITICAL(&turnIntentMux);
}

static void turnIntentObserve24A(const uint8_t *data, uint8_t dlc, uint32_t now) {
  if (!data || dlc < 8) return;
  portENTER_CRITICAL(&turnIntentMux);
  visualBehaviorType = (uint8_t)readBitsLE(data, 56, 2);
  visualDebugRxCount++;
  visualDebugLastMs = now;
  portEXIT_CRITICAL(&turnIntentMux);
}

static void turnIntentReset() {
  portENTER_CRITICAL(&turnIntentMux);
  visualBehaviorType = 0;
  visualDebugLastMs = 0;
  seen249 = false;
  realDlc = 0;
  cksumSelfTest = false;
  memset(realRaw249, 0, sizeof(realRaw249));
  portEXIT_CRITICAL(&turnIntentMux);
}


// Country/region settings overlay. STOCK is fail-closed. Active presets
// follow fresh 0x238/0x7FF stock frames back onto their source bus.
static portMUX_TYPE countryOverrideMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t countryOverrideMode = COUNTRY_OVERRIDE_STOCK_PURE;
static volatile uint8_t countryOverrideMapMode = MAP_REGION_STOCK_PURE;
static volatile uint32_t countryOverrideRx238 = 0;
static volatile uint32_t countryOverrideRx7ffA = 0;
static volatile uint32_t countryOverrideRx7ffB = 0;
static volatile uint32_t countryOverrideBlocked = 0;
static volatile uint32_t countryOverrideTxOk = 0;
static volatile uint32_t countryOverrideTxFail = 0;
static volatile uint32_t countryOverrideCancelGeneration = 1;
static volatile bool countryOverrideLastValid = false;
static volatile uint8_t countryOverrideLastResult = 0; // 0=NONE, 1=QUEUED, 2=FAILED
static volatile uint8_t countryOverrideLastBus = 0; // 1=CAN A, 2=CAN B
static volatile uint8_t countryOverrideLastPage = 0xFF; // 0xFF = 0x238
static volatile uint16_t countryOverrideLastId = 0;
static volatile uint32_t countryOverrideLastMs = 0;
static uint8_t countryOverrideLastRaw[8] = {};

static bool countryOverrideSetModeWithBarrier(uint8_t mode, uint8_t mapMode = 0xFFu) {
  if (!countryOverrideModeValidPure(mode) ||
      (mapMode != 0xFFu && !mapRegionModeValidPure(mapMode)) || !canTxBarrierMutex) return false;
  if (xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) != pdTRUE) return false;
  portENTER_CRITICAL(&countryOverrideMux);
  countryOverrideMode = mode;
  if (mapMode != 0xFFu) countryOverrideMapMode = mapMode;
  portEXIT_CRITICAL(&countryOverrideMux);
  __atomic_add_fetch(&countryOverrideCancelGeneration, 1u, __ATOMIC_ACQ_REL);
  xSemaphoreGive(canTxBarrierMutex);
  return true;
}

// One NVS scalar commits both selectors. A failed write never publishes either.
static bool countryOverrideApplySelection(uint8_t country, uint8_t map) {
  if (!countryOverrideModeValidPure(country) || !mapRegionModeValidPure(map) ||
      !canTxBarrierMutex) return false;
  if (xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) != pdTRUE) return false;
  Preferences p;
  if (!p.begin("countrylab", false)) { xSemaphoreGive(canTxBarrierMutex); return false; }
  const uint16_t packed = (uint16_t)country | ((uint16_t)map << 8);
  const bool saved = p.putUShort("selection", packed) == sizeof(uint16_t);
  p.end();
  if (saved) {
    portENTER_CRITICAL(&countryOverrideMux);
    countryOverrideMode = country;
    countryOverrideMapMode = map;
    portEXIT_CRITICAL(&countryOverrideMux);
    __atomic_add_fetch(&countryOverrideCancelGeneration, 1u, __ATOMIC_ACQ_REL);
  }
  xSemaphoreGive(canTxBarrierMutex);
  return saved;
}


static bool countryOverrideSetLabEnabledWithBarrier(bool enabled, bool persist) {
  if (!canTxBarrierMutex) return false;
  if (xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) != pdTRUE) return false;
  if (persist && !featureCfgPersistLab(enabled)) {
    xSemaphoreGive(canTxBarrierMutex);
    return false;
  }
  const bool changed = labMenuEnabled != enabled;
  labMenuEnabled = enabled;
  if (changed) mux1CancelPendingLocked();
  // Country settings are independent of LAB menu visibility.
  xSemaphoreGive(canTxBarrierMutex);
  return true;
}


static const char *alcStateName(uint8_t v) {
  switch (v) {
    case 0: return "DISABLED";
    case 1: return "NO LANES";
    case 2: return "SONICS INVALID";
    case 3: return "TP FOLLOW";
    case 4: return "EXITING HIGHWAY";
    case 5: return "VEHICLE SPEED";
    case 6: return "AVAILABLE LEFT";
    case 7: return "AVAILABLE RIGHT";
    case 8: return "AVAILABLE BOTH";
    case 9: return "IN PROGRESS LEFT";
    case 10: return "IN PROGRESS RIGHT";
    case 11: return "WAIT SIDE OBST LEFT";
    case 12: return "WAIT SIDE OBST RIGHT";
    case 13: return "WAIT FWD OBST LEFT";
    case 14: return "WAIT FWD OBST RIGHT";
    case 15: return "SIDE OBSTACLE LEFT";
    case 16: return "SIDE OBSTACLE RIGHT";
    case 17: return "POOR VIEW RANGE";
    case 18: return "LC HEALTH BAD";
    case 19: return "BLINKER OFF";
    case 20: return "OTHER ABORT";
    case 21: return "SOLID LANE";
    case 22: return "TTC LEFT";
    case 23: return "TTC+USS LEFT";
    case 24: return "TTC RIGHT";
    case 25: return "TTC+USS RIGHT";
    case 26: return "LANE TYPE LEFT";
    case 27: return "LANE TYPE RIGHT";
    case 28: return "WAIT HANDS ON";
    case 29: return "TIMEOUT";
    case 30: return "MISSION PLAN INVALID";
    case 31: return "SNA";
    default: return "UNKNOWN";
  }
}

// CAN B load-shedding / queue telemetry. Reserve a small amount of queue
// headroom in fresh real PARK and more once remote Summon evidence is fresh.
static constexpr uint16_t TWAI_TX_QUEUE_LEN = 16;
static constexpr uint16_t TWAI_PARK_NON_R79_QUEUE_LIMIT = 14;
static constexpr uint16_t TWAI_SUMMON_NON_R79_QUEUE_LIMIT = 6;
static constexpr uint8_t  TWAI_RX_DRAIN_BUDGET = 64;
static constexpr uint32_t TWAI_QUEUE_TELEMETRY_PERIOD_MS = 50;

static volatile uint32_t twaiTxQueueNow = 0;
static volatile uint32_t twaiTxQueueMax = 0;
static volatile uint32_t twaiRxQueueNow = 0;
static volatile uint32_t twaiRxQueueMax = 0;

static volatile uint32_t twaiNonSummonShed = 0;
static volatile uint32_t twaiParkSoftShed = 0;
static volatile uint32_t twaiReadyShed = 0;
static volatile uint32_t twaiActiveShed = 0;

// Keep the browser independent from ESP-IDF enum ordering.
static const char* twaiStateName(int state) {
  switch (state) {
    case TWAI_STATE_STOPPED:    return "STOPPED";
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default:                    return "UNKNOWN";
  }
}

static SummonRoutePure activeSummonRoute() {
  return summonRoutePure(activeVehicleProfile, activeVehicleTopology);
}

// stateMux must already be held when calling this helper. 0x118 is primary;
// 0x186 is a profile-gated fallback only after 0x118 becomes invalid/stale.
static SummonGearDecisionPure summonFreshGearDecisionLocked(uint32_t now) {
  const SummonRoutePure route = activeSummonRoute();
  const SummonGearObservationPure gear118 = {
      gear118State, gear118Ms, gear118State >= 0};
  const SummonGearObservationPure gear186 = {
      gear186State, gear186Ms, gear186State >= 0};
  return summonFreshGearPure(now, gear118, gear186,
                             route.valid && route.allow186Fallback,
                             SUMMON_GEAR_FRESH_MS);
}


// stateMux must already be held. A fresh decoded 0x118 is primary; Standard
// 3/Y may use its validated 0x186 fallback only when 0x118 is stale.
static bool summonFreshGearRawLocked(uint32_t now, uint8_t &rawOut) {
  const SummonGearDecisionPure gear = summonFreshGearDecisionLocked(now);
  if (!gear.valid) return false;
  if (gear.source == SUMMON_GEAR_118) rawOut = gear118Raw;
  else if (gear.source == SUMMON_GEAR_186) rawOut = gear186Raw;
  else return false;
  return rawOut == TESLA_GEAR_P || rawOut == TESLA_GEAR_R ||
         rawOut == TESLA_GEAR_N || rawOut == TESLA_GEAR_D;
}

// Fresh one-sided ACA/SPR evidence of a remote Summon startup. It is not a
// confirmed Summon session and therefore never labels the dashboard SUMMON.
static bool summonRemoteStartupEvidenceLocked(uint32_t now) {
  const bool acaEvidence = acaValid && lastAca && lastAcaMillis != 0 &&
      summonAgeFreshPure(now, lastAcaMillis, SUMMON_ACA_FRESH_MS);
  const bool sprEvidence = sprValid && lastSprRaw != 0 && lastSprMillis != 0 &&
      summonAgeFreshPure(now, lastSprMillis, SUMMON_SPR_FRESH_MS);
  return acaEvidence || sprEvidence;
}

// stateMux must already be held. Priority never uses the v2.6 compatibility
// gateParked fallback; PARK_STANDBY requires a fresh decoded real gear source.
static uint8_t summonPriorityStateLocked(uint32_t now) {
  uint8_t gearRaw = TESLA_GEAR_INVALID;
  const bool gearValid = summonFreshGearRawLocked(now, gearRaw);
  return summonTxPriorityStatePure(
      gearValid, gearRaw, summonRemoteStartupEvidenceLocked(now), gateSummoning);
}

static uint8_t summonPriorityStateSnapshot(uint32_t now) {
  uint8_t state;
  portENTER_CRITICAL(&stateMux);
  state = summonPriorityStateLocked(now);
  portEXIT_CRITICAL(&stateMux);
  return state;
}

static const char* summonPriorityStateName(uint8_t state) {
  switch (state) {
    case SUMMON_PRIORITY_PARK_STANDBY: return "PARK_STANDBY";
    case SUMMON_PRIORITY_READY: return "SUMMON_READY";
    case SUMMON_PRIORITY_ACTIVE: return "SUMMON_ACTIVE";
    default: return "NORMAL";
  }
}


// Recompute the live Summon monitor state. CAN-B transport priority is derived
// separately from fresh real gear plus ACA/SPR evidence; the V2.6 compatibility
// PARK fallback is monitor/gate-only. stateMux must already be held.
static void refreshSummonDerivedStateLocked(uint32_t now) {
  SummonV26CompatStatePure compat = {
      gateParked, gateSummoning, lastAca, sprSeen, last280Millis};
  summonV26CompatTickPure(compat, now, PARKED_TIMEOUT_MS);
  gateParked = compat.parked;
  gateSummoning = compat.summoning;
  lastAca = compat.acaActive;
  sprSeen = compat.sprSeen;
  last280Millis = compat.last118Ms;

  const SummonGearDecisionPure gear = summonFreshGearDecisionLocked(now);
  summonGearSource = gear.valid ? gear.source : SUMMON_GEAR_NONE;
  summonGearObservedMs = gear.valid ? gear.observedMs : 0;
  if (summonGearLatchApplyDecisionPure(summonConfirmedGearLatch, gear))
    summonConfirmedGearTransitions++;
}


static void refreshSummonState() {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&stateMux);
  refreshSummonDerivedStateLocked(now);
  portEXIT_CRITICAL(&stateMux);
}


static bool twaiReadQueueStatus(twai_status_info_t *out = nullptr) {
  twai_status_info_t st = {};
  if (twai_get_status_info(&st) != ESP_OK) return false;
  twaiTxQueueNow = st.msgs_to_tx;
  twaiRxQueueNow = st.msgs_to_rx;
  if (st.msgs_to_tx > twaiTxQueueMax) twaiTxQueueMax = st.msgs_to_tx;
  if (st.msgs_to_rx > twaiRxQueueMax) twaiRxQueueMax = st.msgs_to_rx;
  if (out) *out = st;
  return true;
}

// Feature CAN-B traffic is admitted by explicit transport priority. NORMAL is
// unchanged. Fresh real PARK softly reserves two of the 16 TWAI queue slots.
// READY and ACTIVE keep the stronger historical six-frame ceiling so the car's
// own traffic keeps headroom before and throughout remote motion.
static bool twaiNonSummonAdmissionOpen() {
  const uint8_t priority = summonPriorityStateSnapshot((uint32_t)millis());
  if (priority == SUMMON_PRIORITY_NORMAL) return true;

  twai_status_info_t st = {};
  if (!twaiReadQueueStatus(&st)) return false;
  if (summonPriorityNonR79AdmissionPure(
          priority, st.msgs_to_tx, TWAI_PARK_NON_R79_QUEUE_LIMIT,
          TWAI_SUMMON_NON_R79_QUEUE_LIMIT))
    return true;

  twaiNonSummonShed++;
  if (priority == SUMMON_PRIORITY_PARK_STANDBY) twaiParkSoftShed++;
  else if (priority == SUMMON_PRIORITY_READY) twaiReadyShed++;
  else if (priority == SUMMON_PRIORITY_ACTIVE) twaiActiveShed++;
  return false;
}


static inline uint32_t readBitsLE(const uint8_t *data, int startBit, int len) {
  uint32_t val = 0;
  for (int i = 0; i < len; i++) {
    int totalBit = startBit + i;
    int byteIdx = totalBit / 8;
    int bitIdx = totalBit % 8;
    if ((data[byteIdx] >> bitIdx) & 0x01) val |= (1UL << i);
  }
  return val;
}

static inline void writeBitsLE(uint8_t *data, int startBit, int len, uint32_t value) {
  for (int i = 0; i < len; i++) {
    setBit(data, startBit + i, ((value >> i) & 0x01U) != 0);
  }
}


// TSL9 input assistance is timer-owned like v8.2. Accepted stock MUX1 frames
// update a short-lived template only; generated +1,0,-1,0 steps are serviced
// independently at 100 ms cadence. This prevents stock RX cadence from
// stretching the sequence and removes all ordinary/background scrolling.
static portMUX_TYPE tsl9InputMux = portMUX_INITIALIZER_UNLOCKED;
static Tsl9InputSchedulerPure tsl9InputScheduler = {};
static struct can_frame tsl9InputCanATemplate = {};
static twai_message_t tsl9InputCanBTemplate = {};
static volatile bool tsl9InputCanATemplateValid = false;
static volatile bool tsl9InputCanBTemplateValid = false;
static volatile uint32_t tsl9InputCanATemplateMs = 0;
static volatile uint32_t tsl9InputCanBTemplateMs = 0;
static volatile uint32_t tsl9InputMux1Rx = 0;
static volatile uint32_t tsl9InputTxOk = 0;
static volatile uint32_t tsl9InputTxFail = 0;
static uint32_t tsl9InputPartialTxFail = 0; // guarded by tsl9InputMux
static volatile uint32_t tsl9InputCleanupTx = 0;
static void tsl9InputHardResetAfterQuiesce(bool resetCounters) {
  portENTER_CRITICAL(&tsl9InputMux);
  tsl9InputScheduler = {};
  tsl9InputCanATemplate = {};
  tsl9InputCanBTemplate = {};
  tsl9InputCanATemplateValid = false;
  tsl9InputCanBTemplateValid = false;
  tsl9InputCanATemplateMs = 0;
  tsl9InputCanBTemplateMs = 0;
  if (resetCounters) {
    tsl9InputMux1Rx = 0;
    tsl9InputTxOk = 0;
    tsl9InputTxFail = 0;
    tsl9InputPartialTxFail = 0;
    tsl9InputCleanupTx = 0;
  }
  portEXIT_CRITICAL(&tsl9InputMux);
}

static void tsl9InputRequestCancel(Tsl9InputFailurePure reason,
                                   bool invalidateTemplates) {
  portENTER_CRITICAL(&tsl9InputMux);
  (void)tsl9InputScheduler.forceCancel(reason, (uint32_t)millis());
  if (invalidateTemplates) {
    tsl9InputCanATemplateValid = false;
    tsl9InputCanBTemplateValid = false;
    tsl9InputCanATemplateMs = 0u;
    tsl9InputCanBTemplateMs = 0u;
  }
  portEXIT_CRITICAL(&tsl9InputMux);
}

static void tsl9InputResetCounters() {
  portENTER_CRITICAL(&tsl9InputMux);
  tsl9InputScheduler.resetCounters();
  tsl9InputMux1Rx = 0u;
  tsl9InputTxOk = 0u;
  tsl9InputTxFail = 0u;
  tsl9InputPartialTxFail = 0u;
  tsl9InputCleanupTx = 0u;
  portEXIT_CRITICAL(&tsl9InputMux);
}

template <typename Frame>
static void tsl9InputObserveRoute(const Frame &incoming, Frame &cached,
                                  volatile bool &valid, volatile uint32_t &lastMs) {
  const uint32_t now = (uint32_t)millis();
  const int8_t left = tsl9InputDecodeSignedSixBitPure(incoming.data[2]);
  const int8_t right = tsl9InputDecodeSignedSixBitPure(incoming.data[3]);
  portENTER_CRITICAL(&tsl9InputMux);
  cached = incoming;
  valid = true;
  lastMs = now;
  tsl9InputMux1Rx++;
  tsl9InputScheduler.observeManualTicks(left, right, now);
  portEXIT_CRITICAL(&tsl9InputMux);
}

static void tsl9InputObserveCanA(const struct can_frame &incoming) {
  if (!activeProfileTsl9InputOnBodyCanA() || incoming.can_dlc < 8 ||
      tsl9InputMuxPure(incoming.data) != TSL9_INPUT_MUX1_PURE) return;
  tsl9InputObserveRoute(incoming, tsl9InputCanATemplate,
      tsl9InputCanATemplateValid, tsl9InputCanATemplateMs);
}

static void tsl9InputObserveCanB(const twai_message_t &incoming) {
  if (activeProfileTsl9InputOnBodyCanA() ||
      !activeProfileTsl9InputSupported() || incoming.data_length_code < 8 ||
      tsl9InputMuxPure(incoming.data) != TSL9_INPUT_MUX1_PURE) return;
  tsl9InputObserveRoute(incoming, tsl9InputCanBTemplate,
      tsl9InputCanBTemplateValid, tsl9InputCanBTemplateMs);
}

static Tsl9InputInputsPure tsl9InputInputsSnapshot(uint32_t now,
                                                   bool onBodyCanA) {
  Tsl9InputInputsPure in = {};
  bool apActive;
  portENTER_CRITICAL(&stateMux);
  apActive = dasStateApActivePure(dasAutopilotStateValid, dasAutopilotState4);
  portEXIT_CRITICAL(&stateMux);
  bool scrollWarningActive;
  bool visualWarningActive;
  portENTER_CRITICAL(&nagCtxMux);
  scrollWarningActive = nagCtx.scrollWarningActive;
  visualWarningActive = nagCtx.visualWarningActive;
  portEXIT_CRITICAL(&nagCtxMux);
  bool nagEnabled;
  uint8_t method;
  uint8_t tsl9Mode;
  portENTER_CRITICAL(&nagCfgMux);
  nagEnabled = nagCfg.enabled;
  method = nagMethodSanitizePure(nagCfg.method);
  tsl9Mode = tsl9InputModeSanitizePure(nagCfg.tsl9InputMode);
  portEXIT_CRITICAL(&nagCfgMux);

  bool torqueRightEnabled;
  bool tsl9RightPeriodicEnabled;
  uint16_t torqueInterval;
  uint16_t tsl9Interval;
  uint8_t torquePattern;
  portENTER_CRITICAL(&nagRightScrollMux);
  torqueRightEnabled = nagTorqueRightScrollEnabled;
  torqueInterval = nagTorqueRightScrollIntervalSeconds;
  torquePattern = nagRightScrollPatternSanitize(nagTorqueRightScrollPattern);
  tsl9RightPeriodicEnabled = nagTsl9RightPeriodicEnabled;
  tsl9Interval = nagTsl9RightPeriodicIntervalSeconds;
  portEXIT_CRITICAL(&nagRightScrollMux);

  const bool torqueSelected = nagEnabled &&
      method == NAG_METHOD_TORQUE_PURE && torqueRightEnabled;
  const bool tsl9Selected = nagEnabled && method == NAG_METHOD_TSL9_PURE;
  const bool routeMatches = activeProfileTsl9InputSupported() &&
      activeProfileTsl9InputOnBodyCanA() == onBodyCanA;
  in.nowMs = now;
  in.enabled = routeMatches && (torqueSelected || tsl9Selected) && apActive;
  in.warningActive = in.enabled && (torqueSelected
      ? visualWarningActive : scrollWarningActive);
  in.txAllowed = !canTxAdministrativeHold &&
      (onBodyCanA ? mcpReady : twaiReady);
  in.mode = torqueSelected ? TSL9_INPUT_MODE_RIGHT_SPEED_PURE : tsl9Mode;
  in.randomValue = 0u;
  in.periodicIntervalSeconds = torqueSelected
      ? torqueInterval
      : (tsl9Selected && tsl9Mode == TSL9_INPUT_MODE_RIGHT_SPEED_PURE &&
                 tsl9RightPeriodicEnabled
             ? tsl9Interval : 0u);
  in.sequencePattern = torqueSelected
      ? (torquePattern == NAG_RIGHT_SCROLL_PATTERN_PAIR
             ? TSL9_INPUT_PATTERN_PAIR_PURE
             : TSL9_INPUT_PATTERN_FOUR_STEP_PURE)
      : TSL9_INPUT_PATTERN_FOUR_STEP_PURE;
  in.warningEdgeOnly = torqueSelected;
  return in;
}

static bool tsl9InputSendCanA(const struct can_frame &stock,
                              const Tsl9InputCommandPure &command) {
  struct can_frame out = stock;
  tsl9InputApplyCommandPure(command, out.data);
  const uint32_t txEpoch = canTxEpochSnapshot();
  MCP2515::ERROR err = MCP2515::ERROR_FAIL;
  const bool attempted = canTxMcpSendValidated(&out, txEpoch, nullptr, nullptr, err);
  return attempted && err == MCP2515::ERROR_OK;
}

static bool tsl9InputSendCanB(const twai_message_t &stock,
                              const Tsl9InputCommandPure &command) {
  twai_message_t out = stock;
  tsl9InputApplyCommandPure(command, out.data);
  const uint32_t txEpoch = canTxEpochSnapshot();
  const esp_err_t err = canTxTwaiTransmitValidated(
      &out, txEpoch, CAN_TX_FRESH_VH, nullptr, nullptr);
  researchCaptureObserveTxVh((uint16_t)out.identifier, out.data_length_code,
                             out.data, err == ESP_OK);
  return err == ESP_OK;
}

template <typename Frame>
static void tsl9InputServiceRoute(bool onBodyCanA, const Frame &cached,
    const volatile bool &templateValid, const volatile uint32_t &templateMs,
    bool (*send)(const Frame &, const Tsl9InputCommandPure &)) {
  const uint32_t now = (uint32_t)millis();
  Tsl9InputInputsPure in = tsl9InputInputsSnapshot(now, onBodyCanA);
  Tsl9InputCommandPure command = {};
  Frame stock = {};
  bool haveTemplate = false;
  portENTER_CRITICAL(&tsl9InputMux);
  haveTemplate = templateValid;
  in.templateFresh = haveTemplate &&
      (uint32_t)(now - templateMs) <=
          tsl9InputTemplateMaxAgeMsPure(in.mode);
  command = tsl9InputScheduler.service(in);
  if (haveTemplate) stock = cached;
  portEXIT_CRITICAL(&tsl9InputMux);
  if (command.kind == TSL9_INPUT_COMMAND_NONE_PURE) return;
  const bool ok = haveTemplate && in.templateFresh &&
      send(stock, command);
  Tsl9InputCommandPure cleanup = {};
  const uint32_t randomValue = command.kind == TSL9_INPUT_COMMAND_STEP_PURE
      ? esp_random() : 0u;
  portENTER_CRITICAL(&tsl9InputMux);
  if (ok) tsl9InputTxOk++; else tsl9InputTxFail++;
  if (command.kind == TSL9_INPUT_COMMAND_CENTER_PURE) tsl9InputCleanupTx++;
  cleanup = tsl9InputScheduler.onCommandResult(
      command, ok, (uint32_t)millis(), randomValue);
  portEXIT_CRITICAL(&tsl9InputMux);
  if (cleanup.kind != TSL9_INPUT_COMMAND_NONE_PURE) {
    const bool cleanupOk = haveTemplate && in.templateFresh &&
        send(stock, cleanup);
    portENTER_CRITICAL(&tsl9InputMux);
    if (cleanupOk) tsl9InputTxOk++; else tsl9InputTxFail++;
    tsl9InputCleanupTx++;
    (void)tsl9InputScheduler.onCommandResult(
        cleanup, cleanupOk, (uint32_t)millis(), 0u);
    portEXIT_CRITICAL(&tsl9InputMux);
  }
}

static void tsl9InputServiceCanA() {
  if (!activeProfileTsl9InputOnBodyCanA()) return;
  tsl9InputServiceRoute(true, tsl9InputCanATemplate, tsl9InputCanATemplateValid,
      tsl9InputCanATemplateMs, tsl9InputSendCanA);
}

static void tsl9InputServiceCanB() {
  if (activeProfileTsl9InputOnBodyCanA() ||
      !activeProfileTsl9InputSupported()) return;
  tsl9InputServiceRoute(false, tsl9InputCanBTemplate, tsl9InputCanBTemplateValid,
      tsl9InputCanBTemplateMs, tsl9InputSendCanB);
}

static bool tsl9InputQuiesceForConfig() {
  // Web/config code only requests quiesce. The route-owning CAN task remains
  // the sole scheduler/TX executor, so an already-issued command keeps the
  // scheduler active/cleanup-pending until that same task reports its result.
  portENTER_CRITICAL(&tsl9InputMux);
  (void)tsl9InputScheduler.requestConfigQuiesce(
      TSL9_INPUT_FAILURE_MODE_CHANGED_PURE, (uint32_t)millis());
  const bool complete = tsl9InputScheduler.configQuiesceComplete();
  portEXIT_CRITICAL(&tsl9InputMux);
  return complete;
}


static void nagApGateSnapshot(bool &validOut, bool &activeOut) {
    portENTER_CRITICAL(&stateMux);
    validOut = dasAutopilotStateValid;
    activeOut = gateAPActive;
    portEXIT_CRITICAL(&stateMux);
}

// NAG transport gate: inject only while the active topology has a valid
// latched DAS state saying AP is active.
// Standard Party+Chassis sources it from Chassis CAN B. No AP age timeout is used.
static bool nagApInjectionGateOpen() {
    bool ap, valid;
    portENTER_CRITICAL(&stateMux);
    ap = gateAPActive;
    valid = dasAutopilotStateValid;
    portEXIT_CRITICAL(&stateMux);
    return valid && ap;
}


static void handle280(const uint8_t *data) {
    if (!data) return;
    sumRx280++;
    const uint32_t now = (uint32_t)millis();
    // DI_gear uses bits 21..23 and an ACA flag in byte 6.
    const uint8_t gear = readVehicleGear(data);
    const int gs = gearState(gear);
    const bool aca = (data[6] & 0x04) != 0;
    portENTER_CRITICAL(&stateMux);
    if (gs >= 0) {
        gear118State = (int8_t)gs;
        gear118Raw = gear;
        gear118Ms = now;
    }

    SummonV26CompatStatePure compat = {
        gateParked, gateSummoning, lastAca, sprSeen, last280Millis};
    summonV26CompatApply118Pure(compat, (int8_t)gs, aca, now);
    gateParked = compat.parked;
    gateSummoning = compat.summoning;
    lastAca = compat.acaActive;
    sprSeen = compat.sprSeen;
    last280Millis = compat.last118Ms;

    acaValid = true;
    lastAcaMillis = now;
    refreshSummonDerivedStateLocked(now);
    portEXIT_CRITICAL(&stateMux);
}

static void handle390(const uint8_t *data) {
    if (!data) return;
    sumRx390++;
    const uint32_t now = (uint32_t)millis();
    const uint8_t gear = readVehicleGear(data);
    const int gs = gearState(gear);
    if (gs < 0) {
      return;
    }

    portENTER_CRITICAL(&stateMux);
    gear186State = (int8_t)gs;
    gear186Raw = gear;
    gear186Ms = now;

    SummonV26CompatStatePure compat = {
        gateParked, gateSummoning, lastAca, sprSeen, last280Millis};
    const SummonRoutePure route = activeSummonRoute();
    summonV26CompatApply186Pure(
        compat, (int8_t)gs, now, PARKED_TIMEOUT_MS,
        route.valid && route.allow186Fallback);
    gateParked = compat.parked;
    gateSummoning = compat.summoning;
    lastAca = compat.acaActive;
    sprSeen = compat.sprSeen;
    last280Millis = compat.last118Ms;

    refreshSummonDerivedStateLocked(now);
    portEXIT_CRITICAL(&stateMux);
}

static void handle921(const uint8_t *data, uint8_t dlc) {
    const DasStatus399Pure das = dasStatus399DecodePure(data, dlc);
    if (!das.valid) return;
    sumRx921++;
    const uint32_t now = (uint32_t)millis();
    const uint8_t dasState4 = das.apState;
    const uint8_t handsOnState = das.handsOnState;
    const bool alcValid = (dlc >= 7);
    const uint8_t alcState = alcValid ? readDASAutoLaneChangeState(data) : 0xFF;
    const bool ap = dasStateApActivePure(true, dasState4);
    const bool noa = dasStateNoaPure(true, dasState4);
    bool wasAp, wasScrollAp;
    const bool scrollAp = dasStateApActivePure(true, dasState4);
    portENTER_CRITICAL(&stateMux);
    wasAp = gateAPActive;
    wasScrollAp = dasStateApActivePure(dasAutopilotStateValid, dasAutopilotState4);
    gateAPActive = ap;
    gateNOAActive = noa;
    dasAutopilotState4 = dasState4;
    dasBlindSpotRearLeft = das399BlindSpotRearLeftPure(data);
    dasBlindSpotRearRight = das399BlindSpotRearRightPure(data);
    dasAutopilotStateValid = true;
    apDisplayObserveValidPure(apDisplayHold, dasState4);
    dasAutoLaneChangeState = alcState;
    dasAutoLaneChangeStateValid = alcValid;
    lastDASStatusMillis = now;
    refreshSummonDerivedStateLocked(now);
    portEXIT_CRITICAL(&stateMux);
    // Drop in-flight Mux1 display clones across an AP-off boundary.
    if (wasAp && !ap) mux1CancelPendingLocked();

    // Chassis and Party 0x399 share the bit42..45 Hands-On decoder. Sharing
    // one epoch prevents 3 -> 4 -> 5 from retriggering.
    nagObserveHandsOnState(handsOnState, now);

    if (wasScrollAp && !scrollAp)
      tsl9InputRequestCancel(TSL9_INPUT_FAILURE_WARNING_CLEARED_PURE, false);

    // Keep NAG continuity diagnostics scoped to the current AP session.
    nagDiagApTransition(ap, wasAp, now);
    // Mode B should begin with a fresh burst when AP transitions OFF -> ON.
    if (ap && !wasAp) nagModeBPhaseStartMs = now;
    // Mode H never resumes an event across an AP boundary. Both engagement
    // and disengagement invalidate the current descriptor and session seed.
    nagHumanRuntimeApTransition(ap, wasAp);

}

static void handle1016(const uint8_t *data, uint8_t dlc) {
    if (!data || dlc < 4) return;
    sumRx1016++;
    const uint32_t now = (uint32_t)millis();
    const uint8_t spr = (data[3] >> 4) & 0x0F;
    portENTER_CRITICAL(&stateMux);
    lastSprRaw = spr;
    sprValid = true;
    lastSprMillis = now;

    SummonV26CompatStatePure compat = {
        gateParked, gateSummoning, lastAca, sprSeen, last280Millis};
    summonV26CompatApplySprPure(compat, spr);
    gateParked = compat.parked;
    gateSummoning = compat.summoning;
    lastAca = compat.acaActive;
    sprSeen = compat.sprSeen;
    last280Millis = compat.last118Ms;

    refreshSummonDerivedStateLocked(now);
    portEXIT_CRITICAL(&stateMux);
}

static void handleRoadContext238(const uint8_t *data, uint8_t dlc) {
    const RoadContext238Pure decoded = decodeRoadContext238Pure(data, dlc);
    if (!decoded.valid) return;
    const uint32_t now = (uint32_t)millis();

    portENTER_CRITICAL(&roadContextMux);
    roadContextValid = true;
    roadContextRoadClass = decoded.roadClass;
    roadContextGpsRoadMatch = decoded.gpsRoadMatch;
    roadContextNavRouteActive = decoded.navRouteActive;
    roadContextControlledAccess = decoded.controlledAccess;
    roadContextLeftOffRamp = decoded.nextBranchLeftOffRamp;
    roadContextRightOffRamp = decoded.nextBranchRightOffRamp;
    roadContextLastRxMs = now;
    roadContextRxCount++;
    roadContextCountryCode = countryOverrideRead238CountryPure(data, dlc);
    roadContextDlc = dlc;
    memset(roadContextRaw, 0, sizeof(roadContextRaw));
    memcpy(roadContextRaw, data, dlc <= 8u ? dlc : 8u);
    portEXIT_CRITICAL(&roadContextMux);
}


static uint8_t countryOverrideModeSnapshot() {
    uint8_t mode;
    portENTER_CRITICAL(&countryOverrideMux);
    mode = countryOverrideMode;
    portEXIT_CRITICAL(&countryOverrideMux);
    return mode;
}

static uint8_t countryOverrideMapModeSnapshot() {
  portENTER_CRITICAL(&countryOverrideMux);
  const uint8_t mode = countryOverrideMapMode;
  portEXIT_CRITICAL(&countryOverrideMux);
  return mode;
}

static bool countryOverrideGateOpen() {
    const uint8_t mode = countryOverrideModeSnapshot();
    return countryOverrideGateOpenPure(
        mode != COUNTRY_OVERRIDE_STOCK_PURE || countryOverrideMapModeSnapshot() != MAP_REGION_STOCK_PURE
            ? COUNTRY_OVERRIDE_US_PURE : COUNTRY_OVERRIDE_STOCK_PURE,
        countryOverrideRouteAllowedPure(activeVehicleProfile, activeVehicleTopology, 0u, 0x7FFu));
}

static void countryOverrideRecordResult(uint8_t bus, uint16_t id,
                                        uint8_t page, const uint8_t *data,
                                        bool ok, uint32_t now) {
    portENTER_CRITICAL(&countryOverrideMux);
    if (ok) countryOverrideTxOk++; else countryOverrideTxFail++;
    countryOverrideLastValid = true;
    countryOverrideLastResult = ok ? 1u : 2u;
    countryOverrideLastBus = bus;
    countryOverrideLastId = id;
    countryOverrideLastPage = page;
    countryOverrideLastMs = now;
    memcpy(countryOverrideLastRaw, data, sizeof(countryOverrideLastRaw));
    portEXIT_CRITICAL(&countryOverrideMux);
}

static void countryOverrideObserve238CanB(const twai_message_t &src, uint32_t txEpoch) {
    if (src.extd || src.rtr || src.data_length_code != 8u) return;
    if (!countryOverrideRouteAllowedPure(
            activeVehicleProfile, activeVehicleTopology, 1u, 0x238u)) return;
    // Snapshot cancellation before reading mode or constructing a payload.
    const uint32_t guardGeneration = canTxCancellationGenerationSnapshot(
        &countryOverrideCancelGeneration);
    const uint8_t mode = countryOverrideModeSnapshot();
    portENTER_CRITICAL(&countryOverrideMux);
    countryOverrideRx238++;
    portEXIT_CRITICAL(&countryOverrideMux);
    twai_message_t out = src;
    if (!countryOverrideApply238Pure(out.data, out.data_length_code, mode)) return;
    if (!countryOverrideGateOpen()) {
        portENTER_CRITICAL(&countryOverrideMux);
        countryOverrideBlocked++;
        portEXIT_CRITICAL(&countryOverrideMux);
        return;
    }

    if (!twaiNonSummonAdmissionOpen()) {
        portENTER_CRITICAL(&countryOverrideMux);
        countryOverrideBlocked++;
        portEXIT_CRITICAL(&countryOverrideMux);
        countryOverrideRecordResult(2u, 0x238u, 0xFFu, out.data,
                                    false, (uint32_t)millis());
        return;
    }

    const uint32_t now = (uint32_t)millis();
    const esp_err_t err = canTxTwaiTransmitWithMaskTaggedGuarded(
        &out, txEpoch, CAN_TX_FRESH_VH, CAN_TX_TRACE_SOURCE_DEFAULT,
        &countryOverrideCancelGeneration, guardGeneration);
    researchCaptureObserveTxVh((uint16_t)out.identifier,
                               out.data_length_code, out.data,
                               err == ESP_OK);
    countryOverrideRecordResult(2u, 0x238u, 0xFFu, out.data,
                                err == ESP_OK, now);
}

static void countryOverrideObserve7ffCanA(const struct can_frame &src, uint32_t txEpoch) {
    if ((src.can_id & 0xC0000000UL) != 0 || src.can_dlc != 8u) return;
    if (!countryOverrideRouteAllowedPure(
            activeVehicleProfile, activeVehicleTopology, 0u, 0x7FFu)) return;
    // Snapshot cancellation before reading mode or constructing a payload.
    const uint32_t guardGeneration = canTxCancellationGenerationSnapshot(
        &countryOverrideCancelGeneration);
    const uint8_t mode = countryOverrideModeSnapshot();
    portENTER_CRITICAL(&countryOverrideMux);
    countryOverrideRx7ffA++;
    portEXIT_CRITICAL(&countryOverrideMux);
    struct can_frame out = src;
    if (!countryOverrideApply7ffPure(out.data, out.can_dlc, mode, countryOverrideMapModeSnapshot())) return;
    if (!countryOverrideGateOpen()) {
        portENTER_CRITICAL(&countryOverrideMux);
        countryOverrideBlocked++;
        portEXIT_CRITICAL(&countryOverrideMux);
        return;
    }

    const uint32_t now = (uint32_t)millis();
    MCP2515::ERROR mcpErr = MCP2515::ERROR_FAIL;
    const bool attempted = canTxMcpSendTaggedGuarded(
        &out, txEpoch, CAN_TX_TRACE_SOURCE_DEFAULT,
        &countryOverrideCancelGeneration, guardGeneration, mcpErr, nullptr);
    const bool ok = attempted && mcpErr == MCP2515::ERROR_OK;
    if (attempted) {
      if (ok) { mcpTxOk++; mcpTxFailConsecutive = 0; }
      else { mcpTxFail++; if (mcpTxFailConsecutive < 255) mcpTxFailConsecutive++; }
    }
    countryOverrideRecordResult(1u, 0x7FFu, out.data[0], out.data,
                                ok, now);
}

static void countryOverrideObserve7ffCanB(const twai_message_t &src, uint32_t txEpoch) {
    if (src.extd || src.rtr || src.data_length_code != 8u) return;
    if (!countryOverrideRouteAllowedPure(
            activeVehicleProfile, activeVehicleTopology, 1u, 0x7FFu)) return;
    // Snapshot cancellation before reading mode or constructing a payload.
    const uint32_t guardGeneration = canTxCancellationGenerationSnapshot(
        &countryOverrideCancelGeneration);
    const uint8_t mode = countryOverrideModeSnapshot();
    portENTER_CRITICAL(&countryOverrideMux);
    countryOverrideRx7ffB++;
    portEXIT_CRITICAL(&countryOverrideMux);
    twai_message_t out = src;
    if (!countryOverrideApply7ffPure(out.data, out.data_length_code, mode, countryOverrideMapModeSnapshot())) return;
    if (!countryOverrideGateOpen()) {
        portENTER_CRITICAL(&countryOverrideMux);
        countryOverrideBlocked++;
        portEXIT_CRITICAL(&countryOverrideMux);
        return;
    }

    if (!twaiNonSummonAdmissionOpen()) {
        portENTER_CRITICAL(&countryOverrideMux);
        countryOverrideBlocked++;
        portEXIT_CRITICAL(&countryOverrideMux);
        countryOverrideRecordResult(2u, 0x7FFu, out.data[0], out.data,
                                    false, (uint32_t)millis());
        return;
    }

    const uint32_t now = (uint32_t)millis();
    const esp_err_t err = canTxTwaiTransmitWithMaskTaggedGuarded(
        &out, txEpoch, CAN_TX_FRESH_VH, CAN_TX_TRACE_SOURCE_DEFAULT,
        &countryOverrideCancelGeneration, guardGeneration);
    researchCaptureObserveTxVh((uint16_t)out.identifier,
                               out.data_length_code, out.data,
                               err == ESP_OK);
    countryOverrideRecordResult(2u, 0x7FFu, out.data[0], out.data,
                                err == ESP_OK, now);
}

static void countryOverrideObserve238CanA(const struct can_frame &src, uint32_t txEpoch) {
    if ((src.can_id & 0xC0000000UL) != 0 || src.can_dlc != 8u) return;
    if (!countryOverrideRouteAllowedPure(
            activeVehicleProfile, activeVehicleTopology, 0u, 0x238u)) return;
    // Snapshot cancellation before reading mode or constructing a payload.
    const uint32_t guardGeneration = canTxCancellationGenerationSnapshot(
        &countryOverrideCancelGeneration);
    const uint8_t mode = countryOverrideModeSnapshot();
    portENTER_CRITICAL(&countryOverrideMux);
    countryOverrideRx238++;
    portEXIT_CRITICAL(&countryOverrideMux);
    struct can_frame out = src;
    if (!countryOverrideApply238Pure(out.data, out.can_dlc, mode)) return;
    if (!countryOverrideGateOpen()) {
        portENTER_CRITICAL(&countryOverrideMux);
        countryOverrideBlocked++;
        portEXIT_CRITICAL(&countryOverrideMux);
        return;
    }

    const uint32_t now = (uint32_t)millis();
    MCP2515::ERROR mcpErr = MCP2515::ERROR_FAIL;
    const bool attempted = canTxMcpSendTaggedGuarded(
        &out, txEpoch, CAN_TX_TRACE_SOURCE_DEFAULT,
        &countryOverrideCancelGeneration, guardGeneration, mcpErr, nullptr);
    const bool ok = attempted && mcpErr == MCP2515::ERROR_OK;
    if (attempted) {
      if (ok) { mcpTxOk++; mcpTxFailConsecutive = 0; }
      else { mcpTxFail++; if (mcpTxFailConsecutive < 255) mcpTxFailConsecutive++; }
    }
    countryOverrideRecordResult(1u, 0x238u, 0xFFu, out.data,
                                ok, now);
}


static bool visionControlSupported() {
  return vehicleProfileTopologyValid(activeVehicleProfile, activeVehicleTopology);
}

static bool visionControlBusSupported(uint8_t bus) {
  return visionControlBusSupportedPure(activeVehicleProfile, activeVehicleTopology, bus);
}

static uint8_t visionControlBusSnapshot() {
  portENTER_CRITICAL(&visionControlMux);
  const uint8_t bus = visionControlBus;
  portEXIT_CRITICAL(&visionControlMux);
  return bus;
}

static bool visionControlRequestDisabled() {
  portENTER_CRITICAL(&visionControlMux);
  const bool disabled = visionControlRequestDisabledState;
  portEXIT_CRITICAL(&visionControlMux);
  return disabled;
}

static void visionControlCacheStock(uint8_t bus, const uint8_t *raw,
                                    uint32_t epoch, uint32_t receivedMs) {
  if (!visionControlBusSupported(bus)) return;
  portENTER_CRITICAL(&visionControlMux);
  VisionControlStockPure &stock = visionControlStock[bus];
  stock.valid = true; memcpy(stock.raw, raw, 8u);
  stock.lastMs = receivedMs; stock.epoch = epoch;
  stock.profile = activeVehicleProfile; stock.topology = activeVehicleTopology; ++stock.rx;
  portEXIT_CRITICAL(&visionControlMux);
}

// Caller holds the shared TX barrier. No lookup of a different physical bus.
static bool visionControlGateOpen(uint8_t bus, uint32_t now) {
  if (bus > 1u || !visionControlBusSupported(bus)) return false;
  bool selected; uint8_t configured; VisionControlStockPure stock;
  portENTER_CRITICAL(&visionControlMux);
  selected = visionControlRequestDisabledState; configured = visionControlBus;
  stock = visionControlStock[bus];
  portEXIT_CRITICAL(&visionControlMux);
  bool apValid; uint8_t apState; uint32_t apMs;
  portENTER_CRITICAL(&stateMux);
  apValid = dasAutopilotStateValid; apState = dasAutopilotState4; apMs = lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);
  const bool useCanA = bus != 0u;
  const uint8_t mask = useCanA ? CAN_TX_FRESH_PARTY : CAN_TX_FRESH_VH;
  const bool transport = !canTxAdministrativeHold && (useCanA ? mcpReady : twaiReady) &&
      canTxBarrierAllowsMaskedPure(canTxBarrierState, stock.epoch, mask);
  const bool stockValid = stock.valid && stock.profile == activeVehicleProfile &&
      stock.topology == activeVehicleTopology;
  return configured == bus && visionControlGatePure(selected, true, true,
      transport, apValid, apState, now, apMs, stockValid, stock.lastMs);
}

static bool visionControlApplyFinal(uint8_t *data, uint8_t bus) {
  const uint32_t now = (uint32_t)millis();
  return visionControlApplyPure(data, 8u, visionControlGateOpen(bus, now));
}

static void visionControlRecordTx(bool changed, uint8_t bus, bool ok) {
  if (!changed) return;
  portENTER_CRITICAL(&visionControlMux);
  if (bus == visionControlBus) {
    if (ok) ++visionControlTxOk; else ++visionControlTxFail;
  }
  portEXIT_CRITICAL(&visionControlMux);
}

static void visionControlCfgLoad() {
  Preferences p; uint16_t selection = 0u;
  if (p.begin("labv3fd", true)) { selection = p.getUShort("selection", 0u); p.end(); }
  if ((selection & (uint16_t)~0x0101u) != 0u) selection = 0u;
  uint8_t bus = (uint8_t)(selection >> 8);
  portENTER_CRITICAL(&visionControlMux);
  visionControlRequestDisabledState = (selection & 1u) != 0u;
  visionControlBus = bus;
  portEXIT_CRITICAL(&visionControlMux);
}

static bool visionControlApplySettings(bool disabled, uint8_t bus) {
  if (bus > 1u || !visionControlSupported()) return false;
  if (!visionControlBusSupported(bus) || !canTxBarrierMutex) return false;
  if (xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) != pdTRUE) return false;
  if (!visionControlSupported()) { xSemaphoreGive(canTxBarrierMutex); return false; }
  if (!visionControlBusSupported(bus)) { xSemaphoreGive(canTxBarrierMutex); return false; }
  Preferences p;
  if (!p.begin("labv3fd", false)) { xSemaphoreGive(canTxBarrierMutex); return false; }
  const uint16_t selection = (uint16_t)(disabled ? 1u : 0u) | ((uint16_t)bus << 8);
  const bool saved = p.putUShort("selection", selection) == sizeof(uint16_t);
  p.end();
  if (saved) {
    portENTER_CRITICAL(&visionControlMux);
    visionControlRequestDisabledState = disabled; visionControlBus = bus;
    ++visionControlGeneration;
    portEXIT_CRITICAL(&visionControlMux);
    mux1CancelPendingLocked();
  }
  xSemaphoreGive(canTxBarrierMutex);
  return saved;
}

static bool visionControlApplySelection(bool disabled) {
  return visionControlApplySettings(disabled, visionControlBusSnapshot());
}

static bool visionControlApplyBus(uint8_t bus) {
  return visionControlApplySettings(visionControlRequestDisabled(), bus);
}

static String getVisionControlStatsJson() {
  const uint32_t now = (uint32_t)millis();
  uint32_t epoch = 0u; uint8_t freshMask = 0u;
  bool readyB = false, readyA = false, held = true;
  if (canTxBarrierMutex && xSemaphoreTake(canTxBarrierMutex, 0) == pdTRUE) {
    epoch = canTxBarrierState.epoch; freshMask = canTxBarrierState.freshMask;
    readyB = twaiReady; readyA = mcpReady; held = canTxAdministrativeHold;
    xSemaphoreGive(canTxBarrierMutex);
  }
  VisionControlStockPure stock = {}; bool disabled; uint8_t bus; uint32_t txOk, txFail;
  portENTER_CRITICAL(&visionControlMux);
  disabled = visionControlRequestDisabledState; bus = visionControlBus;
  if (bus <= 1u) stock = visionControlStock[bus];
  txOk = visionControlTxOk; txFail = visionControlTxFail;
  portEXIT_CRITICAL(&visionControlMux);
  bool apValid; uint8_t apState; uint32_t apMs;
  portENTER_CRITICAL(&stateMux);
  apValid = dasAutopilotStateValid; apState = dasAutopilotState4; apMs = lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);
  const bool supported = visionControlSupported(), busSupported = visionControlBusSupported(bus);
  const bool valid = stock.valid && stock.epoch == epoch && stock.profile == activeVehicleProfile &&
      stock.topology == activeVehicleTopology;
  const uint32_t age = valid ? (uint32_t)(now - stock.lastMs) : UINT32_MAX;
  const bool fresh = valid && age <= VISION_CONTROL_FRESH_MS_PURE;
  const bool apFresh = apValid && (uint32_t)(now - apMs) <= VISION_CONTROL_FRESH_MS_PURE;
  const bool apActive = apValid && apState >= 3u && apState <= 6u;
  const bool useCanA = bus != 0u;
  const uint8_t mask = useCanA ? CAN_TX_FRESH_PARTY : CAN_TX_FRESH_VH;
  const bool transport = epoch != 0u && !held && (useCanA ? readyA : readyB) &&
      (freshMask & mask) == mask;
  const bool gate = visionControlGatePure(disabled, true, busSupported,
      transport, apValid, apState, now, apMs, valid, stock.lastMs);
  const int32_t raw = valid ? (int32_t)((stock.raw[6] >> 1) & 1u) : -1;
  const char *state = !supported || !busSupported ? "UNSUPPORTED" : !disabled ? "OFF" :
      !fresh || !transport ? "WAIT_STOCK" : !apFresh || !apActive ? "WAIT_AP" : raw == 0 ? "STOCK_ZERO" : "READY";
  String json; JsonWriterArduino jw(json);
  jw.boolean("requestDisabled", disabled); jw.u32("bus", bus);
  jw.boolean("supported", supported); jw.boolean("busSupported", busSupported);
  jw.boolean("bodySupported", visionControlBusSupported(1u)); jw.boolean("labEnabled", true);
  jw.boolean("busSelectorVisible", true);
  jw.boolean("apActive", apActive); jw.boolean("apFresh", apFresh);
  jw.boolean("stockValid", valid); jw.i32("stockBit", raw);
  jw.u32("rxAgeMs", age); jw.u32("rxCount", stock.rx); jw.boolean("gateOpen", gate);
  jw.u32("txOk", txOk); jw.u32("txFail", txFail); jw.string("state", state);
  jw.finish(); return json;
}

// Retired options cannot affect runtime, even if cleanup cannot open NVS.
// Remove only their two keys; preserve other lab3f8 data and all namespaces.
static void retiredLabSpeedSettingsCleanup() {
    Preferences p;
    if (!p.begin("lab3f8", false)) return;
    if (p.isKey("visionDisabled")) (void)p.remove("visionDisabled");
    if (p.isKey("adaptiveOff")) (void)p.remove("adaptiveOff");
    p.end();
}


// Standalone Disable Driver Monitoring: clone each stock 0x3FD mux1 frame with
// bit43 cleared (plus any Visual Speed Control overlay) while AP is active.
// Returns true when this stock frame was claimed, even if enqueue failed.
static bool dmsTransmit(const twai_message_t &src) {
  if (src.data_length_code < 8u || readMuxID(src.data) != 1u ||
      !dmsControlActive() || canTxAdministrativeHold || !autopilotControlTransportReady()) return false;
  twai_message_t out = src;
  out.flags = 0;
  if (!getBit(out.data, DMS_ENABLE_CABIN_CAMERA_BIT_PURE)) return false;
  const esp_err_t err = mux1DisplayTransmit(&out, canTxEpochSnapshot(), CAN_TX_FRESH_VH, false,
      (uint32_t)millis(), true);
  portENTER_CRITICAL(&dmsMux);
  if (err == ESP_OK) { dmsTxOk++; dmsLastTxValid = true; } else dmsTxFail++;
  portEXIT_CRITICAL(&dmsMux);
  return true;
}

static void dmsObserveStock(const uint8_t *data, uint8_t dlc) {
  if (!data || dlc < 8u) return;
  const uint8_t bit43 = getBit(data, DMS_ENABLE_CABIN_CAMERA_BIT_PURE) ? 1u : 0u;
  portENTER_CRITICAL(&dmsMux);
  dmsStockValid = true;
  dmsStockBit43 = bit43;
  portEXIT_CRITICAL(&dmsMux);
}

static void visionControlObserveBody(const struct can_frame &src, uint32_t txEpoch,
                                 uint32_t receivedMs = (uint32_t)millis()) {
  if ((src.can_id & ~0x7FFu) != 0u || src.can_id != 0x3FDu ||
      src.can_dlc != 8u || readMuxID(src.data) != 1u ||
      !visionControlBusSupported(VISION_CONTROL_BODY_PURE)) return;
  const uint32_t displayGeneration = __atomic_load_n(&mux1DisplayGeneration, __ATOMIC_ACQUIRE);
  visionControlCacheStock(VISION_CONTROL_BODY_PURE, src.data, txEpoch, receivedMs);
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  struct can_frame out = src;
  const bool generationValid = displayGeneration ==
      __atomic_load_n(&mux1DisplayGeneration, __ATOMIC_ACQUIRE);
  const McpTxResultReason ready = canTxAdministrativeHold ? MCP_TX_EPOCH_MISMATCH :
      !mcpReady ? MCP_TX_MCP_NOT_READY : canTxBarrierState.epoch != txEpoch ? MCP_TX_EPOCH_MISMATCH :
      !canTxBarrierAllowsMaskedPure(canTxBarrierState, txEpoch, CAN_TX_FRESH_PARTY) ? MCP_TX_FRESH_MASK : MCP_TX_OK;
  if (generationValid && ready == MCP_TX_OK &&
      (uint32_t)((uint32_t)millis() - receivedMs) <= VISION_CONTROL_FRESH_MS_PURE &&
      visionControlBusSupported(VISION_CONTROL_BODY_PURE)) {
    const bool visionChanged = visionControlApplyFinal(out.data, VISION_CONTROL_BODY_PURE);
    if (!visionChanged) { xSemaphoreGive(canTxBarrierMutex); return; }
    const MCP2515::ERROR result = Can_A.sendMessage(&out);
    const bool ok = result == MCP2515::ERROR_OK;
    visionControlRecordTx(visionChanged, VISION_CONTROL_BODY_PURE, ok);
    canATraceRecordTx(&out, ok ? MCP_TX_OK : MCP_TX_SEND_ERROR, result, CAN_TX_TRACE_SOURCE_DEFAULT);

  }
  xSemaphoreGive(canTxBarrierMutex);
}

static void visionControlObserveStock(const twai_message_t &src, uint32_t txEpoch,
                                  bool stockClaimed,
                                  uint32_t receivedMs = (uint32_t)millis()) {
  if (src.extd || src.rtr || src.identifier != activeAutopilotControlId() || src.data_length_code != 8u || readMuxID(src.data) != 1u) return;
  if (stockClaimed) return;
  (void)mux1DisplayTransmit(&src, txEpoch, CAN_TX_FRESH_VH, true, receivedMs);
}


// Each legacy settings group is committed as one versioned NVS value. The
// older scalar keys remain available for first-load compatibility.
static bool featureConfigNvsReadOk = true;
static bool featureCfgReadOk = true;

struct FeatureCfgSnapshot {
  bool lab;
  bool rightScroll;
  uint16_t rightInterval;
  uint8_t rightPattern;
  bool tsl9Periodic;
  uint16_t tsl9Interval;
};
static FeatureCfgSnapshot featureCfgRuntimeSnapshot() {
  FeatureCfgSnapshot out = {labMenuEnabled, false, 0u, 0u, false, 0u};
  portENTER_CRITICAL(&nagRightScrollMux);
  out.rightScroll = nagTorqueRightScrollEnabled;
  out.rightInterval = nagTorqueRightScrollIntervalSeconds;
  out.rightPattern = nagTorqueRightScrollPattern;
  out.tsl9Periodic = nagTsl9RightPeriodicEnabled;
  out.tsl9Interval = nagTsl9RightPeriodicIntervalSeconds;
  portEXIT_CRITICAL(&nagRightScrollMux);
  return out;
}
static NagScrollStoredSnapshot nagScrollRuntimeSnapshot() {
  portENTER_CRITICAL(&nagRightScrollMux);
  const NagScrollStoredSnapshot value = {nagTorqueRightScrollEnabled,
      nagTorqueRightScrollIntervalSeconds, nagTorqueRightScrollPattern,
      nagTsl9RightPeriodicEnabled, nagTsl9RightPeriodicIntervalSeconds};
  portEXIT_CRITICAL(&nagRightScrollMux);
  return value;
}
static void nagScrollRuntimeRestore(const NagScrollStoredSnapshot &value) {
  portENTER_CRITICAL(&nagRightScrollMux);
  nagTorqueRightScrollEnabled = value.torqueEnabled;
  nagTorqueRightScrollIntervalSeconds = apRightScrollIntervalSanitizePure(value.torqueInterval);
  nagTorqueRightScrollPattern = nagRightScrollPatternSanitize(value.torquePattern);
  nagTsl9RightPeriodicEnabled = value.tsl9Enabled;
  nagTsl9RightPeriodicIntervalSeconds = apRightScrollIntervalSanitizePure(value.tsl9Interval);
  portEXIT_CRITICAL(&nagRightScrollMux);
}

static uint16_t featureNvsU16(const uint8_t *bytes) {
  return (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8u));
}


// ═══════════════════════════════════════════════════════════════
// NVS schema migration
// Keep obsolete-key cleanup one-shot instead of repeating remove() calls on every boot.
// Schema 1 retires legacy Summon/R79 keys. Later schema markers (2/3) belonged
// to removed ULC/R79 features; their stored values are simply ignored now.
// ═══════════════════════════════════════════════════════════════
static uint16_t nvsSchemaVersion = 0;
static uint16_t nvsSchemaBootVersion = 0;

static void nvsSchemaRead() {
  CheckedPreferences p;
  uint16_t version = 0;
  featureConfigNvsReadOk = p.begin("t2meta", true);
  if (featureConfigNvsReadOk) {
    version = p.getUShort("schema", 0u);
    featureConfigNvsReadOk = p.ok(); p.end();
  }
  nvsSchemaVersion = version;
  nvsSchemaBootVersion = version;
}

static void nvsSchemaFinalize() {
  if (!featureConfigNvsReadOk) return;
  if (nvsSchemaBootVersion >= 1) return;

  bool ok = true;
  Preferences p;
  if (p.begin("summon", false)) {
    p.remove("en");
    p.remove("logic");
    p.remove("tlrst");
    p.remove("ulcbs");
    p.remove("ulcsp");
    // Keep blkDly17 until the new schema marker is committed. If the marker
    // write fails, the legacy delay migration remains idempotent on next boot.
    p.end();
  } else {
    ok = false;
  }

  if (p.begin("r79lab", false)) {
    p.remove("parkInj");
    p.remove("apply");
    p.remove("hard47");
    p.end();
  } else {
    ok = false;
  }

  if (!ok) {
    T2CAN_SERIAL_PRINTLN("NVS schema migration incomplete; will retry next boot");
    return;
  }

  bool markerReady = nvsSchemaVersion >= 1;
  if (!markerReady && p.begin("t2meta", false)) {
    const size_t written = p.putUShort("schema", 1);
    p.end();
    markerReady = written > 0;
    if (markerReady) nvsSchemaVersion = 1;
  }
  if (markerReady) {
    Preferences cleanup;
    if (cleanup.begin("summon", false)) {
      cleanup.remove("blkDly17");
      cleanup.end();
    }
    T2CAN_SERIAL_PRINTLN("NVS schema 1 cleanup complete");
    return;
  }
  T2CAN_SERIAL_PRINTLN("NVS schema marker write failed; will retry next boot");
}

// Call under canTxBarrierMutex; publish runtime state only after success.
static bool featureBoolPersist(const char *key, bool enabled) {
    Preferences p;
    if (!p.begin("features", false)) return false;
    const bool saved = p.putBool(key, enabled) > 0u;
    p.end();
    return saved;
}

static bool driverMonitoringControlApply(bool enabled) {
    if (!canTxBarrierMutex ||
        xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) != pdTRUE) return false;
    const bool saved = featureBoolPersist("dmsDisable", enabled);
    if (saved) {
        portENTER_CRITICAL(&driverMonitoringControlMux);
        driverMonitoringDisableEnabled = enabled;
        portEXIT_CRITICAL(&driverMonitoringControlMux);
    }
    xSemaphoreGive(canTxBarrierMutex);
    return saved;
}

static bool isaSuppressionControlApply(bool enabled) {
    if (!canTxBarrierMutex ||
        xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) != pdTRUE) return false;
    const bool saved = featureBoolPersist("isaSuppress", enabled);
    if (saved) {
        portENTER_CRITICAL(&isaSuppressionControlMux);
        if (isaSuppressionEnabled != enabled) {
          isaSuppressionEnabled = enabled;
          __atomic_add_fetch(
              &isaSuppressionGeneration, 1u, __ATOMIC_ACQ_REL);
        }
        portEXIT_CRITICAL(&isaSuppressionControlMux);
    }
    xSemaphoreGive(canTxBarrierMutex);
    return saved;
}


static void featureCfgLoad() {
    CheckedPreferences prefs;
    const bool featuresOpened = prefs.begin("features", true);
    uint8_t bytes[14] = {}; bool found = false;
    if (!featuresOpened || !nvsCheckedReadBlob("features", "cfg3282", bytes, sizeof(bytes), found) ||
        (found && bytes[0] != 1u)) { featureCfgReadOk = false; return; }
    const bool hasDriverMonitoringControl =
        featuresOpened && prefs.isKey("dmsDisable");
    const bool persistedDriverMonitoringControl =
        featuresOpened && prefs.getBool("dmsDisable", false);
    const bool legacyFeatureDriverMonitoringControl =
        featuresOpened && prefs.getBool("dmsNag43", false);
    const bool hasIsaSuppressionControl =
        featuresOpened && prefs.isKey("isaSuppress");
    const bool persistedIsaSuppressionControl =
        featuresOpened && prefs.getBool("isaSuppress", false);
    const bool storedLab = found ? bytes[1] != 0u : prefs.getBool("lab", true);
    // bytes[2..6] are retired feature slots (Banned Car, Door Cancel, TLSSC
    // Restore, AP Drive Profile/regen); kept reserved for layout compatibility.
    const bool persistedRightScroll = found ? bytes[7] != 0u : prefs.getBool("rsEnabled", false);
    const uint16_t persistedRightScrollInterval = found ? featureNvsU16(bytes + 8u) : prefs.getUShort(
        "rsInterval", AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE);
    const uint8_t persistedRightScrollPattern = found ? bytes[10] : prefs.getUChar(
        "rsPattern", NAG_RIGHT_SCROLL_PATTERN_DEFAULT);
    const bool persistedTsl9Periodic = found ? bytes[11] != 0u : prefs.getBool("tsl9RsEn", false);
    const uint16_t persistedTsl9Interval = found ? featureNvsU16(bytes + 12u) : prefs.getUShort(
        "tsl9RsInt", AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE);
    featureCfgReadOk = prefs.ok();
    prefs.end();
    if (!featureCfgReadOk) return;
    labMenuEnabled = storedLab;
    portENTER_CRITICAL(&nagRightScrollMux);
    nagTorqueRightScrollEnabled = persistedRightScroll;
    nagTorqueRightScrollIntervalSeconds =
        apRightScrollIntervalSanitizePure(persistedRightScrollInterval);
    nagTorqueRightScrollPattern =
        nagRightScrollPatternSanitize(persistedRightScrollPattern);
    nagTsl9RightPeriodicEnabled = persistedTsl9Periodic;
    nagTsl9RightPeriodicIntervalSeconds =
        apRightScrollIntervalSanitizePure(persistedTsl9Interval);
    portEXIT_CRITICAL(&nagRightScrollMux);

    if (hasDriverMonitoringControl) {
      portENTER_CRITICAL(&driverMonitoringControlMux);
      driverMonitoringDisableEnabled = persistedDriverMonitoringControl;
      portEXIT_CRITICAL(&driverMonitoringControlMux);
    } else {
      bool migrated = legacyFeatureDriverMonitoringControl;
      CheckedPreferences oldNag;
      // Missing legacy data uses the established default; read errors do not
      // publish or persist a default over the previous setting.
      if (oldNag.begin("nag", true)) {
        migrated = oldNag.getBool("dms43", migrated);
        const bool readOk = oldNag.ok();
        oldNag.end();
        if (!readOk) { featureCfgReadOk = false; return; }
        // Publish only after the standalone key is durable. A failed migration
        // remains safely OFF and retries on the next boot.
        (void)driverMonitoringControlApply(migrated);
      }
    }
    if (hasIsaSuppressionControl) {
      portENTER_CRITICAL(&isaSuppressionControlMux);
      isaSuppressionEnabled = persistedIsaSuppressionControl;
      portEXIT_CRITICAL(&isaSuppressionControlMux);
    } else {
      CheckedPreferences oldNag;
      if (!oldNag.begin("nag", true)) return;
      const bool migrated = oldNag.getBool("tsl9isa", false);
      const bool readOk = oldNag.ok();
      oldNag.end();
      if (!readOk) { featureCfgReadOk = false; return; }
      // Publish only after the standalone key is durable. Failed migration
      // remains safely OFF and retries on the next boot.
      (void)isaSuppressionControlApply(migrated);
    }
}


static bool featureCfgPersistCandidate(const FeatureCfgSnapshot &v) {
  if (!featureConfigNvsReadOk || !featureCfgReadOk) return false;
  const uint16_t interval = apRightScrollIntervalSanitizePure(v.rightInterval);
  const uint16_t tsl9Interval = apRightScrollIntervalSanitizePure(v.tsl9Interval);
  // Retired slots 2..6 are written as zero.
  const uint8_t bytes[14] = {1u, (uint8_t)v.lab, 0u, 0u, 0u, 0u, 0u,
      (uint8_t)v.rightScroll, (uint8_t)interval, (uint8_t)(interval >> 8u),
      nagRightScrollPatternSanitize(v.rightPattern), (uint8_t)v.tsl9Periodic,
      (uint8_t)tsl9Interval, (uint8_t)(tsl9Interval >> 8u)};
  return nvsCheckedWriteBlob("features", "cfg3282", bytes, sizeof(bytes));
}

static bool featureCfgSave() {
  return featureCfgPersistCandidate(featureCfgRuntimeSnapshot());
}

static bool featureCfgPersistLab(bool enabled) {
  FeatureCfgSnapshot candidate = featureCfgRuntimeSnapshot();
  candidate.lab = enabled;
  return featureCfgPersistCandidate(candidate);
}


static void countryOverrideCfgLoad() {
  Preferences p;
  uint8_t mode = COUNTRY_OVERRIDE_STOCK_PURE, map = MAP_REGION_STOCK_PURE;
  if (p.begin("countrylab", true)) {
    if (p.isKey("selection")) {
      const uint16_t packed = p.getUShort("selection", 0u);
      mode = (uint8_t)packed;
      map = (uint8_t)(packed >> 8);
      if (!countryOverrideModeValidPure(mode) || !mapRegionModeValidPure(map)) {
        mode = COUNTRY_OVERRIDE_STOCK_PURE; map = MAP_REGION_STOCK_PURE;
      }
    } else {
      mode = p.getUChar("mode", COUNTRY_OVERRIDE_STOCK_PURE);
      if (!countryOverrideModeValidPure(mode)) mode = COUNTRY_OVERRIDE_STOCK_PURE;
      map = mapRegionFromLegacyCountryPure(mode);
    }
    p.end();
  }
  portENTER_CRITICAL(&countryOverrideMux);
  countryOverrideMode = mode;
  countryOverrideMapMode = map;
  portEXIT_CRITICAL(&countryOverrideMux);
}


// ═══════════════════════════════════════════════════════════════
// OTA UPDATE
// ═══════════════════════════════════════════════════════════════

static volatile bool     otaInProgress = false;
static volatile bool     otaSuccess    = false;
static volatile bool     otaError      = false;
static volatile uint32_t otaBytes      = 0;
static volatile uint32_t otaTotal      = 0;
static char              otaErrMsg[64] = "";
static const char       *otaStage = "idle";
static uint8_t           otaUpdateError = 0;
static uint32_t          otaAttempt = 0;
static bool              otaUploadEnded = false;
