#pragma once

#include <stdint.h>
#include <string.h>

// Host-testable state machine for TLSSC Restore (0x331) reboot protection:
// - Single-shot NVS cache of a real vehicle 0x331 frame (per vehicle profile).
// - Automatic 10 Hz replay up to 60 s (600 frames) on boot, bus recovery, or
//   >15 s real-0x331 silence window.
// - Immediate backoff as soon as any real/bench 0x331 frame resumes.

static constexpr uint32_t TLSSC_RESTORE_HOLD_PERIOD_MS_PURE = 100u;        // 10 Hz
static constexpr uint32_t TLSSC_RESTORE_HOLD_MAX_DURATION_MS_PURE = 60000u; // 60 s
static constexpr uint16_t TLSSC_RESTORE_HOLD_MAX_FRAMES_PURE = 600u;       // 600 frames
static constexpr uint32_t TLSSC_RESTORE_SILENCE_TRIGGER_MS_PURE = 15000u;  // >15 s
static constexpr uint8_t  TLSSC_RESTORE_CACHE_VERSION_PURE = 1u;
static constexpr uint8_t  TLSSC_RESTORE_CACHE_BLOB_SIZE_PURE = 12u;
static constexpr uint8_t  TLSSC_RESTORE_NVS_MAX_RETRIES_PURE = 3u;

enum TlsscRestoreHoldTriggerPure : uint8_t {
  TLSSC_RESTORE_HOLD_TRIGGER_NONE = 0u,
  TLSSC_RESTORE_HOLD_TRIGGER_BOOT = 1u,
  TLSSC_RESTORE_HOLD_TRIGGER_BUS_RECOVERY = 2u,
  TLSSC_RESTORE_HOLD_TRIGGER_SILENCE = 3u,
};

struct TlsscRestoreBootHoldPure {
  bool cacheValid = false;
  bool nvsSaved = false;
  bool nvsPersistPending = false;
  uint8_t nvsWriteAttempts = 0u;
  uint8_t cacheDlc = 0u;
  uint8_t cacheData[8] = {};

  bool seenRealFrame = false;
  bool silenceTriggerArmed = false;
  uint32_t lastRealRxMs = 0u;

  bool active = false;
  uint8_t triggerReason = TLSSC_RESTORE_HOLD_TRIGGER_NONE;
  uint32_t windowStartMs = 0u;
  uint32_t nextTxMs = 0u;
  uint16_t framesSent = 0u;

  uint32_t holdWindowCount = 0u;
  uint32_t holdTxOk = 0u;
  uint32_t holdTxFail = 0u;
  uint32_t holdBackoffCount = 0u;
};

static inline uint8_t tlsscRestorePatchByte0Pure(uint8_t raw0) {
  return (uint8_t)((raw0 & 0xC0u) | 0x1Bu);
}

static inline bool tlsscRestoreCacheEncodePure(
    uint8_t profileId, uint8_t dlc, const uint8_t *data,
    uint8_t outBlob[TLSSC_RESTORE_CACHE_BLOB_SIZE_PURE]) {
  if (!data || !outBlob || dlc < 1u || dlc > 8u) return false;
  memset(outBlob, 0, TLSSC_RESTORE_CACHE_BLOB_SIZE_PURE);
  outBlob[0] = TLSSC_RESTORE_CACHE_VERSION_PURE;
  outBlob[1] = profileId;
  outBlob[2] = dlc;
  outBlob[3] = 0u;
  memcpy(outBlob + 4u, data, dlc);
  return true;
}

static inline bool tlsscRestoreCacheDecodePure(
    const uint8_t blob[TLSSC_RESTORE_CACHE_BLOB_SIZE_PURE],
    uint8_t expectedProfileId, uint8_t &dlcOut, uint8_t dataOut[8]) {
  if (!blob || !dataOut) return false;
  if (blob[0] != TLSSC_RESTORE_CACHE_VERSION_PURE) return false;
  if (blob[1] != expectedProfileId) return false;
  const uint8_t dlc = blob[2];
  if (dlc < 1u || dlc > 8u) return false;
  dlcOut = dlc;
  memset(dataOut, 0, 8u);
  memcpy(dataOut, blob + 4u, dlc);
  return true;
}

static inline void tlsscRestoreBootHoldLoadCachePure(
    TlsscRestoreBootHoldPure &state, uint8_t dlc, const uint8_t *data) {
  if (!data || dlc < 1u || dlc > 8u) return;
  state.cacheValid = true;
  state.nvsSaved = true;
  state.nvsPersistPending = false;
  state.nvsWriteAttempts = 0u;
  state.cacheDlc = dlc;
  memset(state.cacheData, 0, sizeof(state.cacheData));
  memcpy(state.cacheData, data, dlc);
}

static inline bool tlsscRestoreBootHoldArmPure(
    TlsscRestoreBootHoldPure &state, uint8_t trigger, uint32_t nowMs,
    bool enabled) {
  if (!enabled || !state.cacheValid || state.cacheDlc < 1u ||
      state.cacheDlc > 8u) {
    return false;
  }
  state.active = true;
  state.triggerReason = trigger;
  state.windowStartMs = nowMs;
  state.nextTxMs = nowMs;
  state.framesSent = 0u;
  state.holdWindowCount++;
  // Any armed replay window consumes the silence trigger until a new real
  // 0x331 frame arrives, preventing back-to-back recovery + silence windows.
  state.silenceTriggerArmed = false;
  return true;
}

static inline void tlsscRestoreBootHoldCancelPure(
    TlsscRestoreBootHoldPure &state) {
  state.active = false;
  state.framesSent = 0u;
}

static inline bool tlsscRestoreBootHoldObserveRealFramePure(
    TlsscRestoreBootHoldPure &state, uint8_t dlc, const uint8_t *data,
    uint32_t nowMs) {
  if (!data || dlc < 1u || dlc > 8u) return false;
  const bool backedOff = state.active;
  if (backedOff) {
    state.active = false;
    state.holdBackoffCount++;
  }
  state.seenRealFrame = true;
  state.silenceTriggerArmed = true;
  state.lastRealRxMs = nowMs;

  state.cacheValid = true;
  state.cacheDlc = dlc;
  memset(state.cacheData, 0, sizeof(state.cacheData));
  memcpy(state.cacheData, data, dlc);

  // Single-shot NVS persistence: schedule once only when not already saved.
  if (!state.nvsSaved && !state.nvsPersistPending &&
      state.nvsWriteAttempts < TLSSC_RESTORE_NVS_MAX_RETRIES_PURE) {
    state.nvsPersistPending = true;
  }
  return backedOff;
}

static inline bool tlsscRestoreBootHoldStepPure(
    TlsscRestoreBootHoldPure &state, uint32_t nowMs, bool enabled,
    uint8_t &dlcOut, uint8_t dataOut[8], bool busReady = true) {
  if (!enabled || !state.cacheValid || state.cacheDlc < 1u ||
      state.cacheDlc > 8u) {
    state.active = false;
    return false;
  }

  if (!busReady) {
    // Do not burn the 60 s / 600-frame budget before CAN B sees its first
    // fresh frame in this boot/recovery epoch.
    if (state.active && state.framesSent == 0u) {
      state.windowStartMs = nowMs;
      state.nextTxMs = nowMs;
    }
    return false;
  }

  if (!state.active) {
    if (state.seenRealFrame && state.silenceTriggerArmed &&
        (uint32_t)(nowMs - state.lastRealRxMs) >
            TLSSC_RESTORE_SILENCE_TRIGGER_MS_PURE) {
      (void)tlsscRestoreBootHoldArmPure(
          state, TLSSC_RESTORE_HOLD_TRIGGER_SILENCE, nowMs, true);
    }
    if (!state.active) return false;
  }

  if (state.framesSent == 0u) {
    state.windowStartMs = nowMs;
  }

  if (state.framesSent >= TLSSC_RESTORE_HOLD_MAX_FRAMES_PURE ||
      (uint32_t)(nowMs - state.windowStartMs) >=
          TLSSC_RESTORE_HOLD_MAX_DURATION_MS_PURE) {
    state.active = false;
    return false;
  }

  if ((int32_t)(nowMs - state.nextTxMs) < 0) return false;

  dlcOut = state.cacheDlc;
  memset(dataOut, 0, 8u);
  memcpy(dataOut, state.cacheData, state.cacheDlc);
  dataOut[0] = tlsscRestorePatchByte0Pure(dataOut[0]);

  state.framesSent++;
  state.nextTxMs = nowMs + TLSSC_RESTORE_HOLD_PERIOD_MS_PURE;
  if (state.framesSent >= TLSSC_RESTORE_HOLD_MAX_FRAMES_PURE) {
    state.active = false;
  }
  return true;
}
