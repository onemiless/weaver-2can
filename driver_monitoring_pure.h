#pragma once

#include <stdint.h>

// Standalone "Disable Driver Monitoring" overlay on the autopilot-control
// frame (0x3FD) mux1: clear DAS enable-cabin-camera bit43 after AP/FSD has
// been active continuously for DMS_AP_ENGAGE_DELAY_MS_PURE (15 s).
static constexpr uint8_t DMS_ENABLE_CABIN_CAMERA_BIT_PURE = 43u;
static constexpr uint32_t DMS_AP_ENGAGE_DELAY_MS_PURE = 15000u;

static inline bool driverMonitoringDisablePolicyActivePure(
    bool dmsEnabled, bool profileSupported, bool apStateValid, bool apActive,
    uint32_t apActiveSinceMs = 0u,
    uint32_t nowMs = DMS_AP_ENGAGE_DELAY_MS_PURE) {
  return dmsEnabled && profileSupported && apStateValid && apActive &&
         (uint32_t)(nowMs - apActiveSinceMs) >= DMS_AP_ENGAGE_DELAY_MS_PURE;
}

// Returns true only when bit43 was set and has been cleared.
static inline bool driverMonitoringApplyOverlayPure(uint8_t data[8], bool active) {
  if (!data || !active || (data[0] & 0x07u) != 1u) return false;
  const bool changed = (data[5] & 0x08u) != 0u;  // bit43
  data[5] &= (uint8_t)~0x08u;
  return changed;
}
