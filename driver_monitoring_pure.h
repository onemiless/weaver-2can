#pragma once

#include <stdint.h>

// Standalone "Disable Driver Monitoring" overlay on the autopilot-control
// frame (0x3FD) mux1: clear DAS enable-cabin-camera bit43 while AP is active.
static constexpr uint8_t DMS_ENABLE_CABIN_CAMERA_BIT_PURE = 43u;

static inline bool driverMonitoringDisablePolicyActivePure(
    bool dmsEnabled, bool profileSupported, bool apStateValid, bool apActive) {
  return dmsEnabled && profileSupported && apStateValid && apActive;
}

// Returns true only when bit43 was set and has been cleared.
static inline bool driverMonitoringApplyOverlayPure(uint8_t data[8], bool active) {
  if (!data || !active || (data[0] & 0x07u) != 1u) return false;
  const bool changed = (data[5] & 0x08u) != 0u;  // bit43
  data[5] &= (uint8_t)~0x08u;
  return changed;
}
