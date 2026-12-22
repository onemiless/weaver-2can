// Feature regression suite. Independent cases retain their original helper scopes.
#include <cassert>
#include <cstdint>
#include "driver_monitor_capture_pure.h"
#include "../vehicle_profile.h"
#include <assert.h>
#include <stdint.h>
#include "../driver_monitoring_pure.h"

// Coverage origin: test_v36b21_driver_monitor_all_profiles_pure.cpp
namespace case_driver_monitor_all_profiles_pure {
int run() {
  using namespace driver_monitor_capture_pure;
  const uint16_t ids[] = {0x389, 0x5D9, 0x247, 0x399, 0x370};
  for (uint16_t id : ids) {
    assert(targetFrame(BUS_A, id));
    assert(targetFrame(BUS_B, id));
  }
  assert(!targetFrame(BUS_A, 0x118));
  assert(!targetFrame(BUS_B, 0x118));
  assert(!targetFrame(2, 0x389));
  return 0;
  return 0;
}
} // namespace case_driver_monitor_all_profiles_pure

// Coverage origin: test_v372_dms_nag_profiles_pure.cpp
namespace case_dms_nag_profiles_pure {
int run() {
  // YL fixed Party+VH route.

  const uint8_t standardProfiles[] = {
      VEHICLE_MODEL_Y_JUNIPER,
      VEHICLE_MODEL_Y_LEGACY,
      VEHICLE_MODEL_3_HIGHLAND,
      VEHICLE_MODEL_3_LEGACY,
  };
  for (uint8_t id : standardProfiles) {
    assert(vehicleProfileDmsNagSupported(id, VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS));
    assert(vehicleProfileDmsNagSupported(id, VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS));
  }

  // Invalid/non-routed combinations stay blocked.
  assert(!vehicleProfileDmsNagSupported(VEHICLE_PROFILE_NONE, VEHICLE_TOPOLOGY_NONE));
  return 0;
  return 0;
}
} // namespace case_dms_nag_profiles_pure

// Coverage origin: test_v390_r79_dms_composition_pure.cpp (now driver_monitoring_pure.h)
namespace case_dms_overlay_pure {
int run() {
  static_assert(DMS_ENABLE_CABIN_CAMERA_BIT_PURE == 43u,
                "production DMS policy owns bit43");
  static_assert(DMS_AP_ENGAGE_DELAY_MS_PURE == 15000u,
                "DMS waits 15 s after AP/FSD engagement");
  assert(driverMonitoringDisablePolicyActivePure(true, true, true, true));
  assert(!driverMonitoringDisablePolicyActivePure(false, true, true, true));
  assert(!driverMonitoringDisablePolicyActivePure(true, false, true, true));
  assert(!driverMonitoringDisablePolicyActivePure(true, true, false, false));
  assert(!driverMonitoringDisablePolicyActivePure(true, true, true, false));
  // 15-second post-engagement delay and uint32_t wraparound.
  assert(!driverMonitoringDisablePolicyActivePure(true, true, true, true, 1000u, 1000u));
  assert(!driverMonitoringDisablePolicyActivePure(true, true, true, true, 1000u, 15999u));
  assert(driverMonitoringDisablePolicyActivePure(true, true, true, true, 1000u, 16000u));
  assert(!driverMonitoringDisablePolicyActivePure(true, true, true, true, UINT32_MAX - 5000u, 9998u));
  assert(driverMonitoringDisablePolicyActivePure(true, true, true, true, UINT32_MAX - 5000u, 9999u));

  uint8_t mux1[8] = {1u, 0u, 0u, 0u, 0u, 0x08u, 0u, 0u};
  assert(driverMonitoringApplyOverlayPure(mux1, true));
  assert((mux1[5] & 0x08u) == 0u);
  assert(!driverMonitoringApplyOverlayPure(mux1, true));
  uint8_t mux2[8] = {2u, 0u, 0u, 0u, 0u, 0x08u, 0u, 0u};
  assert(!driverMonitoringApplyOverlayPure(mux2, true));
  assert((mux2[5] & 0x08u) != 0u);
  // Inactive policy (disabled / unsupported / AP inactive) leaves mux1 untouched.
  uint8_t idle[8] = {1u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
  assert(!driverMonitoringApplyOverlayPure(idle, false));
  for (int i = 1; i < 8; ++i) assert(idle[i] == 0xFFu);
  // Only bit43 is cleared; other bits survive.
  uint8_t full[8] = {1u, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
  assert(driverMonitoringApplyOverlayPure(full, true));
  assert(full[5] == 0xF7u && full[4] == 0xFFu && full[6] == 0xFFu);
  assert(!driverMonitoringApplyOverlayPure(nullptr, true));
  return 0;
  return 0;
}
} // namespace case_dms_overlay_pure

int main() {
  if (case_driver_monitor_all_profiles_pure::run()) return 1;
  if (case_dms_nag_profiles_pure::run()) return 1;
  if (case_dms_overlay_pure::run()) return 1;
  return 0;
}
