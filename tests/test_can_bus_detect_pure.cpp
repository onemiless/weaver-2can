// Passive CAN bus role detection and the derived topology / Mode H gate.
#include <cassert>
#include <initializer_list>
#include <cstdio>
#include <cstring>
#include "vehicle_profile.h"
#include "country_override_pure.h"
#include "vision_speed_control_pure.h"

static uint8_t feed(CanBusDetectStatePure &s, uint32_t id, uint8_t dlc,
                    const uint8_t *data, uint32_t nowMs = 0u) {
  return canBusDetectObservePure(s, id, false, false, dlc, data, nowMs);
}

static void make370(uint8_t out[8], uint8_t seed, bool validChecksum) {
  uint16_t sum = 0x73u;
  for (uint8_t i = 0; i < 7u; ++i) { out[i] = (uint8_t)(seed + i * 17u); sum += out[i]; }
  out[7] = (uint8_t)(sum & 0xFFu);
  if (!validChecksum) out[7] ^= 0x5Au;
}

static const uint8_t Z[8] = {1, 2, 3, 4, 5, 6, 7, 8};

static void testChecksum() {
  uint8_t d[8];
  make370(d, 9, true);
  assert(canBusDetectEpas370ChecksumPure(d, 8));
  make370(d, 9, false);
  assert(!canBusDetectEpas370ChecksumPure(d, 8));
  assert(!canBusDetectEpas370ChecksumPure(d, 7));
  assert(!canBusDetectEpas370ChecksumPure(nullptr, 8));
}

static void testModelYDetection() {
  CanBusDetectStatePure a = {}, b = {}, mixed = {};
  const uint32_t start = UINT32_MAX - 500;
  for (int i = 0; i < 10; ++i) {
    const uint32_t t = start + i * 100;
    for (auto *s : {&a, &b, &mixed}) {
      feed(*s, 0x102, 8, Z, t); feed(*s, 0x103, 8, Z, t);
      feed(*s, 0x488, 4, Z, t); feed(*s, 0x334, 8, Z, t);
      feed(*s, 0x24A, 1, Z, t); feed(*s, 0x399, 3, Z, t);
      canBusDetectObservePure(*s, 0x239, true, false, 8, Z, t);
      canBusDetectObservePure(*s, 0x247, false, true, 8, Z, t);
    }
    feed(a, 0x104, 7, Z, t); feed(a, 0x222, 8, Z, t); feed(a, 0x248, 3, Z, t);
    feed(b, 0x239, 8, Z, t); feed(b, 0x247, 8, Z, t); feed(b, 0x24A, 8, Z, t);
    for (const auto &fp : CAN_BUS_DETECT_FINGERPRINTS)
      feed(mixed, fp.id, fp.dlc, Z, t);
  }
  assert(feed(a, 0x104, 7, Z, start + 2999) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(a, 0x104, 7, Z, start + 3000) == CAN_BUS_DETECT_PARTY);
  assert(canBusControlRolePure(a) == CAN_BUS_DETECT_UNKNOWN);
  uint8_t d[8];
  make370(d, 9, false);
  feed(a, 0x370, 8, d, 3100);
  make370(d, 9, true);
  feed(a, 0x370, 7, d, 3200);
  canBusDetectObservePure(a, 0x370, false, true, 8, d, 3300);
  for (unsigned i = 1; i <= 6; ++i) {
    assert(feed(a, 0x370, 8, d, 3400 + i) == CAN_BUS_DETECT_PARTY);
    assert(canBusControlRolePure(a) == (i < 5 ? CAN_BUS_DETECT_UNKNOWN : CAN_BUS_DETECT_PARTY));
  }
  assert(a.epas370Valid == 6 && a.lastValid370Ms == 3406);
  assert(a.epas370BadChecksum == 1 && a.epas370BadDlc == 1);
  assert(feed(b, 0x239, 8, Z, start + 3000) == CAN_BUS_DETECT_CHASSIS);
  assert(feed(mixed, 0x239, 8, Z, start + 3000) == CAN_BUS_DETECT_UNKNOWN);
  canBusDetectResetPure(a);
  assert(!a.epas370Valid && !a.epas370BadChecksum && !a.epas370BadDlc && !a.lastValid370Ms);
  for (unsigned t = 0; t < 5000; t += 100) {
    feed(a, 0x132, 6, Z, t); feed(a, 0x243, 8, Z, t);
    assert(feed(a, 0x24A, 1, Z, t) == CAN_BUS_DETECT_UNKNOWN);
  }
  assert(feed(a, 0x3A1, 8, Z, 5100) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(a, 0x3A1, 8, Z, 5200) == CAN_BUS_DETECT_BODY);
  assert(canBusControlRolePure(a) == CAN_BUS_DETECT_BODY);
}

static void testTopologyAndGates() {
  const uint8_t U = CAN_BUS_DETECT_UNKNOWN, P = CAN_BUS_DETECT_PARTY,
                B = CAN_BUS_DETECT_BODY, C = CAN_BUS_DETECT_CHASSIS;
  const uint8_t id = VEHICLE_MODEL_Y_LEGACY;
  assert(vehicleTopologyFromDetectedRoles(P, C) == VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS);
  assert(vehicleTopologyFromDetectedRoles(B, C) == VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS);
  assert(vehicleTopologyFromDetectedRoles(U, C) == VEHICLE_TOPOLOGY_CHASSIS_ONLY);
  assert(vehicleTopologyFromDetectedRoles(C, C) == VEHICLE_TOPOLOGY_CHASSIS_ONLY);
  for (uint8_t a = 0; a < 4; ++a)
    for (uint8_t b = 0; b < 3; ++b)
      assert(vehicleTopologyFromDetectedRoles(a, b) == VEHICLE_TOPOLOGY_NONE);

  for (uint8_t a = 0; a < 4; ++a) {
    for (uint8_t b = 0; b < 4; ++b) {
      const uint8_t t = vehicleTopologyFromDetectedRoles(a, b);
      const bool modeH = vehicleProfileNagTorqueSupported(id, t);
      // Mode H 0x370 TX only on confirmed Party A + Chassis B.
      assert(modeH == (a == P && b == C));
      assert(modeH == canBusModeHReadyPure(a, b));
      // Preheat only on confirmed Body A (with Chassis B).
      assert(vehicleProfilePreheatSupported(id, t) == (a == B && b == C));
      // Chassis-only features need only CAN B == Chassis.
      assert(vehicleProfileIsaSuppressionSupported(id, t) == (b == C));
      assert(vehicleProfileDmsNagSupported(id, t) == (b == C));
      assert(visionControlBusSupportedPure(id, t, 0u) == (b == C));
      assert(visionControlBusSupportedPure(id, t, 1u) == (a == B && b == C));
      // Country: CAN B (bus 1) with Chassis B; CAN A (bus 0) only when known.
      assert(countryOverrideRouteAllowedPure(id, t, 1u, 0x7FFu) == (b == C));
      assert(countryOverrideRouteAllowedPure(id, t, 0u, 0x7FFu) ==
             (b == C && (a == P || a == B)));
      assert(countryOverrideRouteAllowedPure(id, t, 0u, 0x238u) == (a == B && b == C));
      assert(vehicleProfileNagGateDependsOnCanB(id, t) == modeH);
    }
  }
}

static void testMismatch() {
  const uint8_t U = CAN_BUS_DETECT_UNKNOWN, P = CAN_BUS_DETECT_PARTY,
                B = CAN_BUS_DETECT_BODY, C = CAN_BUS_DETECT_CHASSIS;
  assert(canBusMismatchPure(P, C) == CAN_BUS_MISMATCH_NONE);
  assert(canBusMismatchPure(B, C) == CAN_BUS_MISMATCH_CAN_A_BODY);
  assert(canBusMismatchPure(B, U) == CAN_BUS_MISMATCH_CAN_A_BODY);
  assert(canBusMismatchPure(C, P) == CAN_BUS_MISMATCH_WIRING_SWAPPED);
  assert(canBusMismatchPure(C, U) == CAN_BUS_MISMATCH_WIRING_SWAPPED);
  assert(canBusMismatchPure(U, P) == CAN_BUS_MISMATCH_WIRING_SWAPPED);
  assert(canBusMismatchPure(P, B) == CAN_BUS_MISMATCH_WIRING_SWAPPED);
  assert(canBusMismatchPure(U, C) == CAN_BUS_MISMATCH_CAN_A_DETECTING);
  assert(canBusMismatchPure(U, U) == CAN_BUS_MISMATCH_CAN_A_DETECTING);
  assert(canBusMismatchPure(P, U) == CAN_BUS_MISMATCH_CAN_B_DETECTING);
  assert(!strcmp(canBusMismatchNamePure(CAN_BUS_MISMATCH_WIRING_SWAPPED), "WIRING_SWAPPED"));
  assert(!strcmp(canBusMismatchNamePure(CAN_BUS_MISMATCH_NONE), "NONE"));
  assert(!strcmp(canBusDetectRoleNamePure(C), "CHASSIS"));
  assert(!strcmp(canBusDetectRoleNamePure(9), "UNKNOWN"));
}

int main() {
  testChecksum();
  testModelYDetection();
  testTopologyAndGates();
  testMismatch();
  std::puts("can_bus_detect_pure: OK");
}
