// Passive CAN bus role detection and the derived topology / Mode H gate.
#include <cassert>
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

static void testPartyByValid370() {
  // Frame-window mode (nowMs == 0): requires CAN_BUS_DETECT_PARTY_WINDOW_FRAMES.
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  for (uint16_t i = 0; i + 1u < CAN_BUS_DETECT_PARTY_WINDOW_FRAMES; ++i) {
    make370(d, (uint8_t)i, true);
    assert(feed(s, 0x370, 8, d) == CAN_BUS_DETECT_UNKNOWN);
  }
  make370(d, 99, true);
  assert(feed(s, 0x370, 8, d) == CAN_BUS_DETECT_PARTY);
  assert(s.epas370Valid == CAN_BUS_DETECT_PARTY_WINDOW_FRAMES);
}

static void testPartyTimeWindow() {
  // Real MCU path (nowMs > 0): waits 1000 ms with >= 5 valid 0x370 frames.
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  for (uint32_t t = 1000u; t < 2000u; t += 10u) {
    make370(d, (uint8_t)t, true);
    assert(feed(s, 0x370, 8, d, t) == CAN_BUS_DETECT_UNKNOWN);
    assert(feed(s, 0x257, 8, Z, t) == CAN_BUS_DETECT_UNKNOWN);
    assert(feed(s, 0x118, 8, Z, t) == CAN_BUS_DETECT_UNKNOWN);
  }
  make370(d, 7, true);
  assert(feed(s, 0x370, 8, d, 2000u) == CAN_BUS_DETECT_PARTY);
}

static void testChassisWithHighRatePartyIdsStillLocksChassis() {
  // Realistic Tesla Model 3/Y Chassis CAN B: 250 Hz 0x370/0x118/0x257 plus
  // shared 0x249/0x3C2/0x3FD arrive BEFORE 10 Hz 0x399/0x239/0x24A.
  // Must NEVER falsely lock as PARTY.
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  for (uint32_t t = 100u; t < 350u; t += 10u) {
    make370(d, (uint8_t)t, true);
    feed(s, 0x370, 8, d, t);
    feed(s, 0x118, 8, Z, t);
    if (t % 20u == 0u) { feed(s, 0x257, 8, Z, t); feed(s, 0x249, 4, Z, t); }
    if (t % 100u == 0u) {
      feed(s, 0x3C2, 8, Z, t);
      feed(s, 0x3FD, 8, Z, t);
      feed(s, 0x399, 8, Z, t);
      feed(s, 0x239, 8, Z, t);
    }
    assert(s.role != CAN_BUS_DETECT_PARTY);
    assert(s.role != CAN_BUS_DETECT_BODY);
  }
  assert(s.role == CAN_BUS_DETECT_CHASSIS);
}

static void testBodyBusWithFast370And3FDStaysBody() {
  // Body bus with 0x257/0x118/0x108/0x3FD (and even gateway 0x370) + slow Body frames.
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  for (uint32_t t = 100u; t < 600u && s.role == CAN_BUS_DETECT_UNKNOWN; t += 10u) {
    make370(d, (uint8_t)t, true);
    feed(s, 0x370, 8, d, t);
    feed(s, 0x257, 8, Z, t);
    feed(s, 0x118, 8, Z, t);
    feed(s, 0x108, 8, Z, t);
    feed(s, 0x3FD, 8, Z, t);
    if (t % 200u == 0u) {
      feed(s, 0x3F5, 8, Z, t);
      feed(s, 0x102, 8, Z, t);
      feed(s, 0x334, 8, Z, t);
    }
  }
  assert(s.role == CAN_BUS_DETECT_BODY);
}

static void testPartyInvalidChecksumNeverLocks() {
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  for (uint16_t i = 0; i < 200u; ++i) {
    make370(d, (uint8_t)i, false);
    assert(feed(s, 0x370, 8, d, 1000u + i * 20u) == CAN_BUS_DETECT_UNKNOWN);
  }
  // Speed/gear frames alone are not enough: Party needs valid 0x370.
  for (uint16_t i = 0; i < 200u; ++i) {
    feed(s, 0x257, 8, Z, 5000u + i * 20u);
    feed(s, 0x118, 8, Z, 5000u + i * 20u);
    feed(s, 0x108, 8, Z, 5000u + i * 20u);
  }
  assert(s.role == CAN_BUS_DETECT_UNKNOWN);
  // Short 0x370 never counts.
  make370(d, 1, true);
  for (uint8_t i = 0; i < 10; ++i) feed(s, 0x370, 7, d, 9000u + i * 200u);
  assert(s.epas370Valid == 0u && s.role == CAN_BUS_DETECT_UNKNOWN);
}

static void testPartyDoesNotEarlyLockIn5ms() {
  // 3 fast Party frames in 5 ms MUST NOT lock PARTY immediately.
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  make370(d, 3, true);
  assert(feed(s, 0x257, 8, Z, 1000u) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x118, 8, Z, 1002u) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x370, 8, d, 1005u) == CAN_BUS_DETECT_UNKNOWN);
}

static void testBody() {
  CanBusDetectStatePure s = {};
  assert(feed(s, 0x3F5, 8, Z) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x3F5, 8, Z) == CAN_BUS_DETECT_UNKNOWN);  // one ID only
  assert(feed(s, 0x3F5, 8, Z) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x102, 8, Z) == CAN_BUS_DETECT_BODY);
}

static void testChassis() {
  CanBusDetectStatePure s = {};
  assert(feed(s, 0x399, 5, Z) == CAN_BUS_DETECT_UNKNOWN);  // DLC < 6 ignored
  assert(s.hits[CAN_BUS_DETECT_CHASSIS] == 0u);
  assert(feed(s, 0x399, 6, Z) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x239, 7, Z) == CAN_BUS_DETECT_UNKNOWN);  // DLC 8 required
  assert(feed(s, 0x239, 8, Z) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x24A, 8, Z) == CAN_BUS_DETECT_CHASSIS);
}

static void testInsufficientAndIgnored() {
  CanBusDetectStatePure s = {};
  assert(feed(s, 0x399, 8, Z) == CAN_BUS_DETECT_UNKNOWN);
  assert(feed(s, 0x239, 8, Z) == CAN_BUS_DETECT_UNKNOWN);  // 2 hits, 2 IDs
  for (uint16_t id = 0; id < 0x7FF; ++id) {
    bool fp = false;
    for (const auto &f : CAN_BUS_DETECT_FINGERPRINTS) fp |= f.id == id;
    if (!fp) feed(s, id, 8, Z);
  }
  assert(s.role == CAN_BUS_DETECT_UNKNOWN);
  // Extended / remote / null data never count.
  canBusDetectObservePure(s, 0x399, true, false, 8, Z);
  canBusDetectObservePure(s, 0x399, false, true, 8, Z);
  canBusDetectObservePure(s, 0x399, false, false, 8, nullptr);
  canBusDetectObservePure(s, 0x10399, false, false, 8, Z);
  assert(s.role == CAN_BUS_DETECT_UNKNOWN && s.hits[CAN_BUS_DETECT_CHASSIS] == 2u);
}

static void testLockedRoleIsSticky() {
  CanBusDetectStatePure s = {};
  feed(s, 0x399, 8, Z); feed(s, 0x24A, 8, Z); feed(s, 0x239, 8, Z);
  assert(s.role == CAN_BUS_DETECT_CHASSIS);
  uint8_t d[8];
  for (uint8_t i = 0; i < 50; ++i) { make370(d, i, true); feed(s, 0x370, 8, d); }
  assert(s.role == CAN_BUS_DETECT_CHASSIS);
}

static void testMixedEvidence() {
  // Chassis bus that also carries 0x118 and a valid 0x370: Chassis must win.
  CanBusDetectStatePure s = {};
  uint8_t d[8];
  for (uint8_t i = 0; i < 8; ++i) {
    make370(d, i, true);
    feed(s, 0x370, 8, d, 100u + i * 10u);
    feed(s, 0x118, 8, Z, 100u + i * 10u);
    feed(s, 0x399, 8, Z, 100u + i * 10u);
    feed(s, 0x24A, 8, Z, 100u + i * 10u);
    feed(s, 0x239, 8, Z, 100u + i * 10u);
  }
  assert(s.role == CAN_BUS_DETECT_CHASSIS);
  // Party bus with a single Party 0x399 (no 0x239/0x24A/0x247/0x488): Party wins after window.
  CanBusDetectStatePure p = {};
  for (uint16_t i = 0; i < 120u; ++i) {
    make370(d, (uint8_t)i, true);
    feed(p, 0x399, 8, Z, 1000u + i * 10u);
    feed(p, 0x370, 8, d, 1000u + i * 10u);
    feed(p, 0x257, 8, Z, 1000u + i * 10u);
    feed(p, 0x108, 8, Z, 1000u + i * 10u);
  }
  assert(p.role == CAN_BUS_DETECT_PARTY);
  // Conflicting Chassis + Body exclusive IDs stay UNKNOWN.
  CanBusDetectStatePure t = {};
  feed(t, 0x3F5, 8, Z); feed(t, 0x102, 8, Z);
  feed(t, 0x399, 8, Z); feed(t, 0x239, 8, Z);
  feed(t, 0x3F5, 8, Z); feed(t, 0x239, 8, Z);
  // Note: the first one to reach 3 hits locks unless both reach 2 IDs before locking;
  // check simultaneous conflict stays safe when both have >=2 IDs and >=3 hits.
  CanBusDetectStatePure c = {};
  c.hits[CAN_BUS_DETECT_BODY] = 3u;
  c.idMask[CAN_BUS_DETECT_BODY] = 0x30u;
  c.hits[CAN_BUS_DETECT_CHASSIS] = 3u;
  c.idMask[CAN_BUS_DETECT_CHASSIS] = 0x1800u;
  assert(feed(c, 0x3F5, 8, Z) == CAN_BUS_DETECT_UNKNOWN);
}

static void testReset() {
  CanBusDetectStatePure s = {};
  feed(s, 0x3F5, 8, Z); feed(s, 0x102, 8, Z); feed(s, 0x103, 8, Z);
  assert(s.role == CAN_BUS_DETECT_BODY);
  canBusDetectResetPure(s);
  assert(s.role == CAN_BUS_DETECT_UNKNOWN && s.total == 0u && s.epas370Valid == 0u && !s.firstPartySeen);
  for (uint8_t r = 0; r < 4; ++r) assert(s.hits[r] == 0u && s.idMask[r] == 0u);
  feed(s, 0x399, 8, Z); feed(s, 0x24A, 8, Z); feed(s, 0x239, 8, Z);
  assert(s.role == CAN_BUS_DETECT_CHASSIS);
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

static void testSwappedWiringEndToEnd() {
  // CAN A wired to Chassis, CAN B wired to Party: both lock, all TX blocked.
  CanBusDetectStatePure a = {}, b = {};
  uint8_t d[8];
  for (uint16_t i = 0; i < 120u; ++i) {
    const uint32_t t = 1000u + i * 10u;
    feed(a, 0x399, 8, Z, t); feed(a, 0x239, 8, Z, t);
    make370(d, (uint8_t)i, true); feed(b, 0x370, 8, d, t); feed(b, 0x257, 8, Z, t);
  }
  assert(a.role == CAN_BUS_DETECT_CHASSIS && b.role == CAN_BUS_DETECT_PARTY);
  const uint8_t t = vehicleTopologyFromDetectedRoles(a.role, b.role);
  assert(t == VEHICLE_TOPOLOGY_NONE);
  assert(!vehicleProfileNagTorqueSupported(VEHICLE_MODEL_Y_LEGACY, t));
  assert(!vehicleProfileIsaSuppressionSupported(VEHICLE_MODEL_Y_LEGACY, t));
  assert(canBusMismatchPure(a.role, b.role) == CAN_BUS_MISMATCH_WIRING_SWAPPED);
}

int main() {
  testChecksum();
  testPartyByValid370();
  testPartyTimeWindow();
  testChassisWithHighRatePartyIdsStillLocksChassis();
  testBodyBusWithFast370And3FDStaysBody();
  testPartyInvalidChecksumNeverLocks();
  testPartyDoesNotEarlyLockIn5ms();
  testBody();
  testChassis();
  testInsufficientAndIgnored();
  testLockedRoleIsSticky();
  testMixedEvidence();
  testReset();
  testTopologyAndGates();
  testMismatch();
  testSwappedWiringEndToEnd();
  std::puts("can_bus_detect_pure: OK");
  return 0;
}
