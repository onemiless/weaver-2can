#pragma once
#include <stdint.h>

// Passive CAN bus role detection. Classifies CAN A (MCP2515) and CAN B (TWAI)
// from received standard 11-bit DATA frames only; it never transmits.
// A role locks once per CAN epoch and stays locked until
// canBusDetectResetPure() (controller recovery / hard reinit).

enum CanBusDetectRolePure : uint8_t {
  CAN_BUS_DETECT_UNKNOWN = 0,
  CAN_BUS_DETECT_PARTY = 1,
  CAN_BUS_DETECT_BODY = 2,
  CAN_BUS_DETECT_CHASSIS = 3
};

enum CanBusMismatchPure : uint8_t {
  CAN_BUS_MISMATCH_NONE = 0,
  CAN_BUS_MISMATCH_CAN_A_BODY = 1,
  CAN_BUS_MISMATCH_WIRING_SWAPPED = 2,
  CAN_BUS_MISMATCH_CAN_A_DETECTING = 3,
  CAN_BUS_MISMATCH_CAN_B_DETECTING = 4
};

static constexpr uint8_t CAN_BUS_DETECT_MIN_HITS = 3u;
static constexpr uint8_t CAN_BUS_DETECT_MIN_IDS = 2u;
static constexpr uint8_t CAN_BUS_DETECT_MIN_EPAS370 = 5u;
// Some IDs (0x118, 0x3FD, 0x3C2, a Party 0x399) appear on more than one bus.
// With mixed evidence (or 0x370 as the only Party ID), decide only after this
// many matching frames.
static constexpr uint16_t CAN_BUS_DETECT_MIXED_MIN_FRAMES = 24u;

struct CanBusDetectFingerprintPure {
  uint16_t id;
  uint8_t role;
  uint8_t minDlc;
};

// Party 0x370 is handled separately because it also needs a valid checksum.
static constexpr CanBusDetectFingerprintPure CAN_BUS_DETECT_FINGERPRINTS[] = {
  {0x370u, CAN_BUS_DETECT_PARTY, 8u},   // EPAS steering torque (checksum)
  {0x257u, CAN_BUS_DETECT_PARTY, 8u},   // DI vehicle speed
  {0x108u, CAN_BUS_DETECT_PARTY, 8u},   // DI torque
  {0x118u, CAN_BUS_DETECT_PARTY, 8u},   // DI system status / gear
  {0x3F5u, CAN_BUS_DETECT_BODY, 1u},    // lighting
  {0x102u, CAN_BUS_DETECT_BODY, 1u},    // doors left
  {0x103u, CAN_BUS_DETECT_BODY, 1u},    // doors right
  {0x334u, CAN_BUS_DETECT_BODY, 1u},    // powertrain UI
  {0x332u, CAN_BUS_DETECT_BODY, 1u},    // BMS brick min/max
  {0x312u, CAN_BUS_DETECT_BODY, 1u},    // BMS thermal
  {0x3A1u, CAN_BUS_DETECT_BODY, 1u},    // BMS thermal
  {0x249u, CAN_BUS_DETECT_BODY, 1u},    // left stalk
  {0x3C2u, CAN_BUS_DETECT_BODY, 1u},    // VCLEFT switch
  {0x399u, CAN_BUS_DETECT_CHASSIS, 6u}, // DAS status
  {0x3FDu, CAN_BUS_DETECT_CHASSIS, 8u}, // UI driver assist control
  {0x239u, CAN_BUS_DETECT_CHASSIS, 8u}, // DAS lanes
  {0x24Au, CAN_BUS_DETECT_CHASSIS, 8u}  // DAS visual debug
};
static constexpr uint8_t CAN_BUS_DETECT_FINGERPRINT_COUNT =
    (uint8_t)(sizeof(CAN_BUS_DETECT_FINGERPRINTS) /
              sizeof(CAN_BUS_DETECT_FINGERPRINTS[0]));
static_assert(CAN_BUS_DETECT_FINGERPRINT_COUNT <= 32u, "idMask is 32-bit");

struct CanBusDetectStatePure {
  uint8_t role;        // locked CanBusDetectRolePure
  uint16_t hits[4];    // matching frames per role (saturating)
  uint32_t idMask[4];  // distinct fingerprint entries per role
  uint16_t epas370Valid;
  uint16_t total;      // matching frames, all roles (saturating)
};

static inline void canBusDetectResetPure(CanBusDetectStatePure &s) {
  s = CanBusDetectStatePure{};
}

static inline bool canBusDetectEpas370ChecksumPure(const uint8_t *data,
                                                   uint8_t dlc) {
  if (!data || dlc < 8u) return false;
  uint16_t sum = 0x73u;
  for (uint8_t i = 0; i < 7u; ++i) sum = (uint16_t)(sum + data[i]);
  return (uint8_t)(sum & 0xFFu) == data[7];
}

static inline uint8_t canBusDetectPopcountPure(uint32_t v) {
  uint8_t n = 0;
  while (v) { v &= v - 1u; ++n; }
  return n;
}

static inline bool canBusDetectRoleQualifiedPure(const CanBusDetectStatePure &s,
                                                 uint8_t role) {
  const bool generic = s.hits[role] >= CAN_BUS_DETECT_MIN_HITS &&
      canBusDetectPopcountPure(s.idMask[role]) >= CAN_BUS_DETECT_MIN_IDS;
  // Party must have carried at least one checksum-valid EPAS 0x370: Mode H
  // injects 0x370, and 0x257/0x118 also appear on other buses.
  if (role == CAN_BUS_DETECT_PARTY)
    return s.epas370Valid >= CAN_BUS_DETECT_MIN_EPAS370 ||
           (generic && s.epas370Valid >= 1u);
  return generic;
}

// Observe one frame. Returns the (possibly newly) locked role.
static inline uint8_t canBusDetectObservePure(CanBusDetectStatePure &s,
                                              uint32_t id, bool extended,
                                              bool remote, uint8_t dlc,
                                              const uint8_t *data) {
  if (s.role != CAN_BUS_DETECT_UNKNOWN) return s.role;
  if (extended || remote || id > 0x7FFu || !data) return s.role;
  for (uint8_t i = 0; i < CAN_BUS_DETECT_FINGERPRINT_COUNT; ++i) {
    const CanBusDetectFingerprintPure &fp = CAN_BUS_DETECT_FINGERPRINTS[i];
    if (fp.id != id) continue;
    if (dlc < fp.minDlc) return s.role;
    if (fp.id == 0x370u) {
      if (!canBusDetectEpas370ChecksumPure(data, dlc)) return s.role;
      if (s.epas370Valid < 0xFFFFu) s.epas370Valid++;
    }
    if (s.hits[fp.role] < 0xFFFFu) s.hits[fp.role]++;
    s.idMask[fp.role] |= (1UL << i);
    if (s.total < 0xFFFFu) s.total++;
    break;
  }
  // Clean bus (one role seen): lock as soon as it qualifies. Mixed evidence:
  // after enough frames, lock the qualified role with strictly the most
  // distinct IDs; a tie keeps the bus UNKNOWN (TX stays blocked).
  uint8_t rolesSeen = 0;
  for (uint8_t r = CAN_BUS_DETECT_PARTY; r <= CAN_BUS_DETECT_CHASSIS; ++r)
    if (s.hits[r]) ++rolesSeen;
  if (rolesSeen > 1u && s.total < CAN_BUS_DETECT_MIXED_MIN_FRAMES) return s.role;
  uint8_t best = CAN_BUS_DETECT_UNKNOWN, bestIds = 0;
  bool tie = false;
  for (uint8_t r = CAN_BUS_DETECT_PARTY; r <= CAN_BUS_DETECT_CHASSIS; ++r) {
    if (!canBusDetectRoleQualifiedPure(s, r)) continue;
    const uint8_t ids = canBusDetectPopcountPure(s.idMask[r]);
    if (best == CAN_BUS_DETECT_UNKNOWN || ids > bestIds) {
      best = r; bestIds = ids; tie = false;
    } else if (ids == bestIds) {
      tie = true;
    }
  }
  // Mixed evidence also needs the winner to out-number every other role.
  if (rolesSeen > 1u && best != CAN_BUS_DETECT_UNKNOWN)
    for (uint8_t r = CAN_BUS_DETECT_PARTY; r <= CAN_BUS_DETECT_CHASSIS; ++r)
      if (r != best && canBusDetectPopcountPure(s.idMask[r]) >= bestIds) tie = true;
  // 0x370 alone (one distinct ID) also waits for the window: it can outpace
  // slower Body/Chassis frames, and a false Party lock would arm Mode H TX.
  if (best == CAN_BUS_DETECT_PARTY && bestIds < CAN_BUS_DETECT_MIN_IDS &&
      s.total < CAN_BUS_DETECT_MIXED_MIN_FRAMES) return s.role;
  if (best != CAN_BUS_DETECT_UNKNOWN && !tie) s.role = best;
  return s.role;
}

static inline const char *canBusDetectRoleNamePure(uint8_t role) {
  switch (role) {
    case CAN_BUS_DETECT_PARTY: return "PARTY";
    case CAN_BUS_DETECT_BODY: return "BODY";
    case CAN_BUS_DETECT_CHASSIS: return "CHASSIS";
    default: return "UNKNOWN";
  }
}

// Mode H injects 0x370 on CAN A and takes its AP gate from 0x399 on CAN B.
static inline bool canBusModeHReadyPure(uint8_t canA, uint8_t canB) {
  return canA == CAN_BUS_DETECT_PARTY && canB == CAN_BUS_DETECT_CHASSIS;
}

static inline uint8_t canBusMismatchPure(uint8_t canA, uint8_t canB) {
  if (canBusModeHReadyPure(canA, canB)) return CAN_BUS_MISMATCH_NONE;
  if (canA == CAN_BUS_DETECT_CHASSIS || canB == CAN_BUS_DETECT_PARTY ||
      canB == CAN_BUS_DETECT_BODY)
    return CAN_BUS_MISMATCH_WIRING_SWAPPED;
  if (canA == CAN_BUS_DETECT_BODY) return CAN_BUS_MISMATCH_CAN_A_BODY;
  if (canA == CAN_BUS_DETECT_UNKNOWN) return CAN_BUS_MISMATCH_CAN_A_DETECTING;
  return CAN_BUS_MISMATCH_CAN_B_DETECTING;
}

static inline const char *canBusMismatchNamePure(uint8_t reason) {
  switch (reason) {
    case CAN_BUS_MISMATCH_NONE: return "NONE";
    case CAN_BUS_MISMATCH_CAN_A_BODY: return "CAN_A_BODY";
    case CAN_BUS_MISMATCH_WIRING_SWAPPED: return "WIRING_SWAPPED";
    case CAN_BUS_MISMATCH_CAN_A_DETECTING: return "CAN_A_DETECTING";
    default: return "CAN_B_DETECTING";
  }
}
