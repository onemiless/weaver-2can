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
// Party CAN shares 0x370/0x257/0x118/0x108 with Chassis/Body at 100-250 Hz,
// while Chassis-exclusive (0x239/0x24A/0x247/0x399/0x488) and Body-exclusive
// (0x3F5/0x102/0x103/0x334/0x332/0x312/0x3A1) frames arrive at 1-10 Hz.
// Never lock PARTY until a real observation window has elapsed with zero
// competing Chassis/Body qualification.
static constexpr uint32_t CAN_BUS_DETECT_PARTY_WINDOW_MS = 1000u;
static constexpr uint16_t CAN_BUS_DETECT_PARTY_WINDOW_FRAMES = 120u;

struct CanBusDetectFingerprintPure {
  uint16_t id;
  uint8_t role;
  uint8_t minDlc;
};

// Fingerprints use bus-exclusive IDs for CHASSIS and BODY so shared IDs
// (0x3FD on Body+Chassis; 0x249/0x3C2 on Body+Chassis; 0x370/0x257/0x118 on
// Party+Chassis/Body) cannot cause a premature misclassification at boot.
static constexpr CanBusDetectFingerprintPure CAN_BUS_DETECT_FINGERPRINTS[] = {
  {0x370u, CAN_BUS_DETECT_PARTY, 8u},   // EPAS steering torque (checksum)
  {0x257u, CAN_BUS_DETECT_PARTY, 8u},   // DI vehicle speed
  {0x108u, CAN_BUS_DETECT_PARTY, 8u},   // DI torque
  {0x118u, CAN_BUS_DETECT_PARTY, 8u},   // DI system status / gear
  {0x3F5u, CAN_BUS_DETECT_BODY, 1u},    // VCFRONT lighting (Body-only)
  {0x102u, CAN_BUS_DETECT_BODY, 1u},    // VCLEFT doors (Body-only)
  {0x103u, CAN_BUS_DETECT_BODY, 1u},    // VCRIGHT doors (Body-only)
  {0x334u, CAN_BUS_DETECT_BODY, 1u},    // UI powertrain (Body-only)
  {0x332u, CAN_BUS_DETECT_BODY, 1u},    // BMS brick min/max (Body-only)
  {0x312u, CAN_BUS_DETECT_BODY, 1u},    // BMS thermal (Body-only)
  {0x3A1u, CAN_BUS_DETECT_BODY, 1u},    // VCFRONT thermal (Body-only)
  {0x399u, CAN_BUS_DETECT_CHASSIS, 6u}, // DAS status (Chassis)
  {0x239u, CAN_BUS_DETECT_CHASSIS, 8u}, // DAS lanes (Chassis-only)
  {0x24Au, CAN_BUS_DETECT_CHASSIS, 8u}, // DAS visual debug (Chassis-only)
  {0x247u, CAN_BUS_DETECT_CHASSIS, 8u}, // DAS autopilot debug (Chassis-only)
  {0x488u, CAN_BUS_DETECT_CHASSIS, 4u}  // DAS steering control (Chassis-only)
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
  uint32_t firstPartyMs;
  bool firstPartySeen;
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
  // Party must carry checksum-valid EPAS 0x370 frames (Mode H injects 0x370).
  if (role == CAN_BUS_DETECT_PARTY)
    return s.epas370Valid >= CAN_BUS_DETECT_MIN_EPAS370;
  return generic;
}

// Observe one frame. Returns the (possibly newly) locked role.
// Pass nowMs (e.g. millis()) on MCU; when nowMs == 0 in frame-only tests,
// Party uses the frame-count window (CAN_BUS_DETECT_PARTY_WINDOW_FRAMES).
static inline uint8_t canBusDetectObservePure(CanBusDetectStatePure &s,
                                              uint32_t id, bool extended,
                                              bool remote, uint8_t dlc,
                                              const uint8_t *data,
                                              uint32_t nowMs = 0u) {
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
    if (fp.role == CAN_BUS_DETECT_PARTY && !s.firstPartySeen && nowMs != 0u) {
      s.firstPartyMs = nowMs;
      s.firstPartySeen = true;
    }
    if (s.hits[fp.role] < 0xFFFFu) s.hits[fp.role]++;
    s.idMask[fp.role] |= (1UL << i);
    if (s.total < 0xFFFFu) s.total++;
    break;
  }

  // Tier 1: Exclusive CHASSIS markers (DAS lanes/visual/debug/steering/status).
  // Real Chassis CAN also carries 0x370/0x257/0x118, so Chassis ALWAYS takes
  // precedence over Party once >= 2 distinct Chassis IDs and >= 3 hits arrive.
  const bool chassisQualified =
      canBusDetectRoleQualifiedPure(s, CAN_BUS_DETECT_CHASSIS);
  const bool bodyQualified =
      canBusDetectRoleQualifiedPure(s, CAN_BUS_DETECT_BODY);
  if (chassisQualified && !bodyQualified) {
    s.role = CAN_BUS_DETECT_CHASSIS;
    return s.role;
  }
  // Tier 2: Exclusive BODY markers (VCFRONT/VCLEFT/VCRIGHT/BMS/UI powertrain).
  // Real Body CAN also carries 0x257/0x118/0x108/0x3FD, so Body takes
  // precedence over Party when no Chassis-exclusive IDs have qualified.
  if (bodyQualified && !chassisQualified &&
      canBusDetectPopcountPure(s.idMask[CAN_BUS_DETECT_CHASSIS]) < CAN_BUS_DETECT_MIN_IDS) {
    s.role = CAN_BUS_DETECT_BODY;
    return s.role;
  }
  // Conflicting Chassis + Body exclusive IDs stay UNKNOWN (fail-closed).
  if (chassisQualified && bodyQualified) return s.role;

  // Tier 3: PARTY requires checksum-valid 0x370 AND a full observation window
  // during which neither Chassis nor Body exclusive markers qualified.
  if (canBusDetectRoleQualifiedPure(s, CAN_BUS_DETECT_PARTY) &&
      s.hits[CAN_BUS_DETECT_BODY] == 0u) {
    const bool timeElapsed = s.firstPartySeen &&
        (uint32_t)(nowMs - s.firstPartyMs) >= CAN_BUS_DETECT_PARTY_WINDOW_MS;
    const bool frameWindowElapsed =
        !s.firstPartySeen && s.hits[CAN_BUS_DETECT_PARTY] >= CAN_BUS_DETECT_PARTY_WINDOW_FRAMES;
    if (timeElapsed || frameWindowElapsed) {
      s.role = CAN_BUS_DETECT_PARTY;
    }
  }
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
