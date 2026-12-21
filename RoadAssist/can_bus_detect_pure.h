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

static constexpr uint32_t CAN_BUS_DETECT_WINDOW_MS = 3000;
static constexpr uint8_t CAN_BUS_DETECT_MIN_EPAS370 = 5;

struct CanBusDetectFingerprintPure {
  uint16_t id;
  uint8_t role;
  uint8_t dlc;
};

// Model Y 2026.26.6.5 DBC, checked against both wiring captures.
// 0x102/103/488 occur on multiple buses. VEH also has 0x24A/1 and 0x399/3.
static constexpr CanBusDetectFingerprintPure CAN_BUS_DETECT_FINGERPRINTS[] = {
  {0x104, CAN_BUS_DETECT_PARTY, 7},
  {0x222, CAN_BUS_DETECT_PARTY, 8},
  {0x248, CAN_BUS_DETECT_PARTY, 3},
  {0x30A, CAN_BUS_DETECT_PARTY, 8},
  {0x132, CAN_BUS_DETECT_BODY, 6},
  {0x243, CAN_BUS_DETECT_BODY, 8},
  {0x2C1, CAN_BUS_DETECT_BODY, 8},
  {0x3A1, CAN_BUS_DETECT_BODY, 8},
  {0x239, CAN_BUS_DETECT_CHASSIS, 8},
  {0x247, CAN_BUS_DETECT_CHASSIS, 8},
  {0x24A, CAN_BUS_DETECT_CHASSIS, 8},
  {0x259, CAN_BUS_DETECT_CHASSIS, 8},
};

struct CanBusDetectStatePure {
  uint32_t startMs;
  uint16_t seen;
  uint16_t repeated;
  uint8_t votes[4];
  uint32_t epas370Valid;
  uint32_t epas370BadChecksum;
  uint32_t epas370BadDlc;
  uint32_t lastValid370Ms;
  uint8_t role;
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

static inline uint8_t canBusDetectObservePure(CanBusDetectStatePure &s,
                                              uint32_t id, bool extended,
                                              bool remote, uint8_t dlc,
                                              const uint8_t *data, uint32_t nowMs) {
  if (extended || remote || id > 0x7FFu || !data) return s.role;
  // EPAS can wake after the bus fingerprint has already locked.
  if (id == 0x370) {
    if (dlc != 8) ++s.epas370BadDlc;
    else if (!canBusDetectEpas370ChecksumPure(data, dlc)) ++s.epas370BadChecksum;
    else {
      ++s.epas370Valid;
      s.lastValid370Ms = nowMs;
    }
  }
  if (s.role) return s.role;

  uint16_t bit = 1;
  for (const auto &fp : CAN_BUS_DETECT_FINGERPRINTS) {
    if (fp.id == id && fp.dlc == dlc) {
      if (!s.seen) s.startMs = nowMs;
      if ((s.seen & bit) && !(s.repeated & bit)) {
        s.repeated |= bit;
        ++s.votes[fp.role];
      }
      s.seen |= bit;
      break;
    }
    bit <<= 1;
  }
  if (!s.seen || nowMs - s.startMs < CAN_BUS_DETECT_WINDOW_MS) return s.role;

  // Each vote requires two receptions of the same ID/DLC. Mixed buses fail closed.
  uint8_t candidate = CAN_BUS_DETECT_UNKNOWN;
  for (uint8_t role = CAN_BUS_DETECT_PARTY; role <= CAN_BUS_DETECT_CHASSIS; ++role) {
    if (!s.votes[role]) continue;
    if (candidate || s.votes[role] < 3) return CAN_BUS_DETECT_UNKNOWN;
    candidate = role;
  }
  s.role = candidate;
  return s.role;
}

static inline uint8_t canBusControlRolePure(const CanBusDetectStatePure &s) {
  // Passive Party identification alone is insufficient for the torque path.
  if (s.role == CAN_BUS_DETECT_PARTY && s.epas370Valid < CAN_BUS_DETECT_MIN_EPAS370)
    return CAN_BUS_DETECT_UNKNOWN;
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
