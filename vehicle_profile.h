#pragma once
#include <stdint.h>
#include "can_bus_detect_pure.h"

enum VehicleProfileId : uint8_t {
  VEHICLE_PROFILE_NONE = 0,
  // 1 and 6 were retired profiles; keep stored IDs stable.
  VEHICLE_MODEL_Y_JUNIPER = 2,
  VEHICLE_MODEL_Y_LEGACY = 3,
  VEHICLE_MODEL_3_HIGHLAND = 4,
  VEHICLE_MODEL_3_LEGACY = 5
};

enum VehicleCanTopology : uint8_t {
  VEHICLE_TOPOLOGY_NONE = 0,
  // 1 was a retired topology; keep stored IDs stable.
  VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS = 2,
  VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS = 3,
  // CAN B confirmed Chassis; CAN A not (yet) confirmed Party or Body. Only
  // Chassis CAN B features run; nothing is transmitted on CAN A.
  VEHICLE_TOPOLOGY_CHASSIS_ONLY = 4
};

// Effective topology derived from passively detected bus roles.
static inline uint8_t vehicleTopologyFromDetectedRoles(uint8_t canA, uint8_t canB) {
  if (canB != CAN_BUS_DETECT_CHASSIS) return VEHICLE_TOPOLOGY_NONE;
  if (canA == CAN_BUS_DETECT_PARTY) return VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS;
  if (canA == CAN_BUS_DETECT_BODY) return VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
  return VEHICLE_TOPOLOGY_CHASSIS_ONLY;
}

enum TurnSignalVariant : uint8_t {
  TURN_SIGNAL_UNSET = 0,
  TURN_SIGNAL_STALK = 1,
  TURN_SIGNAL_STALKLESS = 2
};

struct VehicleProfileSpec {
  VehicleProfileId id;
  const char *name;
  VehicleCanTopology defaultTopology;
  TurnSignalVariant defaultTurn;
};

static inline const VehicleProfileSpec *vehicleProfileSpec(uint8_t id) {
  static const VehicleProfileSpec specs[] = {
    {VEHICLE_MODEL_Y_JUNIPER, "Model Y Juniper", VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS, TURN_SIGNAL_STALK},
    {VEHICLE_MODEL_Y_LEGACY, "Model Y Legacy", VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS, TURN_SIGNAL_STALK},
    {VEHICLE_MODEL_3_HIGHLAND, "Model 3 Highland", VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS, TURN_SIGNAL_UNSET},
    {VEHICLE_MODEL_3_LEGACY, "Model 3 Legacy", VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS, TURN_SIGNAL_STALK}
  };
  for (const auto &s : specs) if ((uint8_t)s.id == id) return &s;
  return nullptr;
}

static inline bool vehicleProfileValid(uint8_t id) {
  return vehicleProfileSpec(id) != nullptr;
}

static inline VehicleCanTopology vehicleProfileDefaultTopology(uint8_t id) {
  const VehicleProfileSpec *s = vehicleProfileSpec(id);
  return s ? s->defaultTopology : VEHICLE_TOPOLOGY_NONE;
}

static inline bool vehicleProfileTopologyValid(uint8_t id, uint8_t topology) {
  if (!vehicleProfileValid(id)) return false;
  return topology == VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS ||
         topology == VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS ||
         topology == VEHICLE_TOPOLOGY_CHASSIS_ONLY;
}

// Compatibility helper: this is the legacy/default topology for a model, not
// the selected runtime topology. Runtime code should use activeVehicleTopology.

static inline TurnSignalVariant vehicleProfileDefaultTurn(uint8_t id) {
  const VehicleProfileSpec *s = vehicleProfileSpec(id);
  return s ? s->defaultTurn : TURN_SIGNAL_UNSET;
}

static inline bool vehicleProfileCanAIsParty(uint8_t id, uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology) &&
         topology == VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS;
}

static inline bool vehicleProfileCanAIsBody(uint8_t id, uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology) &&
         topology == VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
}

static inline bool vehicleProfileCanBIsChassis(uint8_t id, uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology);
}

static inline bool vehicleProfileCanAKnown(uint8_t id, uint8_t topology) {
  return vehicleProfileCanAIsParty(id, topology) ||
         vehicleProfileCanAIsBody(id, topology);
}

static inline bool vehicleProfileNagTorqueSupported(uint8_t id, uint8_t topology) {
  return vehicleProfileCanAIsParty(id, topology);
}

// ISA owns a fixed DAS_status route on Chassis CAN B, independent of CAN A.
static inline bool vehicleProfileIsaSuppressionSupported(uint8_t id,
                                                          uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology);
}

// Disable Driver Monitoring clears 0x3FD mux1 bit43 on Chassis CAN B.
static inline bool vehicleProfileDmsNagSupported(uint8_t id, uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology);
}

static inline bool vehicleProfileBodyControlsSupported(uint8_t id, uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology) &&
         topology == VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
}

// ---------------------------------------------------------------------------
// Vehicle/Body (VH) bus resolver.
//
// Standard 3/Y protocol.
// This bus carries every frame the battery-preheat feature needs:
//   0x082 UI_tripPlanning   (RX source frame / TX target)
//   0x212 BMS_status        (bmsSeen, precondition flags)
//   0x241 VCFRONT_coolant   (battery coolant flow + flow reason)
//   0x252 BMS_powerAvailable(max stationary heat power)
//   0x2E1 VCFRONT_status    (isActiveHeatingBattery, mux 0)
//   0x332 BattBrickMinMax   (pack temperature min/max, mux 0)
//
// BODY == VEHICLE == VH: one bus, three names. PARTY is a different bus and
// never carries these frames. The physical channel therefore depends on the
// topology:
//   STANDARD_BODY_CHASSIS  -> Vehicle/Body is CAN A   (MCP2515)
//   STANDARD_PARTY_CHASSIS -> no Vehicle/Body path at all
//
static inline bool vehicleProfileVehicleBusSupported(uint8_t id, uint8_t topology) {
  return vehicleProfileCanAIsBody(id, topology);
}

static inline bool vehicleProfileVehicleBusOnCanA(uint8_t id, uint8_t topology) {
  return vehicleProfileTopologyValid(id, topology) &&
         topology == VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
}

// Battery preheat needs the Vehicle/Body bus for both its RX source frame and
// its TX path, so it is unavailable on
// Party+Chassis, which has no Vehicle/Body path.
static inline bool vehicleProfilePreheatSupported(uint8_t id, uint8_t topology) {
  return vehicleProfileVehicleBusSupported(id, topology);
}


// On Standard Party+Chassis, NAG injection is on CAN A but the AP gate is
// supplied by Chassis CAN B (0x399/921). A CAN B recovery therefore must
// invalidate the latched NAG AP authorization before TX can resume.
static inline bool vehicleProfileNagGateDependsOnCanB(uint8_t id, uint8_t topology) {
  return vehicleProfileNagTorqueSupported(id, topology);
}

static inline bool vehicleProfileTurnValid(uint8_t id, uint8_t topology, uint8_t turn) {
  if (!vehicleProfileTopologyValid(id, topology)) return false;
  if (topology != VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS)
    return turn == TURN_SIGNAL_UNSET;
  if (id == VEHICLE_MODEL_3_HIGHLAND)
    return turn == TURN_SIGNAL_STALK || turn == TURN_SIGNAL_STALKLESS;
  return turn == TURN_SIGNAL_STALK;
}

static inline TurnSignalVariant vehicleProfileResolvedTurn(uint8_t id, uint8_t topology, uint8_t storedTurn) {
  if (!vehicleProfileTopologyValid(id, topology)) return TURN_SIGNAL_UNSET;
  if (topology != VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS) return TURN_SIGNAL_UNSET;
  if (id == VEHICLE_MODEL_3_HIGHLAND)
    return vehicleProfileTurnValid(id, topology, storedTurn) ? (TurnSignalVariant)storedTurn : TURN_SIGNAL_UNSET;
  return TURN_SIGNAL_STALK;
}

static inline const char *vehicleProfileName(uint8_t id) {
  const VehicleProfileSpec *s = vehicleProfileSpec(id);
  return s ? s->name : "UNSET";
}


static inline const char *vehicleProfileTopologyName(uint8_t topology) {
  switch (topology) {
    case VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS: return "BODY + CHASSIS";
    case VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS: return "PARTY + CHASSIS";
    case VEHICLE_TOPOLOGY_CHASSIS_ONLY: return "DETECTING + CHASSIS";
    default: return "DISABLED";
  }
}

static inline const char *vehicleProfileCanAName(uint8_t id, uint8_t topology) {
  if (vehicleProfileCanAIsParty(id, topology)) return "PARTY";
  if (vehicleProfileCanAIsBody(id, topology)) return "BODY";
  return "DISABLED";
}

static inline const char *vehicleProfileCanBName(uint8_t id, uint8_t topology) {
  if (!vehicleProfileTopologyValid(id, topology)) return "DISABLED";
  return "CHASSIS";
}

static inline const char *turnSignalVariantName(uint8_t turn) {
  switch (turn) {
    case TURN_SIGNAL_STALK: return "STALK";
    case TURN_SIGNAL_STALKLESS: return "STALKLESS";
    default: return "N/A";
  }
}

#ifdef ARDUINO
#include "nvs_checked.h"
static constexpr const char *VEHICLE_PROFILE_NAMESPACE = "v3profile";
static constexpr const char *VEHICLE_PROFILE_KEY = "profile";
static constexpr const char *VEHICLE_UNIVERSAL_INIT_KEY = "univInit";
static constexpr const char *VEHICLE_MIGRATION_NOTICE_KEY = "migNotice";

// Standard 3/Y by default. A valid stored legacy profile ID is only shown;
// bus roles (and therefore every feature gate) come from passive detection.
static volatile uint8_t activeVehicleProfile = VEHICLE_MODEL_Y_LEGACY;
static volatile uint8_t activeTurnSignalVariant = TURN_SIGNAL_STALK;
static volatile bool vehicleProfileNvsError = false;

// Each detector is written only by its own CAN task; readers take a byte copy.
static CanBusDetectStatePure canADetect = {};
static portMUX_TYPE epas370Mux = portMUX_INITIALIZER_UNLOCKED;
static CanBusDetectStatePure canBDetect = {};
static volatile uint8_t canAControlRole = CAN_BUS_DETECT_UNKNOWN;
static volatile uint8_t canADetectedRole = CAN_BUS_DETECT_UNKNOWN;
static volatile uint8_t canBDetectedRole = CAN_BUS_DETECT_UNKNOWN;

static inline void canADetectObserve(uint32_t id, uint8_t dlc, const uint8_t *data) {
  if (canADetectedRole != CAN_BUS_DETECT_UNKNOWN && id != 0x370) return;
  const uint32_t now = (uint32_t)millis();
  if (id == 0x370) portENTER_CRITICAL(&epas370Mux);
  canADetectedRole = canBusDetectObservePure(canADetect, id, false, false, dlc, data, now);
  if (canADetectedRole && !canAControlRole) canAControlRole = canBusControlRolePure(canADetect);
  if (id == 0x370) portEXIT_CRITICAL(&epas370Mux);
}

static inline void canBDetectObserve(uint32_t id, uint8_t dlc, const uint8_t *data) {
  if (canBDetectedRole != CAN_BUS_DETECT_UNKNOWN) return;
  const uint32_t now = (uint32_t)millis();
  canBDetectedRole = canBusDetectObservePure(canBDetect, id, false, false, dlc, data, now);
}

// Called with the owning CAN task parked or from that task (recovery).
static inline void canADetectReset() {
  canAControlRole = CAN_BUS_DETECT_UNKNOWN;
  canADetectedRole = CAN_BUS_DETECT_UNKNOWN;
  portENTER_CRITICAL(&epas370Mux);
  canBusDetectResetPure(canADetect);
  portEXIT_CRITICAL(&epas370Mux);
}

static inline void canBDetectReset() {
  canBDetectedRole = CAN_BUS_DETECT_UNKNOWN;
  canBusDetectResetPure(canBDetect);
}

static inline uint8_t activeVehicleTopology() {
  return vehicleTopologyFromDetectedRoles(canAControlRole, canBDetectedRole);
}

static inline uint16_t activeAutopilotControlId() {
  return 0x3FDu;
}

static inline bool activeCanAIsParty() {
  return vehicleProfileCanAIsParty(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeCanAIsBody() {
  return vehicleProfileCanAIsBody(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeCanBIsChassis() {
  return vehicleProfileCanBIsChassis(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfileNagTorqueSupported() {
  return vehicleProfileNagTorqueSupported(
      activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfileIsaSuppressionSupported() {
  return vehicleProfileIsaSuppressionSupported(
      activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfileBodyControlsSupported() {
  return vehicleProfileBodyControlsSupported(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfilePreheatSupported() {
  return vehicleProfilePreheatSupported(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfileVehicleBusOnCanA() {
  return vehicleProfileVehicleBusOnCanA(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfileNagGateDependsOnCanB() {
  return vehicleProfileNagGateDependsOnCanB(activeVehicleProfile, activeVehicleTopology());
}

static inline bool activeProfileDmsNagSupported() {
  return vehicleProfileDmsNagSupported(activeVehicleProfile, activeVehicleTopology());
}

static inline const char *activeProfileCanAName() {
  return canBusDetectRoleNamePure(canADetectedRole);
}

static inline const char *activeProfileCanBName() {
  return canBusDetectRoleNamePure(canBDetectedRole);
}

static bool vehicleProfileWriteBootstrapMarker(bool migrationNotice) {
  Preferences p;
  if (!p.begin(VEHICLE_PROFILE_NAMESPACE, false)) return false;
  const bool ok1 = p.putBool(VEHICLE_UNIVERSAL_INIT_KEY, true) > 0;
  const bool ok2 = p.putBool(VEHICLE_MIGRATION_NOTICE_KEY, migrationNotice) > 0;
  p.end();
  return ok1 && ok2;
}

#endif
