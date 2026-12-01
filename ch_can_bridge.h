#pragma once
#include "ch_can_bridge_pure.h"

struct ChCanBridgePacket {
  uint8_t bytes[CH_CAN_BRIDGE_PACKET_SIZE];
};

enum ChCanBridgeConfigResult : uint8_t {
  CH_CAN_BRIDGE_CONFIG_OK = 0,
  CH_CAN_BRIDGE_CONFIG_INVALID,
  CH_CAN_BRIDGE_CONFIG_DUPLICATE,
  CH_CAN_BRIDGE_CONFIG_FULL,
  CH_CAN_BRIDGE_CONFIG_NOT_FOUND,
  CH_CAN_BRIDGE_CONFIG_SAVE_FAILED
};

static portMUX_TYPE chCanBridgeMux = portMUX_INITIALIZER_UNLOCKED;
static char chCanBridgeName[CH_CAN_BRIDGE_NAME_MAX + 1] = "T2CAN-CH";
static volatile bool chCanBridgeEnabled = false;
static uint32_t chCanBridgeIds[CH_CAN_BRIDGE_MAX_IDS] = {};
static volatile uint32_t chCanBridgeEnabledMask = 0;
static volatile uint8_t chCanBridgeIdCount = 0;
static volatile uint32_t chCanBridgeSentCount = 0;
static volatile uint32_t chCanBridgeDroppedCount = 0;
static ChCanBridgeObservedEntry chCanBridgeObserved[CH_CAN_BRIDGE_MAX_OBSERVED] = {};
static volatile uint8_t chCanBridgeObservedCount = 0;
static volatile uint32_t chCanBridgeObservedOverflowCount = 0;
static QueueHandle_t chCanBridgeQueue = nullptr;
static constexpr uint16_t CH_CAN_BRIDGE_QUEUE_LENGTH = 256u;

static bool chCanBridgeSaveConfig() {
  char name[CH_CAN_BRIDGE_NAME_MAX + 1];
  uint32_t ids[CH_CAN_BRIDGE_MAX_IDS] = {};
  uint32_t mask;
  uint8_t count;
  bool enabled;
  portENTER_CRITICAL(&chCanBridgeMux);
  strncpy(name, chCanBridgeName, sizeof(name) - 1);
  name[sizeof(name) - 1] = '\0';
  memcpy(ids, chCanBridgeIds, sizeof(ids));
  mask = chCanBridgeEnabledMask;
  count = chCanBridgeIdCount;
  enabled = chCanBridgeEnabled;
  portEXIT_CRITICAL(&chCanBridgeMux);

  Preferences prefs;
  if (!prefs.begin("chcanble", false)) return false;
  bool ok = prefs.putString("name", name) == strlen(name) &&
            prefs.putBool("enabled", enabled) == 1u &&
            prefs.putUChar("count", count) == 1u &&
            prefs.putUInt("mask", mask) == 4u;
  const size_t idBytes = (size_t)count * sizeof(uint32_t);
  const size_t stored = prefs.putBytes("ids", ids, idBytes);
  ok = ok && (idBytes == 0 || stored == idBytes);
  prefs.end();
  return ok;
}

static void chCanBridgeLoadConfig() {
  Preferences prefs;
  if (!prefs.begin("chcanble", true)) return;
  String name = prefs.getString("name", "T2CAN-CH");
  const bool enabled = prefs.getBool("enabled", false);
  const uint8_t count = prefs.getUChar("count", 0);
  const uint32_t mask = prefs.getUInt("mask", 0);
  uint32_t ids[CH_CAN_BRIDGE_MAX_IDS] = {};
  size_t stored = 0;
  if (count <= CH_CAN_BRIDGE_MAX_IDS) {
    stored = prefs.getBytes("ids", ids, sizeof(ids));
  }
  prefs.end();

  portENTER_CRITICAL(&chCanBridgeMux);
  if (chCanBridgeValidName(name.c_str())) {
    strncpy(chCanBridgeName, name.c_str(), sizeof(chCanBridgeName) - 1);
    chCanBridgeName[sizeof(chCanBridgeName) - 1] = '\0';
  }
  chCanBridgeEnabled = enabled;
  if (count <= CH_CAN_BRIDGE_MAX_IDS && stored == (size_t)count * sizeof(uint32_t)) {
    memcpy(chCanBridgeIds, ids, sizeof(ids));
    chCanBridgeIdCount = count;
    chCanBridgeEnabledMask = count < 32 ? (mask & ((1UL << count) - 1UL)) : mask;
  }
  portEXIT_CRITICAL(&chCanBridgeMux);
}

static ChCanBridgeConfigResult chCanBridgeApplyPlannerPreset();

static void chCanBridgeInit() {
  chCanBridgeLoadConfig();
#if defined(CH_CAN_BRIDGE_TLSSC_DIAGNOSTIC)
  Preferences prefs;
  bool contextInstalled = false;
  if (prefs.begin("chcanble", true)) {
    contextInstalled = prefs.getUChar("spProfile", 0) == 1u;
    prefs.end();
  }
  // Install this release's C3 selection once, then retain manual filter edits.
  if (!contextInstalled && chCanBridgeApplyPlannerPreset() == CH_CAN_BRIDGE_CONFIG_OK) {
    if (prefs.begin("chcanble", false)) {
      prefs.putUChar("spProfile", 1u);
      prefs.end();
    }
  }
#endif
  if (!chCanBridgeQueue) {
    chCanBridgeQueue = xQueueCreate(CH_CAN_BRIDGE_QUEUE_LENGTH, sizeof(ChCanBridgePacket));
  }
}

static void chCanBridgeQueueRecord(uint32_t id, uint8_t flags, uint8_t dlc,
                                   const uint8_t *data, uint8_t recordType,
                                   uint8_t status, uint32_t now) {
  if (!chCanBridgeQueue) return;
  ChCanBridgePacket packet = {};
  if (!chCanBridgeEncodeRecord(id, flags, dlc, data, recordType, status, now,
                               packet.bytes)) return;
  if (xQueueSend(chCanBridgeQueue, &packet, 0) == pdTRUE) return;

  ChCanBridgePacket oldest = {};
  if (xQueueReceive(chCanBridgeQueue, &oldest, 0) == pdTRUE) {
    __atomic_add_fetch(&chCanBridgeDroppedCount, 1, __ATOMIC_RELAXED);
    if (xQueueSend(chCanBridgeQueue, &packet, 0) == pdTRUE) return;
  }
  __atomic_add_fetch(&chCanBridgeDroppedCount, 1, __ATOMIC_RELAXED);
}

static bool chCanBridgeFilterAccepts(uint32_t id) {
  portENTER_CRITICAL(&chCanBridgeMux);
  const bool accepted = chCanBridgeShouldForward(
      chCanBridgeEnabled, chCanBridgeIds, chCanBridgeEnabledMask,
      chCanBridgeIdCount, id);
  portEXIT_CRITICAL(&chCanBridgeMux);
  return accepted;
}

static void chCanBridgeObserve(uint32_t id, uint8_t flags, uint8_t dlc,
                               const uint8_t *data) {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&chCanBridgeMux);
  uint8_t observedCount = chCanBridgeObservedCount;
  const ChCanBridgeCatalogResult catalogResult = chCanBridgeCatalogObserve(
      chCanBridgeObserved, observedCount, id, flags, dlc, data, now);
  chCanBridgeObservedCount = observedCount;
  if (catalogResult == CH_CAN_BRIDGE_CATALOG_FULL) chCanBridgeObservedOverflowCount++;
  const bool accepted = chCanBridgeShouldForward(
      chCanBridgeEnabled, chCanBridgeIds, chCanBridgeEnabledMask,
      chCanBridgeIdCount, id);
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (!accepted) return;
  chCanBridgeQueueRecord(id, flags, dlc, data, CH_CAN_BRIDGE_RECORD_RX, 0, now);
}

static void chCanBridgeObserveTx(uint32_t id, uint8_t flags, uint8_t dlc,
                                 const uint8_t *data, int status) {
  if (!chCanBridgeFilterAccepts(id)) return;
  chCanBridgeQueueRecord(id, flags, dlc, data, CH_CAN_BRIDGE_RECORD_TX,
                         (uint8_t)(status & 0xFF), (uint32_t)millis());
}

static void chCanBridgeObserveBoot(uint8_t resetReason, uint32_t bootCount) {
  portENTER_CRITICAL(&chCanBridgeMux);
  const bool enabled = chCanBridgeEnabled;
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (!enabled) return;
  uint8_t data[8] = {};
  data[0] = 1;
  data[1] = resetReason;
  data[2] = (uint8_t)bootCount;
  data[3] = (uint8_t)(bootCount >> 8);
  data[4] = (uint8_t)(bootCount >> 16);
  data[5] = (uint8_t)(bootCount >> 24);
  chCanBridgeQueueRecord(0, 0, sizeof(data), data, CH_CAN_BRIDGE_RECORD_BOOT,
                         0, (uint32_t)millis());
}

static void chCanBridgeObserveBusOff(uint8_t state, uint16_t txError,
                                     uint16_t rxError, uint16_t ordinal) {
  portENTER_CRITICAL(&chCanBridgeMux);
  const bool enabled = chCanBridgeEnabled;
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (!enabled) return;
  uint8_t data[8] = {};
  data[0] = 2;
  data[1] = state;
  data[2] = (uint8_t)txError;
  data[3] = (uint8_t)(txError >> 8);
  data[4] = (uint8_t)rxError;
  data[5] = (uint8_t)(rxError >> 8);
  data[6] = (uint8_t)ordinal;
  data[7] = (uint8_t)(ordinal >> 8);
  chCanBridgeQueueRecord(0, 0, sizeof(data), data, CH_CAN_BRIDGE_RECORD_BUS_OFF,
                         0, (uint32_t)millis());
}

static void chCanBridgeDiscardQueue() {
  if (!chCanBridgeQueue) return;
  ChCanBridgePacket packet;
  while (xQueueReceive(chCanBridgeQueue, &packet, 0) == pdTRUE) {
    __atomic_add_fetch(&chCanBridgeDroppedCount, 1, __ATOMIC_RELAXED);
  }
}

static ChCanBridgeConfigResult chCanBridgeSetEnabled(bool enabled) {
  portENTER_CRITICAL(&chCanBridgeMux);
  chCanBridgeEnabled = enabled;
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (!enabled) chCanBridgeDiscardQueue();
  return chCanBridgeSaveConfig() ? CH_CAN_BRIDGE_CONFIG_OK
                                 : CH_CAN_BRIDGE_CONFIG_SAVE_FAILED;
}

static ChCanBridgeConfigResult chCanBridgeSetName(const char *name) {
  if (!chCanBridgeValidName(name)) return CH_CAN_BRIDGE_CONFIG_INVALID;
  portENTER_CRITICAL(&chCanBridgeMux);
  strncpy(chCanBridgeName, name, sizeof(chCanBridgeName) - 1);
  chCanBridgeName[sizeof(chCanBridgeName) - 1] = '\0';
  portEXIT_CRITICAL(&chCanBridgeMux);
  return chCanBridgeSaveConfig() ? CH_CAN_BRIDGE_CONFIG_OK
                                 : CH_CAN_BRIDGE_CONFIG_SAVE_FAILED;
}

static ChCanBridgeConfigResult chCanBridgeAddId(uint32_t id) {
  if (id > 0x1FFFFFFFUL) return CH_CAN_BRIDGE_CONFIG_INVALID;
  ChCanBridgeConfigResult result = CH_CAN_BRIDGE_CONFIG_OK;
  portENTER_CRITICAL(&chCanBridgeMux);
  const uint8_t count = chCanBridgeIdCount;
  for (uint8_t i = 0; i < count; ++i) {
    if (chCanBridgeIds[i] == id) result = CH_CAN_BRIDGE_CONFIG_DUPLICATE;
  }
  if (result == CH_CAN_BRIDGE_CONFIG_OK) {
    if (count >= CH_CAN_BRIDGE_MAX_IDS) result = CH_CAN_BRIDGE_CONFIG_FULL;
    else {
      chCanBridgeIds[count] = id;
      chCanBridgeIdCount = count + 1;
      chCanBridgeEnabledMask |= 1UL << count;
    }
  }
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (result != CH_CAN_BRIDGE_CONFIG_OK) return result;
  return chCanBridgeSaveConfig() ? CH_CAN_BRIDGE_CONFIG_OK
                                 : CH_CAN_BRIDGE_CONFIG_SAVE_FAILED;
}

static ChCanBridgeConfigResult chCanBridgeApplyPlannerPreset() {
  static_assert(CH_CAN_BRIDGE_PLANNER_ID_COUNT <= CH_CAN_BRIDGE_MAX_IDS,
                "planner preset exceeds filter capacity");
  portENTER_CRITICAL(&chCanBridgeMux);
  memcpy(chCanBridgeIds, CH_CAN_BRIDGE_PLANNER_IDS,
         sizeof(CH_CAN_BRIDGE_PLANNER_IDS));
  chCanBridgeIdCount = CH_CAN_BRIDGE_PLANNER_ID_COUNT;
  chCanBridgeEnabledMask = (1UL << CH_CAN_BRIDGE_PLANNER_ID_COUNT) - 1UL;
  chCanBridgeEnabled = true;
  portEXIT_CRITICAL(&chCanBridgeMux);
  chCanBridgeDiscardQueue();
  return chCanBridgeSaveConfig() ? CH_CAN_BRIDGE_CONFIG_OK
                                 : CH_CAN_BRIDGE_CONFIG_SAVE_FAILED;
}

static ChCanBridgeConfigResult chCanBridgeSetIdEnabled(uint32_t id, bool enabled) {
  bool found = false;
  portENTER_CRITICAL(&chCanBridgeMux);
  for (uint8_t i = 0; i < chCanBridgeIdCount; ++i) {
    if (chCanBridgeIds[i] != id) continue;
    found = true;
    if (enabled) chCanBridgeEnabledMask |= 1UL << i;
    else chCanBridgeEnabledMask &= ~(1UL << i);
    break;
  }
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (!found) return CH_CAN_BRIDGE_CONFIG_NOT_FOUND;
  return chCanBridgeSaveConfig() ? CH_CAN_BRIDGE_CONFIG_OK
                                 : CH_CAN_BRIDGE_CONFIG_SAVE_FAILED;
}

static ChCanBridgeConfigResult chCanBridgeRemoveId(uint32_t id) {
  uint32_t nextMask = 0;
  bool found = false;
  portENTER_CRITICAL(&chCanBridgeMux);
  const uint8_t count = chCanBridgeIdCount;
  for (uint8_t i = 0; i < count; ++i) {
    if (chCanBridgeIds[i] == id) {
      found = true;
      continue;
    }
    const uint8_t next = found ? (uint8_t)(i - 1) : i;
    chCanBridgeIds[next] = chCanBridgeIds[i];
    if (chCanBridgeEnabledMask & (1UL << i)) nextMask |= 1UL << next;
  }
  if (found) {
    chCanBridgeIdCount = count - 1;
    chCanBridgeIds[count - 1] = 0;
    chCanBridgeEnabledMask = nextMask;
  }
  portEXIT_CRITICAL(&chCanBridgeMux);
  if (!found) return CH_CAN_BRIDGE_CONFIG_NOT_FOUND;
  return chCanBridgeSaveConfig() ? CH_CAN_BRIDGE_CONFIG_OK
                                 : CH_CAN_BRIDGE_CONFIG_SAVE_FAILED;
}
