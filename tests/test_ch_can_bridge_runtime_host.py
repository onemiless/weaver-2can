"""Execute the production CH CAN bridge configuration and queue with host doubles."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

PREAMBLE = r"""
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>
struct String : std::string {
  using std::string::string;
  String(std::string s) : std::string(s) {}
};
static int lockDepth = 0;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) do { (void)(x); assert(lockDepth++ == 0); } while(0)
#define portEXIT_CRITICAL(x) do { (void)(x); assert(--lockDepth == 0); } while(0)
#define pdTRUE 1
static uint32_t clockNow = 1000;
static uint32_t millis() { return clockNow++; }
struct Queue {
  size_t capacity, itemSize;
  std::deque<std::vector<uint8_t>> frames;
};
using QueueHandle_t = Queue *;
static QueueHandle_t xQueueCreate(size_t capacity, size_t size) {
  return new Queue{capacity, size, {}};
}
static int xQueueSend(QueueHandle_t queue, const void *packet, int ticks) {
  assert(ticks == 0);
  if (queue->frames.size() >= queue->capacity) return 0;
  const auto *bytes = static_cast<const uint8_t *>(packet);
  queue->frames.emplace_back(bytes, bytes + queue->itemSize);
  return pdTRUE;
}
static int xQueueReceive(QueueHandle_t queue, void *packet, int ticks) {
  assert(ticks == 0);
  if (queue->frames.empty()) return 0;
  memcpy(packet, queue->frames.front().data(), queue->itemSize);
  queue->frames.pop_front();
  return pdTRUE;
}
struct Preferences {
  static bool available, saveOk;
  static std::map<std::string, bool> boolValues;
  static std::map<std::string, uint32_t> uintValues;
  static std::map<std::string, std::string> stringValues;
  static std::map<std::string, std::vector<uint8_t>> byteValues;
  bool begin(const char *, bool readOnly) { return readOnly ? available : saveOk; }
  void end() {}
  String getString(const char *key, const char *fallback) {
    auto it = stringValues.find(key); return it == stringValues.end() ? String(fallback) : String(it->second);
  }
  bool getBool(const char *key, bool fallback) {
    auto it = boolValues.find(key); return it == boolValues.end() ? fallback : it->second;
  }
  uint8_t getUChar(const char *key, uint8_t fallback) {
    auto it = uintValues.find(key); return it == uintValues.end() ? fallback : (uint8_t)it->second;
  }
  uint32_t getUInt(const char *key, uint32_t fallback) {
    auto it = uintValues.find(key); return it == uintValues.end() ? fallback : it->second;
  }
  size_t getBytes(const char *key, void *out, size_t capacity) {
    auto it = byteValues.find(key);
    if (it == byteValues.end() || it->second.size() > capacity) return 0;
    memcpy(out, it->second.data(), it->second.size()); return it->second.size();
  }
  size_t putString(const char *key, const char *value) {
    if (!saveOk) return 0;
    stringValues[key] = value; return strlen(value);
  }
  size_t putBool(const char *key, bool value) {
    if (!saveOk) return 0;
    boolValues[key] = value; return 1;
  }
  size_t putUChar(const char *key, uint8_t value) {
    if (!saveOk) return 0;
    uintValues[key] = value; return 1;
  }
  size_t putUInt(const char *key, uint32_t value) {
    if (!saveOk) return 0;
    uintValues[key] = value; return 4;
  }
  size_t putBytes(const char *key, const void *value, size_t length) {
    if (!saveOk) return 0;
    const auto *bytes = static_cast<const uint8_t *>(value);
    byteValues[key].assign(bytes, bytes + length); return length;
  }
};
bool Preferences::available = true, Preferences::saveOk = true;
std::map<std::string, bool> Preferences::boolValues;
std::map<std::string, uint32_t> Preferences::uintValues;
std::map<std::string, std::string> Preferences::stringValues;
std::map<std::string, std::vector<uint8_t>> Preferences::byteValues;
"""

MAIN = r"""
int main() {
  chCanBridgeInit();
  auto &frames = chCanBridgeQueue->frames;
  assert(chCanBridgeQueue->itemSize == 20);
  assert(std::string(chCanBridgeName) == "T2CAN-CH");
  assert(!chCanBridgeEnabled && chCanBridgeIdCount == 0);
  const uint8_t data[] = {1,2,3,4,5,6,7,8};
  chCanBridgeObserve(0x293, 0, 8, data);
  assert(frames.empty());
  assert(chCanBridgeObservedCount == 1 && chCanBridgeObserved[0].id == 0x293);
  assert(chCanBridgeObserved[0].count == 1 && chCanBridgeObserved[0].data[7] == 8);

  assert(chCanBridgeSetName("Vehicle-CH") == CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeSetName("bad\nname") == CH_CAN_BRIDGE_CONFIG_INVALID);
  assert(chCanBridgeAddId(0x293) == CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeAddId(0x3fd) == CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeAddId(0x293) == CH_CAN_BRIDGE_CONFIG_DUPLICATE);
  assert(chCanBridgeIdCount == 2 && chCanBridgeEnabledMask == 3);
  assert(chCanBridgeSetEnabled(true) == CH_CAN_BRIDGE_CONFIG_OK);

  chCanBridgeObserve(0x293, 0, 8, data);
  chCanBridgeObserve(0x118, 0, 8, data);
  assert(frames.size() == 1 && frames.front()[0] == 0x93 && frames.front()[1] == 0x02);
  assert(chCanBridgeSetIdEnabled(0x293, false) == CH_CAN_BRIDGE_CONFIG_OK);
  chCanBridgeObserve(0x293, 0, 8, data);
  assert(frames.size() == 1);
  assert(chCanBridgeSetEnabled(true) == CH_CAN_BRIDGE_CONFIG_OK);
  chCanBridgeObserve(0x3fd, 0, 2, data);
  assert(frames.size() == 2 && frames.back()[0] == 0xfd && frames.back()[1] == 0x03);
  clockNow = 0x12345670;
  chCanBridgeObserveTx(0x3fd, 0, 2, data, 0x107);
  assert(frames.size() == 3 && frames.back()[14] == CH_CAN_BRIDGE_RECORD_TX);
  assert(frames.back()[15] == 0x07 && frames.back()[16] == 0x70);
  assert(frames.back()[17] == 0x56 && frames.back()[18] == 0x34 && frames.back()[19] == 0x12);

  chCanBridgeLoadConfig();
  assert(std::string(chCanBridgeName) == "Vehicle-CH");
  assert(chCanBridgeEnabled && chCanBridgeIdCount == 2 && chCanBridgeEnabledMask == 2);
  assert(chCanBridgeRemoveId(0x293) == CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeIdCount == 1 && chCanBridgeIds[0] == 0x3fd && chCanBridgeEnabledMask == 1);
  assert(chCanBridgeSetIdEnabled(0x293, true) == CH_CAN_BRIDGE_CONFIG_NOT_FOUND);
  assert(chCanBridgeRemoveId(0x293) == CH_CAN_BRIDGE_CONFIG_NOT_FOUND);
  chCanBridgeLoadConfig();
  assert(chCanBridgeIdCount == 1 && chCanBridgeIds[0] == 0x3fd && chCanBridgeEnabledMask == 1);

  for (uint32_t id = 0x100; id < 0x100 + CH_CAN_BRIDGE_MAX_IDS - 1; ++id)
    assert(chCanBridgeAddId(id) == CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeIdCount == CH_CAN_BRIDGE_MAX_IDS);
  assert(chCanBridgeAddId(0x700) == CH_CAN_BRIDGE_CONFIG_FULL);

  chCanBridgeDiscardQueue(); frames.clear(); chCanBridgeDroppedCount = 0;
  chCanBridgeEnabled = true;
  clockNow = 5000;
  for (uint32_t i = 0; i < CH_CAN_BRIDGE_QUEUE_LENGTH + 4; ++i)
    chCanBridgeObserve(0x3fd, 0, 8, data);
  assert(frames.size() == CH_CAN_BRIDGE_QUEUE_LENGTH && chCanBridgeDroppedCount == 4);
  const uint32_t oldestMs = frames.front()[16] | (frames.front()[17] << 8) |
                            (frames.front()[18] << 16) | (frames.front()[19] << 24);
  assert(oldestMs == 5004);
  chCanBridgeDiscardQueue();
  assert(frames.empty() && chCanBridgeDroppedCount == CH_CAN_BRIDGE_QUEUE_LENGTH + 4);

  chCanBridgeObserveBoot(3, 0x12345678);
  assert(frames.size() == 1 && frames.front()[14] == CH_CAN_BRIDGE_RECORD_BOOT);
  assert(frames.front()[7] == 3 && frames.front()[8] == 0x78 && frames.front()[11] == 0x12);
  chCanBridgeObserveBusOff(2, 128, 3, 0x1234);
  assert(frames.size() == 2 && frames.back()[14] == CH_CAN_BRIDGE_RECORD_BUS_OFF);
  assert(frames.back()[7] == 2 && frames.back()[8] == 128 && frames.back()[10] == 3);
  assert(frames.back()[12] == 0x34 && frames.back()[13] == 0x12);
  chCanBridgeObserve(0x3fd, 0, 8, data);
  assert(frames.size() == 3);
  assert(chCanBridgeApplyPlannerPreset() == CH_CAN_BRIDGE_CONFIG_OK);
  assert(frames.empty());
  assert(chCanBridgeEnabled && chCanBridgeIdCount == CH_CAN_BRIDGE_PLANNER_ID_COUNT);
  assert(chCanBridgeEnabledMask == (1UL << CH_CAN_BRIDGE_PLANNER_ID_COUNT) - 1UL);
  for (uint8_t i = 0; i < CH_CAN_BRIDGE_PLANNER_ID_COUNT; ++i)
    assert(chCanBridgeIds[i] == CH_CAN_BRIDGE_PLANNER_IDS[i]);
  chCanBridgeObserve(0x247, 0, 8, data);
  chCanBridgeObserve(0x118, 0, 8, data);
  assert(frames.size() == 1 && frames.front()[0] == 0x47 && frames.front()[1] == 0x02);
  chCanBridgeLoadConfig();
  assert(chCanBridgeEnabled && chCanBridgeIdCount == CH_CAN_BRIDGE_PLANNER_ID_COUNT);
  assert(chCanBridgeIds[0] == 0x247 && chCanBridgeIds[1] == 0x24A);

  Preferences::saveOk = false;
  assert(chCanBridgeSetEnabled(false) == CH_CAN_BRIDGE_CONFIG_SAVE_FAILED);
  std::puts("CH CAN bridge runtime tests: PASS");
}
"""


WIRED_PREAMBLE = r"""
#include "runtime_gate_pure.h"
#define T2CAN_SERIAL_PRINTLN(x) std::puts(x)
struct can_frame { uint32_t can_id; uint8_t can_dlc; uint8_t data[8]; };
struct twai_message_t { uint32_t identifier; uint8_t data_length_code; uint8_t data[8]; };
static uint8_t activeVehicleTopology = VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
static bool passive, maintenance, canTasksStopping, canTxAdministrativeHold;
static bool canTaskMcpQuiesced, canTaskTwaiQuiesced;
static bool mcpReady = true, twaiReady = true, mcpTask, barrierLocked, barrierBusy;
static bool canUsbPassive() { return passive; }
static bool canMaintenanceActive() { return maintenance; }
static constexpr int canTxBarrierMutex = 1;
static struct { uint32_t epoch; uint8_t freshMask; } canTxBarrierState = {17, 3};
static int xSemaphoreTake(int mutex, int ticks) {
  assert(mutex == canTxBarrierMutex && ticks == 0 && !barrierLocked);
  if (barrierBusy) return 0;
  barrierLocked = true;
  return pdTRUE;
}
static void xSemaphoreGive(int mutex) {
  assert(mutex == canTxBarrierMutex && barrierLocked);
  barrierLocked = false;
}
struct MCP2515 {
  enum ERROR { ERROR_OK, ERROR_FAIL };
  enum { EFLG_RXEP = 0x08, EFLG_TXEP = 0x10, EFLG_TXBO = 0x20 };
  uint8_t flags = 0, status = 0;
  ERROR result = ERROR_OK;
  std::vector<can_frame> attempts;
  uint8_t getErrorFlags() { assert(mcpTask); return flags; }
  uint8_t getStatus() { assert(mcpTask); return status; }
  ERROR sendMessage(const can_frame *msg) {
    assert(mcpTask && barrierLocked);
    attempts.push_back(*msg);
    return result;
  }
};
static MCP2515 Can_A;
static std::vector<McpTxResultReason> txTrace;
static void xQueueReset(QueueHandle_t queue) { queue->frames.clear(); }
static size_t uxQueueMessagesWaiting(QueueHandle_t queue) { return queue->frames.size(); }
static void canATraceRecordTx(const can_frame *, McpTxResultReason reason,
                              MCP2515::ERROR, uint8_t source) {
  assert(mcpTask && !barrierLocked && source == CAN_TX_TRACE_SOURCE_CH_CAN_BRIDGE);
  txTrace.push_back(reason);
}
"""

WIRED_MAIN = r"""
int main() {
  chCanBridgeInit();
  activeVehicleTopology = VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS;
  chCanBus1Init();
  assert(!chCanBus1Queue);
  activeVehicleTopology = VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
  chCanBus1Init();
  assert(chCanBus1Queue->capacity == 32);
  const uint32_t ids[] = {0x238, 0x239, 0x247, 0x24A, 0x2F8, 0x309, 0x389, 0x399, 0x5D9};
  const twai_message_t original = {0x238, 8, {0, 0xFE, 0x17, 0x80, 0x42, 0xFF, 0x2B, 0xC3}};
  twai_message_t rx = original;
  const auto enqueue = [&] { chCanBus1Enqueue(rx, 0, canTxBarrierState.epoch); };
  const auto drain = [&](uint32_t now) {
    mcpTask = true;
    chCanBus1Drain(now);
    mcpTask = false;
  };
  auto &ble = chCanBridgeQueue->frames;
  auto &wired = chCanBus1Queue->frames;

  assert(!chCanBridgeEnabled);
  chCanBridgeObserve(rx.identifier, 0, 8, rx.data);
  enqueue();
  assert(wired.size() == 1 && ble.empty());
  wired.clear();
  assert(chCanBridgeApplyPlannerPreset() == CH_CAN_BRIDGE_CONFIG_OK);
  for (uint32_t id : ids) {
    rx.identifier = id;
    chCanBridgeObserve(id, 0, 8, rx.data);
    enqueue();
  }
  rx.data[0] = 0xAA;
  assert(Can_A.attempts.empty() && ble.size() == 9 && wired.size() == 9);
  for (uint32_t now = 0; !wired.empty(); ++now) {
    size_t before = Can_A.attempts.size();
    drain(now);
    assert(Can_A.attempts.size() > before && Can_A.attempts.size() <= before + 2);
  }
  assert(Can_A.attempts.size() == 9);
  for (size_t i = 0; i < 9; ++i) {
    const auto &tx = Can_A.attempts.at(i);
    assert(tx.can_id == 0x560 + i && tx.can_dlc == original.data_length_code);
    assert((ble[i][0] | (uint32_t(ble[i][1]) << 8)) == ids[i]);
    assert(ble[i][2] == 0 && ble[i][3] == 0 && ble[i][4] == original.data_length_code);
    assert(memcmp(tx.data, original.data, sizeof(original.data)) == 0);
    assert(memcmp(ble[i].data() + 6, original.data, sizeof(original.data)) == 0);
    assert(txTrace.at(i) == MCP_TX_OK);
  }
  Can_A.attempts.clear();

  for (uint8_t topology : {VEHICLE_TOPOLOGY_NONE, VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS,
                            VEHICLE_TOPOLOGY_YL_PARTY_VH}) {
    activeVehicleTopology = topology;
    enqueue();
    assert(wired.empty());
  }
  activeVehicleTopology = VEHICLE_TOPOLOGY_STANDARD_BODY_CHASSIS;
  for (bool *blocked : {&passive, &maintenance, &canTasksStopping, &canTxAdministrativeHold,
                         &canTaskMcpQuiesced, &canTaskTwaiQuiesced}) {
    enqueue();
    *blocked = true;
    drain(10);
    enqueue();
    assert(wired.empty() && Can_A.attempts.empty());
    *blocked = false;
  }
  for (bool *ready : {&mcpReady, &twaiReady}) {
    enqueue();
    *ready = false;
    drain(10);
    enqueue();
    assert(wired.empty() && Can_A.attempts.empty());
    *ready = true;
  }
  chCanBus1Enqueue(rx, 1, canTxBarrierState.epoch);
  chCanBus1Enqueue(rx, 2, canTxBarrierState.epoch);
  rx.data_length_code = 7; enqueue();
  rx.data_length_code = 8; rx.identifier = 0x3FD; enqueue();
  assert(wired.empty());
  rx.identifier = 0x238;
  chCanBus1Enqueue(rx, 0, 0);
  assert(wired.empty());
  enqueue();
  ++canTxBarrierState.epoch;
  drain(11);
  assert(Can_A.attempts.empty() && txTrace.back() == MCP_TX_EPOCH_MISMATCH);
  enqueue();
  canTxBarrierState.freshMask = 2;
  drain(12);
  assert(Can_A.attempts.empty() && txTrace.back() == MCP_TX_FRESH_MASK);
  canTxBarrierState.freshMask = 3;
  barrierBusy = true;
  for (uint32_t now = 13; now < 19; ++now) { enqueue(); drain(now); }
  assert(Can_A.attempts.empty() && txTrace.back() == MCP_TX_MUTEX_BUSY);
  barrierBusy = false;
  enqueue();
  drain(19);
  assert(Can_A.attempts.size() == 1);
  Can_A.attempts.clear();

  for (uint8_t status : {4, 16, 64}) {
    Can_A.status = status;
    enqueue();
    drain(20);
    assert(Can_A.attempts.empty() && wired.size() == 1);
    Can_A.status = 0;
    drain(20);
    assert(Can_A.attempts.size() == 1 && wired.empty());
    Can_A.attempts.clear();
  }
  Can_A.status = 0;
  for (uint8_t i = 0; i < 40; ++i) { rx.data[0] = i; enqueue(); }
  assert(wired.size() == 32 && ble.size() == 9);
  drain(20);
  assert(Can_A.attempts.size() == 2 && Can_A.attempts[0].data[0] == 0);
  wired.clear();
  Can_A.attempts.clear();

  Can_A.result = MCP2515::ERROR_FAIL;
  for (uint32_t now = 100; now < 105; ++now) { enqueue(); drain(now); }
  assert(Can_A.attempts.size() == 5 && txTrace.back() == MCP_TX_SEND_ERROR);
  enqueue();
  drain(2103);
  assert(Can_A.attempts.size() == 5 && wired.empty());
  Can_A.result = MCP2515::ERROR_OK;
  enqueue();
  drain(2104);
  assert(Can_A.attempts.size() == 6 && txTrace.back() == MCP_TX_OK);
  Can_A.flags = MCP2515::EFLG_TXBO;
  enqueue();
  drain(2200);
  Can_A.flags = 0;
  enqueue();
  drain(4199);
  assert(Can_A.attempts.size() == 6 && wired.empty());
  Can_A.flags = MCP2515::EFLG_TXEP;
  enqueue();
  drain(4200);
  assert(Can_A.attempts.size() == 6);
  Can_A.flags = 0;
  enqueue();
  drain(6200);
  assert(Can_A.attempts.size() == 7 && ble.size() == 9);
  std::puts("CH CAN wired bridge runtime tests: PASS");
}
"""


class ChCanBridgeRuntimeHostTest(unittest.TestCase):
    def test_production_config_and_queue(self):
        self.run_probe(MAIN)

    def test_wired_bridge_queue_and_tx(self):
        runtime = (ROOT / "can_runtime.h").read_text()
        bridge = runtime[runtime.index("struct ChCanBus1Frame"):runtime.index("static void canTaskMcp(")]
        core = (ROOT / "can_core.h").read_text()
        trace_sources = core[core.index("enum CanTxTraceSource"):core.index("static constexpr uint8_t CAN_B_TX_TRACE_CAPACITY")]
        sender = core[core.index("static bool canTxMcpSendTagged("):core.index("static bool canTxMcpSend(")]
        self.run_probe(trace_sources + WIRED_PREAMBLE + sender + bridge + WIRED_MAIN,
                       "-Wno-unused-function")

    def run_probe(self, code, *compiler_flags):
        with tempfile.TemporaryDirectory(prefix="chcan-runtime-") as tmp:
            source = Path(tmp) / "probe.cpp"
            binary = Path(tmp) / "probe"
            source.write_text(PREAMBLE + '#include "ch_can_bridge.h"\n' + code)
            subprocess.run([
                os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                "-Werror", *compiler_flags, "-I", str(ROOT), str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
