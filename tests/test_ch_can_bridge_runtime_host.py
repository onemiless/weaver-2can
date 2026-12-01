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
static std::deque<std::vector<uint8_t>> frames;
struct Queue { size_t capacity; };
using QueueHandle_t = Queue *;
static QueueHandle_t xQueueCreate(size_t capacity, size_t size) {
  assert(size == 20); return new Queue{capacity};
}
static int xQueueSend(QueueHandle_t queue, const void *packet, int) {
  if (frames.size() >= queue->capacity) return 0;
  const auto *bytes = static_cast<const uint8_t *>(packet);
  frames.emplace_back(bytes, bytes + 20); return 1;
}
static int xQueueReceive(QueueHandle_t, void *packet, int) {
  if (frames.empty()) return 0;
  memcpy(packet, frames.front().data(), 20); frames.pop_front(); return 1;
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
    if (!saveOk) return 0; stringValues[key] = value; return strlen(value);
  }
  size_t putBool(const char *key, bool value) {
    if (!saveOk) return 0; boolValues[key] = value; return 1;
  }
  size_t putUChar(const char *key, uint8_t value) {
    if (!saveOk) return 0; uintValues[key] = value; return 1;
  }
  size_t putUInt(const char *key, uint32_t value) {
    if (!saveOk) return 0; uintValues[key] = value; return 4;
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


class ChCanBridgeRuntimeHostTest(unittest.TestCase):
    def test_production_config_and_queue(self):
        with tempfile.TemporaryDirectory(prefix="chcan-runtime-") as tmp:
            source = Path(tmp) / "probe.cpp"
            binary = Path(tmp) / "probe"
            source.write_text(PREAMBLE + '#include "ch_can_bridge.h"\n' + MAIN)
            subprocess.run([
                os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                "-Werror", "-I", str(ROOT), str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
