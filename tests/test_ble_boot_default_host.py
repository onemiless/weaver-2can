"""Host regression for Bluetooth Master defaults during production config load."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def extract(source, name):
    match = re.search(r"^static\s+[^;{}]*?\b" + name + r"\([^;{}]*?\)\s*\{", source, re.M)
    assert match, name
    end = source.index("{", match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end] + "\n"


PREAMBLE = r"""
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "text_format_pure.h"
struct String : std::string {
  using std::string::string;
  String(std::string s) : std::string(s) {}
  String(unsigned char n) : std::string(std::to_string(n)) {}
};
static int lockDepth = 0, s3xyMux = 0;
#define portENTER_CRITICAL(x) do { (void)(x); assert(lockDepth++ == 0); } while(0)
#define portEXIT_CRITICAL(x) do { (void)(x); assert(--lockDepth == 0); } while(0)
#define s3xyLogPush(...) do {} while(0)
static constexpr uint8_t S3XY_MAX_DEVICES = 3, S3XY_PEER_ID_MAX = 20;
static constexpr uint8_t S3XY_ACTION_NONE = 0, S3XY_ACTION_NOA_CANCEL = 1;
static constexpr uint8_t S3XY_MAP_OFF = 0, S3XY_MAP_IDLE = 1;
static constexpr uint32_t S3XY_AUTO_BOOT_DELAY_MS = 1500;
static uint32_t clockNow = 1000;
static uint32_t millis() { return clockNow; }
struct Device {
  bool used = false;
  char address[24] = {}, name[28] = {}, idHex[64] = {};
  uint8_t peerId[S3XY_PEER_ID_MAX] = {}, peerIdLen = 0;
  bool identityPersistVerified = false;
  uint8_t addressType = 0, singleAction = 0, doubleAction = 0, longAction = 0;
  bool addressTypeKnown = false, autoConnect = false;
  uint8_t state = S3XY_MAP_OFF;
  int16_t rssi = 0;
  uint32_t nextAttemptMs = 0;
};
static Device s3xyDevices[S3XY_MAX_DEVICES];
static bool s3xyAutoEnabled = false, s3xyFeatureEnabled = false, s3xyBluetoothEnabled = false;
static unsigned saveCalls = 0;
static void s3xyRegistrySaveSlot(uint8_t) { saveCalls++; }
static uint8_t s3xyRegisteredCount() {
  uint8_t count = 0;
  for (const auto &device : s3xyDevices) if (device.used) count++;
  return count;
}
struct Preferences {
  static std::map<std::string, bool> present, boolValues;
  static std::map<std::string, uint8_t> ucharValues;
  static std::map<std::string, std::string> stringValues;
  static std::map<std::string, std::vector<uint8_t>> byteValues;
  static void reset() {
    present.clear(); boolValues.clear(); ucharValues.clear(); stringValues.clear(); byteValues.clear();
  }
  bool begin(const char *name, bool) { return present[name]; }
  void end() {}
  bool getBool(const char *key, bool fallback) {
    auto it = boolValues.find(key); return it == boolValues.end() ? fallback : it->second;
  }
  uint8_t getUChar(const char *key, uint8_t fallback) {
    auto it = ucharValues.find(key); return it == ucharValues.end() ? fallback : it->second;
  }
  String getString(const char *key, const char *fallback) {
    auto it = stringValues.find(key); return it == stringValues.end() ? String(fallback) : String(it->second);
  }
  size_t getBytesLength(const char *key) {
    auto it = byteValues.find(key); return it == byteValues.end() ? 0 : it->second.size();
  }
  size_t getBytes(const char *key, void *out, size_t capacity) {
    auto it = byteValues.find(key);
    if (it == byteValues.end() || it->second.size() > capacity) return 0;
    memcpy(out, it->second.data(), it->second.size()); return it->second.size();
  }
  bool remove(const char *key) { return stringValues.erase(key) != 0; }
};
std::map<std::string, bool> Preferences::present, Preferences::boolValues;
std::map<std::string, uint8_t> Preferences::ucharValues;
std::map<std::string, std::string> Preferences::stringValues;
std::map<std::string, std::vector<uint8_t>> Preferences::byteValues;
"""

MAIN = r"""
static void resetAll() {
  Preferences::reset(); saveCalls = 0; clockNow = 1000;
  s3xyAutoEnabled = false; s3xyFeatureEnabled = false; s3xyBluetoothEnabled = false;
  for (auto &device : s3xyDevices) device = Device{};
}
int main() {
  resetAll();
  s3xyAutoLoadConfig();
  assert(s3xyBluetoothEnabled);
  // S3XY retired: feature and auto-connect are always off.
  assert(!s3xyFeatureEnabled);
  assert(!s3xyAutoEnabled);

  resetAll(); Preferences::present["s3xy"] = true;
  s3xyAutoLoadConfig();
  assert(s3xyBluetoothEnabled);
  assert(!s3xyAutoEnabled);

  for (bool saved : {false, true}) {
    resetAll(); Preferences::present["s3xy"] = true;
    Preferences::boolValues["bt"] = saved;
    Preferences::boolValues["auto"] = saved;
    s3xyAutoLoadConfig();
    assert(s3xyBluetoothEnabled == saved);
    assert(!s3xyAutoEnabled);  // stored auto flag ignored
  }

  resetAll(); Preferences::present["s3xy"] = true;
  Preferences::boolValues["bt"] = true;
  Preferences::boolValues["feature"] = false;
  s3xyAutoLoadConfig();
  assert(s3xyBluetoothEnabled);
  assert(!s3xyFeatureEnabled);

  resetAll(); Preferences::present["s3xy"] = true; Preferences::present["s3xyreg"] = true;
  Preferences::stringValues["a0"] = "aa:bb:cc:dd:ee:ff";
  s3xyAutoLoadConfig();
  assert(s3xyBluetoothEnabled);
  assert(s3xyDevices[0].used && s3xyDevices[0].autoConnect);
  assert(s3xyDevices[0].state == S3XY_MAP_IDLE);
  assert(s3xyDevices[0].nextAttemptMs == clockNow + S3XY_AUTO_BOOT_DELAY_MS);  // timer only; connect loop requires s3xyAutoEnabled

  resetAll(); Preferences::present["s3xy"] = true; Preferences::present["s3xyreg"] = true;
  Preferences::boolValues["bt"] = false;
  Preferences::stringValues["a0"] = "aa:bb:cc:dd:ee:ff";
  s3xyAutoLoadConfig();
  assert(!s3xyBluetoothEnabled);
  assert(s3xyDevices[0].state == S3XY_MAP_OFF);
  assert(s3xyDevices[0].nextAttemptMs == 0);
}
"""


class BleBootDefaultHostTest(unittest.TestCase):
    def test_missing_bluetooth_config_enables_master_but_saved_off_wins(self):
        ble = (ROOT / "s3xy_ble.h").read_text()
        production = "\n".join(extract(ble, name) for name in (
            "s3xyHexNibble", "s3xyHexToBytes", "s3xyBytesToHex",
            "s3xyDefaultName", "s3xyAutoLoadConfig"))
        with tempfile.TemporaryDirectory(prefix="ble-boot-default-") as tmp:
            source = Path(tmp) / "probe.cpp"
            binary = Path(tmp) / "probe"
            source.write_text(PREAMBLE + production + MAIN)
            subprocess.run([
                os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
                "-Werror", "-Wno-misleading-indentation", "-I", str(ROOT),
                str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
