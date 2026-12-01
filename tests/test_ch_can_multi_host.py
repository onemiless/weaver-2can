"""Exercise the firmware's NimBLE subscription tracking and packet fan-out on the host."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "s3xy_ble.h").read_text()
slots = source[source.index("static uint32_t chCanSubscribers"):source.index("\n#endif", source.index("static uint32_t chCanSubscribers"))]
drain = source[source.index("static void chCanBleDrainPackets"):source.index("static bool chCanBleApplyDeviceName")]
mock = """
#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>
#define CONFIG_NIMBLE_ENABLED 1
#define CONFIG_BT_NIMBLE_MAX_CONNECTIONS 3
#define portENTER_CRITICAL(m)
#define portEXIT_CRITICAL(m)
#define pdTRUE 1
struct ChCanBridgePacket { uint8_t bytes[20]; };
struct Tx { int getHandle() { return 42; } } tx;
auto *chCanBleTx = &tx;
int chCanBridgeQueue = 1, pending = 1;
uint32_t chCanBridgeSentCount;
bool chCanBleNotifySubscribed;
int xQueueReceive(int, ChCanBridgePacket *p, int) {
  if (!pending) return 0;
  --pending;
  p->bytes[1] = 99;
  return 1;
}
void *ble_hs_mbuf_from_flat(void *p, int size) { assert(size == 20); return p; }
std::vector<int> recipients;
int ble_gatts_notify_custom(int id, int attr, void *p) {
  assert(attr == 42 && static_cast<uint8_t *>(p)[1] == 99);
  recipients.push_back(id);
  return 0;
}
"""
checks = """
int main() {
  chCanBleDrainPackets();
  assert(pending && !chCanBleNotifySubscribed);
  chCanSetSubscription(0, true);
  chCanSetSubscription(0, true);
  chCanSetSubscription(9, true);
  chCanBleDrainPackets();
  assert((recipients == std::vector<int>{9, 0} || recipients == std::vector<int>{0, 9}));
  assert(chCanBridgeSentCount == 1 && chCanBleNotifySubscribed);
  chCanSetSubscription(9, false);
  pending = 1;
  recipients.clear();
  chCanBleDrainPackets();
  assert(recipients == std::vector<int>{0} && chCanBleNotifySubscribed);
  chCanSetSubscription(0, false);
  pending = 1;
  chCanBleDrainPackets();
  assert(pending && !chCanBleNotifySubscribed);
}
"""
advertising = source.split("static uint32_t lastAdvertisingCheck", 1)[1].split("#endif", 1)[0]
advertising = "static uint32_t lastAdvertisingCheck" + advertising
radio = """
uint32_t now;
uint32_t millis() { return now; }
bool masterEnabled = true, s3xyBleInitialized = true, active = false;
unsigned chCanBleConnectedCount = 1, starts = 0;
bool ble_gap_adv_active() { return active; }
struct BLEDevice {
  static BLEDevice *getAdvertising() { static BLEDevice instance; return &instance; }
  bool start() { ++starts; return active = starts > 1; }
};
void tick() {
""" + advertising + "}"
checks = checks.replace("int main() {", """int main() {
  now = 1000; tick(); assert(starts == 1 && !active);
  now = 2000; tick(); assert(starts == 2 && active);
  now = 3000; tick(); assert(starts == 2);
  chCanBleConnectedCount = 3; active = false; now = 4000; tick(); assert(starts == 2);
  chCanBleConnectedCount = 2; now = 5000; tick(); assert(starts == 3 && active);
""")
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "check"
    subprocess.run(["c++", "-std=c++17", "-x", "c++", "-", "-o", exe],
                   input=mock + slots + drain + radio + checks, text=True, check=True)
    subprocess.run([exe], check=True)
