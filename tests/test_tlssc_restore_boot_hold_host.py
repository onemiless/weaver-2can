"""Host integration tests for TLSSC Restore (0x331) reboot-hold runtime in vehicle_logic.h."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
LOGIC = (ROOT / "vehicle_logic.h").read_text()
RUNTIME = (ROOT / "can_runtime.h").read_text()

BLOCK_MATCH = re.search(
    r"(// ── TLSSC Restore \(0x331\) Reboot Protection.*?)static void doInjectGtwTierRestore",
    LOGIC,
    re.S,
)
assert BLOCK_MATCH, "Failed to locate tlsscRestoreBootHold block in vehicle_logic.h"
BOOT_HOLD_BLOCK = BLOCK_MATCH.group(1)

HARNESS = f"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include "tlssc_restore_boot_hold_pure.h"

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_TIMEOUT 0x107
#define ESP_ERR_INVALID_STATE 0x103
#define pdTRUE 1
#define pdMS_TO_TICKS(x) (x)
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))

struct twai_message_t {{
  uint32_t identifier;
  uint8_t data_length_code;
  uint32_t flags;
  uint8_t data[8];
}};

static constexpr uint8_t CAN_TX_FRESH_VH = 2u;
struct CanTxBarrierStatePure {{
  uint32_t epoch;
  uint8_t freshMask;
}};
static inline bool canTxBarrierAllowsMaskedPure(
    const CanTxBarrierStatePure &st, uint32_t expectedEpoch, uint8_t requiredMask) {{
  return expectedEpoch != 0u && st.epoch == expectedEpoch &&
         (st.freshMask & requiredMask) == requiredMask;
}}

static uint32_t g_now_ms = 0u;
static uint32_t millis() {{ return g_now_ms; }}
static int g_mutex_dummy = 1;
static void *canTxBarrierMutex = &g_mutex_dummy;
static int xSemaphoreTake(void *, int) {{ return pdTRUE; }}
static void xSemaphoreGive(void *) {{}}

static CanTxBarrierStatePure canTxBarrierState = {{1u, 0u}};
static volatile uint8_t canTxFreshMaskFast = 0u;
static uint32_t canTxEpochSnapshot() {{ return canTxBarrierState.epoch; }}

static bool canTxAdministrativeHold = false;
static bool g_usb_passive = false;
static bool canUsbPassive() {{ return g_usb_passive; }}
static bool g_is_model_s = false;
static bool activeProfileIsModelS2017() {{ return g_is_model_s; }}
static bool g_restore_supported = true;
static bool activeProfileTlsscRestoreSupported() {{ return g_restore_supported; }}
static bool g_canb_chassis = true;
static bool activeCanBIsChassis() {{ return g_canb_chassis; }}
static bool tlsscRestoreEnabled = true;
static bool twaiReady = true;
static bool g_admission_open = true;
static bool twaiNonSummonAdmissionOpen() {{ return g_admission_open; }}
static uint8_t activeVehicleProfile = 3u;
static uint8_t activeVehicleTopology = 1u;
static bool vehicleProfileTopologyValid(uint8_t, uint8_t) {{ return true; }}

static volatile uint32_t tlsscRestoreTxOk = 0u;
static volatile uint32_t tlsscRestoreTxFail = 0u;
static volatile uint32_t tlsscRestoreLastTxMs = 0u;
static volatile int tlsscRestoreLastError = 0;

static uint8_t g_nvs_blob[TLSSC_RESTORE_CACHE_BLOB_SIZE_PURE] = {{}};
static bool g_nvs_has_blob = false;
static bool nvsCheckedReadBlob(const char *, const char *, uint8_t *out, size_t len, bool &found) {{
  found = g_nvs_has_blob;
  if (found) std::memcpy(out, g_nvs_blob, len);
  return true;
}}
static bool nvsCheckedWriteBlob(const char *, const char *, const uint8_t *in, size_t len) {{
  std::memcpy(g_nvs_blob, in, len);
  g_nvs_has_blob = true;
  return true;
}}

static uint32_t g_tx_calls = 0u;
static twai_message_t g_last_tx = {{}};
static esp_err_t twai_transmit(const twai_message_t *m, int) {{
  g_tx_calls++;
  g_last_tx = *m;
  return ESP_OK;
}}
static void canBTraceRecordTx(const twai_message_t *, esp_err_t) {{}}
static void chCanBridgeObserveTx(uint32_t, uint8_t, uint8_t, const uint8_t *, int) {{}}

{BOOT_HOLD_BLOCK}

int main() {{
  const uint8_t raw[6] = {{0x80, 0x11, 0x22, 0x33, 0x44, 0x55}};
  assert(tlsscRestoreCacheEncodePure(3u, 6u, raw, g_nvs_blob));
  g_nvs_has_blob = true;

  // 1. Bus controller ready (twaiReady=true) but NO fresh CAN B frame yet:
  //    replay must NOT transmit and must preserve the 60 s / 600-frame window.
  g_now_ms = 1000u;
  canTxBarrierState.epoch = 1u;
  canTxBarrierState.freshMask = 0u;
  canTxFreshMaskFast = 0u;
  tlsscRestoreBootHoldLoadAndArmOnBoot();
  assert(tlsscRestoreBootHold.active);

  uint8_t patched[8] = {{0x9B, 0x11, 0x22, 0x33, 0x44, 0x55, 0, 0}};
  assert(tlsscRestoreBootHoldTransmitGuarded(6u, patched, 1u, 0u, false) ==
         ESP_ERR_INVALID_STATE);
  assert(g_tx_calls == 0u);

  for (uint32_t t = 1000u; t <= 25000u; t += 100u) {{
    g_now_ms = t;
    tlsscRestoreBootHoldTick();
  }}
  assert(g_tx_calls == 0u);
  assert(tlsscRestoreBootHold.holdTxFail == 0u);
  assert(tlsscRestoreBootHold.active && tlsscRestoreBootHold.framesSent == 0u);

  // 2. Once CAN B receives any fresh frame, replay transmits patched 0x331
  //    and backs off immediately when real/bench 0x331 resumes.
  canTxBarrierState.freshMask = CAN_TX_FRESH_VH;
  canTxFreshMaskFast = CAN_TX_FRESH_VH;
  g_now_ms = 25100u;
  tlsscRestoreBootHoldTick();
  assert(g_tx_calls == 1u);
  assert(g_last_tx.identifier == 0x331u);
  assert(g_last_tx.data_length_code == 6u);
  assert(g_last_tx.data[0] == 0x9Bu);

  g_now_ms = 25150u;
  tlsscRestoreBootHoldObserveReal(6u, raw);
  assert(!tlsscRestoreBootHold.active);
  assert(tlsscRestoreBootHold.holdBackoffCount == 1u);

  // 3. Stale epoch must be rejected by CAN TX barrier.
  assert(tlsscRestoreBootHoldTransmitGuarded(6u, patched, 99u, 25150u, true) ==
         ESP_ERR_INVALID_STATE);
  assert(g_tx_calls == 1u);

  // 4. Disable sync cancels active window; persist service is single-shot.
  tlsscRestoreBootHoldSyncEnabled(false);
  tlsscRestoreBootHoldPersistService();

  // 5. Non-24-Model-Y (Model S 2017) must not be supported or armed on CAN B recovery.
  g_is_model_s = true;
  assert(!tlsscRestoreBootHoldSupported());
  const uint32_t prevWindows = tlsscRestoreBootHold.holdWindowCount;
  tlsscRestoreBootHoldOnBusRecovery();
  assert(tlsscRestoreBootHold.holdWindowCount == prevWindows);
  return 0;
}}
"""


class TlsscRestoreBootHoldHostTest(unittest.TestCase):
    def test_runtime_barrier_freshness_and_model_y_only(self):
        with tempfile.TemporaryDirectory(prefix="tlssc-hold-") as td:
            src = Path(td) / "probe.cpp"
            exe = Path(td) / "probe"
            src.write_text(HARNESS)
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(ROOT),
                    str(src),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            res = subprocess.run([str(exe)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)

    def test_can_runtime_has_no_can_a_boot_hold_calls(self):
        mcp_block = RUNTIME[RUNTIME.index("static void canTaskMcp") : RUNTIME.index("static void canTaskTwai")]
        self.assertNotIn("tlsscRestoreBootHold", mcp_block)
        twai_block = RUNTIME[RUNTIME.index("static void canTaskTwai") : RUNTIME.index("static inline bool recoveryFresh")]
        self.assertIn("if (tlsscRestoreBootHoldSupported()) tlsscRestoreBootHoldOnBusRecovery();", twai_block)


if __name__ == "__main__":
    unittest.main()
