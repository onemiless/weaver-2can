#include <cassert>
#include <cstdint>
#include <cstring>

#include "tlssc_restore_boot_hold_pure.h"

static void testCacheCodecAndProfileIsolation() {
  const uint8_t realFrame[6] = {0x84, 0x11, 0x22, 0x33, 0x44, 0x55};
  uint8_t blob[TLSSC_RESTORE_CACHE_BLOB_SIZE_PURE] = {};
  assert(tlsscRestoreCacheEncodePure(3u, 6u, realFrame, blob));

  uint8_t dlc = 0u;
  uint8_t decoded[8] = {};
  assert(tlsscRestoreCacheDecodePure(blob, 3u, dlc, decoded));
  assert(dlc == 6u);
  assert(std::memcmp(decoded, realFrame, 6u) == 0);
  assert(decoded[6] == 0u && decoded[7] == 0u);

  // Profile mismatch must reject cached frame.
  assert(!tlsscRestoreCacheDecodePure(blob, 4u, dlc, decoded));
  // Bad version or bad DLC must reject.
  blob[0] = 2u;
  assert(!tlsscRestoreCacheDecodePure(blob, 3u, dlc, decoded));
  blob[0] = TLSSC_RESTORE_CACHE_VERSION_PURE;
  blob[2] = 0u;
  assert(!tlsscRestoreCacheDecodePure(blob, 3u, dlc, decoded));
  blob[2] = 9u;
  assert(!tlsscRestoreCacheDecodePure(blob, 3u, dlc, decoded));
}

static void testSingleShotNvsAndBoot60sLimit() {
  TlsscRestoreBootHoldPure st = {};
  const uint8_t frame1[6] = {0x80, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
  const uint8_t frame2[6] = {0xC0, 0x10, 0x20, 0x30, 0x40, 0x50};

  // First real frame schedules single-shot NVS persistence.
  assert(!tlsscRestoreBootHoldObserveRealFramePure(st, 6u, frame1, 1000u));
  assert(st.cacheValid && !st.nvsSaved && st.nvsPersistPending);

  // Simulate NVS write succeeding once.
  st.nvsSaved = true;
  st.nvsPersistPending = false;

  // Subsequent real frames update RAM cache but NEVER re-schedule NVS write.
  assert(!tlsscRestoreBootHoldObserveRealFramePure(st, 6u, frame2, 2000u));
  assert(st.nvsSaved && !st.nvsPersistPending);
  assert(st.cacheData[0] == 0xC0 && st.cacheData[1] == 0x10);

  // Simulate reboot: load cached frame from NVS and arm boot window.
  TlsscRestoreBootHoldPure bootSt = {};
  tlsscRestoreBootHoldLoadCachePure(bootSt, 6u, frame1);
  assert(bootSt.cacheValid && bootSt.nvsSaved && !bootSt.nvsPersistPending);
  assert(tlsscRestoreBootHoldArmPure(bootSt, TLSSC_RESTORE_HOLD_TRIGGER_BOOT, 100u, true));
  assert(bootSt.active && bootSt.triggerReason == TLSSC_RESTORE_HOLD_TRIGGER_BOOT);

  uint8_t outDlc = 0u;
  uint8_t outData[8] = {};
  uint32_t sentCount = 0u;
  // Step every 10 ms for 70 seconds: must send at 10 Hz, capped at 600 frames / 60 s.
  for (uint32_t t = 100u; t <= 70000u; t += 10u) {
    if (tlsscRestoreBootHoldStepPure(bootSt, t, true, outDlc, outData)) {
      sentCount++;
      assert(outDlc == 6u);
      assert(outData[0] == 0x9Bu);  // (0x80 & 0xC0) | 0x1B
      assert(std::memcmp(outData + 1, frame1 + 1, 5u) == 0);
    }
  }
  assert(sentCount == TLSSC_RESTORE_HOLD_MAX_FRAMES_PURE);
  assert(!bootSt.active);
}

static void testBenchResumeImmediateBackoffAndSilenceTrigger() {
  TlsscRestoreBootHoldPure st = {};
  const uint8_t frame[8] = {0x40, 1, 2, 3, 4, 5, 6, 7};
  tlsscRestoreBootHoldLoadCachePure(st, 8u, frame);
  assert(tlsscRestoreBootHoldArmPure(st, TLSSC_RESTORE_HOLD_TRIGGER_BOOT, 0u, true));

  uint8_t dlc = 0u;
  uint8_t out[8] = {};
  // Send 5 frames (t = 0, 100, 200, 300, 400 ms).
  for (uint32_t t = 0u; t <= 450u; t += 50u) {
    (void)tlsscRestoreBootHoldStepPure(st, t, true, dlc, out);
  }
  assert(st.framesSent == 5u && st.active);

  // Simulated bench / real vehicle 0x331 resumes at t=460 ms -> immediate backoff!
  assert(tlsscRestoreBootHoldObserveRealFramePure(st, 8u, frame, 460u));
  assert(!st.active);
  assert(st.holdBackoffCount == 1u);
  assert(!tlsscRestoreBootHoldStepPure(st, 500u, true, dlc, out));

  // Silence <= 15s (at t = 460 + 15000 = 15460 ms) must NOT trigger yet.
  assert(!tlsscRestoreBootHoldStepPure(st, 15460u, true, dlc, out));
  assert(!st.active);

  // Silence > 15s (at t = 15461 ms) MUST trigger 10 Hz replay immediately.
  assert(tlsscRestoreBootHoldStepPure(st, 15461u, true, dlc, out));
  assert(st.active);
  assert(st.triggerReason == TLSSC_RESTORE_HOLD_TRIGGER_SILENCE);
  assert(st.framesSent == 1u);
  assert(out[0] == 0x5Bu);  // (0x40 & 0xC0) | 0x1B

  // Run out the remaining 599 frames of the 60 s silence window.
  uint32_t extra = 0u;
  for (uint32_t t = 15561u; t <= 90000u; t += 100u) {
    if (tlsscRestoreBootHoldStepPure(st, t, true, dlc, out)) extra++;
  }
  assert(extra == 599u);
  assert(!st.active);

  // After finishing 60s/600 frames while still silent, it must NOT re-trigger infinitely.
  assert(!tlsscRestoreBootHoldStepPure(st, 120000u, true, dlc, out));
  assert(!st.active);

  // Bus recovery re-arms a fresh 60 s window even without a new real frame.
  assert(tlsscRestoreBootHoldArmPure(
      st, TLSSC_RESTORE_HOLD_TRIGGER_BUS_RECOVERY, 125000u, true));
  assert(tlsscRestoreBootHoldStepPure(st, 125000u, true, dlc, out));
  assert(st.triggerReason == TLSSC_RESTORE_HOLD_TRIGGER_BUS_RECOVERY);

  // Disabling TLSSC Restore immediately stops active replay.
  tlsscRestoreBootHoldCancelPure(st);
  assert(!st.active);
  assert(!tlsscRestoreBootHoldStepPure(st, 125100u, false, dlc, out));
}

static void testBusRecoveryConsumesSilenceTrigger() {
  TlsscRestoreBootHoldPure st = {};
  const uint8_t frame[6] = {0x80, 0x01, 0x02, 0x03, 0x04, 0x05};

  // Receive one real 0x331 frame -> silence trigger is armed.
  assert(!tlsscRestoreBootHoldObserveRealFramePure(st, 6u, frame, 1000u));
  assert(st.seenRealFrame && st.silenceTriggerArmed);

  // Bus recovery arms one 60 s / 600-frame window and consumes silenceTriggerArmed.
  assert(tlsscRestoreBootHoldArmPure(
      st, TLSSC_RESTORE_HOLD_TRIGGER_BUS_RECOVERY, 2000u, true));
  assert(!st.silenceTriggerArmed);
  assert(st.holdWindowCount == 1u);

  uint8_t dlc = 0u;
  uint8_t out[8] = {};
  uint32_t sent = 0u;
  // Step for 150 s with no new real 0x331 frames: must send strictly 1 window
  // (600 frames / 60 s), NOT a second silence-triggered window (1,200 frames).
  for (uint32_t t = 2000u; t <= 152000u; t += 10u) {
    if (tlsscRestoreBootHoldStepPure(st, t, true, dlc, out, true)) {
      sent++;
    }
  }
  assert(sent == TLSSC_RESTORE_HOLD_MAX_FRAMES_PURE);
  assert(st.holdWindowCount == 1u);
  assert(!st.active);

  // Only after a new real 0x331 arrives may >15 s silence trigger again.
  assert(!tlsscRestoreBootHoldObserveRealFramePure(st, 6u, frame, 160000u));
  assert(st.silenceTriggerArmed);
  assert(!tlsscRestoreBootHoldStepPure(st, 175000u, true, dlc, out, true));
  assert(tlsscRestoreBootHoldStepPure(st, 175001u, true, dlc, out, true));
  assert(st.triggerReason == TLSSC_RESTORE_HOLD_TRIGGER_SILENCE);
  assert(st.holdWindowCount == 2u);
}

static void testBusNotFreshBlocksReplayAndPreservesWindow() {
  TlsscRestoreBootHoldPure st = {};
  const uint8_t frame[6] = {0x40, 0x11, 0x22, 0x33, 0x44, 0x55};
  tlsscRestoreBootHoldLoadCachePure(st, 6u, frame);
  assert(tlsscRestoreBootHoldArmPure(
      st, TLSSC_RESTORE_HOLD_TRIGGER_BUS_RECOVERY, 1000u, true));

  uint8_t dlc = 0u;
  uint8_t out[8] = {};
  // Bus controller ready, but no fresh CAN B frame yet for 75 s (>60 s):
  // must emit 0 frames and keep the 60 s / 600-frame window preserved.
  for (uint32_t t = 1000u; t <= 76000u; t += 100u) {
    assert(!tlsscRestoreBootHoldStepPure(st, t, true, dlc, out, false));
  }
  assert(st.active && st.framesSent == 0u);

  // Once CAN B receives any fresh frame (busReady=true), full 600-frame
  // 10 Hz replay executes starting at t=76100 ms.
  uint32_t sent = 0u;
  for (uint32_t t = 76100u; t <= 145000u; t += 10u) {
    if (tlsscRestoreBootHoldStepPure(st, t, true, dlc, out, true)) {
      sent++;
      assert(out[0] == 0x5Bu);
    }
  }
  assert(sent == TLSSC_RESTORE_HOLD_MAX_FRAMES_PURE);
  assert(!st.active);
}

int main() {
  testCacheCodecAndProfileIsolation();
  testSingleShotNvsAndBoot60sLimit();
  testBenchResumeImmediateBackoffAndSilenceTrigger();
  testBusRecoveryConsumesSilenceTrigger();
  testBusNotFreshBlocksReplayAndPreservesWindow();
  return 0;
}
