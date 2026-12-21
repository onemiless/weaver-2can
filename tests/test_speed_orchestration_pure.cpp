#include <cassert>
#include <cstdio>
#include <cstring>
#include "../speed_orchestration_pure.h"

static uint8_t calcChecksum(uint16_t id, const uint8_t d[8], uint8_t cbyte) {
  uint8_t sum = (uint8_t)((id & 0xFFu) + ((id >> 8) & 0xFFu));
  for (uint8_t i = 0; i < 8u; ++i) {
    if (i != cbyte) sum = (uint8_t)(sum + d[i]);
  }
  return sum;
}

struct FrameGen {
  uint8_t c39b = 0, c399 = 0, c286 = 0, c118 = 0, c257 = 0, c145 = 0, c155 = 0, c2b9 = 0, c221 = 0;

  void feedAllHealthy(SpeedOrchRuntimePure &rt, uint32_t nowMs,
                      uint8_t apState = 6u, uint8_t fusedLimitKph = 30u,
                      uint8_t cruiseState = 2u, uint16_t speedHalf = 60u,
                      bool metric = true, uint8_t gear = 4u,
                      uint8_t accelRaw = 0u, bool gas = false,
                      bool brake = false, bool standstill = false,
                      uint8_t aeb = 0u, bool drive = true,
                      bool use399Only = false) {
    uint8_t d[8] = {};

    // 0x39B (Party) or 0x399 (Chassis)
    memset(d, 0, 8);
    d[0] = (uint8_t)(apState & 0x0Fu);
    d[1] = (uint8_t)((fusedLimitKph / 5u) & 0x1Fu);
    if (!use399Only) {
      d[6] = (uint8_t)((c39b++ & 0x0Fu) << 4);
      d[7] = calcChecksum(0x39Bu, d, 7u);
      speedOrchObservePartyFramePure(rt, 0x39Bu, 8u, d, nowMs);
    } else {
      d[6] = (uint8_t)((c399++ & 0x0Fu) << 4);
      d[7] = calcChecksum(0x399u, d, 7u);
      speedOrchObserveChassisFramePure(rt, 0x399u, 8u, d, nowMs);
    }

    // 0x286 DI_state
    memset(d, 0, 8);
    d[1] = (uint8_t)((c286++ & 0x0Fu) | ((cruiseState & 0x07u) << 4) | ((speedHalf & 1u) << 7));
    d[2] = (uint8_t)(speedHalf >> 1);
    d[3] = metric ? 1u : 0u;
    d[0] = calcChecksum(0x286u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x286u, 8u, d, nowMs);

    // 0x118 DI_systemStatus
    memset(d, 0, 8);
    d[1] = (uint8_t)(c118++ & 0x0Fu);
    d[2] = (uint8_t)((gear & 0x07u) << 5);
    d[4] = accelRaw;
    d[0] = calcChecksum(0x118u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x118u, 8u, d, nowMs);

    // 0x257 DI_speed
    memset(d, 0, 8);
    d[1] = (uint8_t)(c257++ & 0x0Fu);
    d[4] = gas ? 0x04u : 0x00u;
    d[0] = calcChecksum(0x257u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x257u, 8u, d, nowMs);

    // 0x145 ESP_status (1 = released, 2 = applied)
    memset(d, 0, 8);
    d[1] = (uint8_t)(c145++ & 0x0Fu);
    d[3] = (uint8_t)((brake ? 2u : 1u) << 5);
    d[0] = calcChecksum(0x145u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x145u, 8u, d, nowMs);

    // 0x155 ESP_B (bit 0 = wheelSpeedsQf, bit 1 = standstill)
    memset(d, 0, 8);
    d[5] = (uint8_t)(0x01u | (standstill ? 0x02u : 0x00u));
    d[6] = (uint8_t)((c155++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x155u, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x155u, 8u, d, nowMs);

    // 0x2B9 DAS_control
    memset(d, 0, 8);
    d[2] = (uint8_t)(aeb & 0x03u);
    d[6] = (uint8_t)((c2b9++ & 0x07u) << 5);
    d[7] = calcChecksum(0x2B9u, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x2B9u, 8u, d, nowMs);

    // 0x221 LV_powerState (power_state 3 = DRIVE)
    memset(d, 0, 8);
    d[0] = (uint8_t)((drive ? 3u : 0u) << 5);
    d[6] = (uint8_t)((c221++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x221u, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x221u, 8u, d, nowMs);
  }

  void feedIdle3c2(SpeedOrchRuntimePure &rt, uint32_t nowMs, uint8_t b7 = 0x80u) {
    uint8_t idle[8] = {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0u, b7};
    speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, idle, nowMs);
  }
};

static void testConfigValidation() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  assert(!cfg.enabled);
  assert(speedOrchConfigValidPure(cfg));
  assert(speedOrchRuleCountPure(cfg) == 0u);
  assert(speedOrchTargetKphPure(cfg, 60u) == 0u);

  // Valid rules
  cfg.offsets[5] = 5;   // limit 30 -> 35
  cfg.offsets[0] = 0;   // limit 5 -> 5
  cfg.offsets[28] = -5; // limit 145 -> 140
  assert(speedOrchConfigValidPure(cfg));
  assert(speedOrchRuleCountPure(cfg) == 3u);
  assert(speedOrchTargetKphPure(cfg, 30u) == 35u);
  assert(speedOrchTargetKphPure(cfg, 5u) == 5u);
  assert(speedOrchTargetKphPure(cfg, 145u) == 140u);
  assert(speedOrchTargetKphPure(cfg, 33u) == 0u);

  // Out-of-range targets or non-5 multiples rejected
  assert(!speedOrchOffsetValidPure(5u, -5));     // target 0 < 5
  assert(!speedOrchOffsetValidPure(145u, 5));    // target 150 > 145
  assert(!speedOrchOffsetValidPure(60u, 3));     // not multiple of 5
  assert(!speedOrchOffsetValidPure(60u, 35));    // > 30
  assert(!speedOrchOffsetValidPure(60u, -35));   // < -30
}

static void testTiltAndScrollConvergenceBothDirections() {
  for (int sign = -1; sign <= 1; sign += 2) {
    SpeedOrchConfigPure cfg;
    speedOrchConfigInitPure(cfg);
    cfg.enabled = true;
    cfg.offsets[15] = 0; // limit 80 -> target 80

    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    int current = 80 - 14 * sign; // 66 or 94 -> 14 km/h gap: two 5 km/h tilts + four 1 km/h scrolls
    uint8_t out[8] = {};

    // Prime 2 consecutive valid frames for counter continuity
    gen.feedAllHealthy(rt, 100u, 6u, 80u, 2u, (uint16_t)(current * 2));
    gen.feedIdle3c2(rt, 100u, 0x40u);
    gen.feedAllHealthy(rt, 150u, 6u, 80u, 2u, (uint16_t)(current * 2));
    // First call stabilizes target
    assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);
    // 499 ms later (continuous stream) -> still stabilizing
    gen.feedAllHealthy(rt, 600u, 6u, 80u, 2u, (uint16_t)(current * 2));
    gen.feedAllHealthy(rt, 649u, 6u, 80u, 2u, (uint16_t)(current * 2));
    assert(!speedOrchStepPure(rt, cfg, true, 649u, out));

    // 6 steps: 5, 5, 1, 1, 1, 1
    for (unsigned step = 1; step <= 6; ++step) {
      const uint32_t t = 150u + step * 500u;
      gen.feedAllHealthy(rt, t - 20u, 6u, 80u, 2u, (uint16_t)(current * 2));
      gen.feedAllHealthy(rt, t, 6u, 80u, 2u, (uint16_t)(current * 2));
      gen.feedIdle3c2(rt, t, 0x40u);
      assert(speedOrchStepPure(rt, cfg, true, t, out));
      speedOrchRecordTxResultPure(rt, true);
      const int amount = (step <= 2u) ? 5 : 1;
      assert(out[0] == 0x29u);
      assert(out[1] == (amount == 5 ? (sign > 0 ? 0x59u : 0x56u) : 0x55u));
      assert(out[3] == (amount == 5 ? 0u : (sign > 0 ? 1u : 63u)));
      assert(out[7] == 0x40u);
      // Immediate retry before feedback must be suppressed
      assert(!speedOrchStepPure(rt, cfg, true, t + 20u, out));
      current += sign * amount;
      // Deliver post-TX 0x286 readback
      gen.feedAllHealthy(rt, t + 100u, 6u, 80u, 2u, (uint16_t)(current * 2));
    }
    assert(current == 80);
    // Final check at target
    gen.feedAllHealthy(rt, 3600u, 6u, 80u, 2u, 160u);
    gen.feedAllHealthy(rt, 3650u, 6u, 80u, 2u, 160u);
    assert(!speedOrchStepPure(rt, cfg, true, 3650u, out));
    assert(!rt.wheel.blocked);
    assert(rt.wheel.pending == 0);
    assert(rt.wheel.feedbackMatched == 6u);
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_AT_TARGET);
  }
}

static void testBlocksAndCruiseExitUnlock() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[5] = 5; // 30 -> 35

  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  uint8_t out[8] = {};

  // Prime and send first +5 step
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  gen.feedAllHealthy(rt, 150u, 6u, 30u, 2u, 60u);
  assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
  gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u);
  gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 650u, out));
  speedOrchRecordTxResultPure(rt, true);

  // Feedback timeout after 1200 ms -> blocked
  gen.feedAllHealthy(rt, 1800u, 6u, 30u, 2u, 60u);
  gen.feedAllHealthy(rt, 1850u, 6u, 30u, 2u, 60u);
  assert(!speedOrchStepPure(rt, cfg, true, 1850u, out));
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT);

  // cruiseState == 0 does NOT clear block
  gen.feedAllHealthy(rt, 1950u, 6u, 30u, 0u, 60u);
  assert(!speedOrchStepPure(rt, cfg, true, 1950u, out));
  assert(rt.wheel.blocked);

  // Confirmed cruiseState == 1 clears block
  gen.feedAllHealthy(rt, 2050u, 6u, 30u, 1u, 60u);
  assert(!rt.wheel.blocked);

  // Feedback mismatch (expected +5 -> 70, got +2 -> 64) blocks
  gen.feedAllHealthy(rt, 2100u, 6u, 30u, 2u, 60u);
  gen.feedAllHealthy(rt, 2150u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 2150u);
  assert(!speedOrchStepPure(rt, cfg, true, 2150u, out));
  gen.feedAllHealthy(rt, 2600u, 6u, 30u, 2u, 60u);
  gen.feedAllHealthy(rt, 2650u, 6u, 30u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 2650u, out));
  speedOrchRecordTxResultPure(rt, true);
  gen.feedAllHealthy(rt, 2750u, 6u, 30u, 2u, 64u);
  assert(!speedOrchStepPure(rt, cfg, true, 2750u, out));
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH);

  // Driver manual wheel press/tilt/scroll on 0x3C2 blocks
  const uint8_t inputs[] = {0x56u, 0x59u, 0x65u};
  for (uint8_t b1 : inputs) {
    rt = {};
    gen = {};
    gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
    gen.feedIdle3c2(rt, 100u);
    gen.feedAllHealthy(rt, 150u, 6u, 30u, 2u, 60u);
    assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
    uint8_t pressed[8] = {0x29u, b1, 0u, 0u, 0u, 0u, 0u, 0x80u};
    speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, pressed, 650u);
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_MANUAL_WHEEL);
    gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u);
    assert(!speedOrchStepPure(rt, cfg, true, 650u, out));
  }

  // Recorded FSD session: already at 60 (40+20), driver lowers to 55 -> block, do not fight
  cfg.offsets[7] = 20; // 40 -> 60
  rt = {};
  gen = {};
  gen.feedAllHealthy(rt, 100u, 6u, 40u, 2u, 120u);
  gen.feedIdle3c2(rt, 100u);
  gen.feedAllHealthy(rt, 150u, 6u, 40u, 2u, 120u);
  assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
  gen.feedAllHealthy(rt, 650u, 6u, 40u, 2u, 120u);
  assert(!speedOrchStepPure(rt, cfg, true, 650u, out));
  gen.feedAllHealthy(rt, 750u, 6u, 40u, 2u, 110u);
  assert(!speedOrchStepPure(rt, cfg, true, 750u, out));
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_DRIVER_OVERRIDE);

  // TX failure latches block
  rt = {};
  gen = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  gen.feedAllHealthy(rt, 150u, 6u, 30u, 2u, 60u);
  assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
  gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u);
  gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 650u, out));
  speedOrchRecordTxResultPure(rt, false);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_TX_FAILED);
  assert(rt.wheel.txFail == 1u);
}

static void testSafetyGatesAndChassis399Fallback() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[5] = 5; // 30 -> 35

  // Every safety gate blocks TX
  for (int tc = 0; tc < 11; ++tc) {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
    gen.feedIdle3c2(rt, 100u);
    gen.feedAllHealthy(rt, 150u, 6u, 30u, 2u, 60u);
    assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
    switch (tc) {
      case 0: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 1u); break; // AEB
      case 1: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, false); break; // MPH
      case 2: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, true); break; // Brake
      case 3: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 2u); break; // Accel pedal
      case 4: gen.feedAllHealthy(rt, 650u, 6u, 30u, 7u, 60u); break; // Cruise state != 2
      case 5: gen.feedAllHealthy(rt, 650u, 2u, 30u, 2u, 60u); break; // AP != ACTIVE_FSD
      case 6: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 1u); break; // Gear P
      case 7: gen.feedAllHealthy(rt, 650u, 6u, 0u, 2u, 60u); break; // No speed limit
      case 8: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 0u, true); break; // Gas pressed
      case 9: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, true); break; // Standstill
      case 10: gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, false); break; // LV not drive
    }
    assert(!speedOrchStepPure(rt, cfg, true, 650u, out));
  }

  // Chassis 0x399 fallback works when Party 0x39B is absent
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  uint8_t out[8] = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, true, true);
  gen.feedIdle3c2(rt, 100u);
  gen.feedAllHealthy(rt, 150u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, true, true);
  assert(!speedOrchStepPure(rt, cfg, true, 150u, out));
  gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, true, true);
  gen.feedAllHealthy(rt, 650u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, true, true);
  assert(speedOrchStepPure(rt, cfg, true, 650u, out));
  assert(out[1] == 0x59u);

  // Unrelated switch action invalidates idle template
  uint8_t nonIdle[8] = {0x29u, 0x55u, 1u, 0u, 0u, 0u, 0u, 0x80u};
  speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, nonIdle, 700u);
  assert(!rt.wheel.idleValid);
}

int main() {
  testConfigValidation();
  testTiltAndScrollConvergenceBothDirections();
  testBlocksAndCruiseExitUnlock();
  testSafetyGatesAndChassis399Fallback();
  puts("test_speed_orchestration_pure: OK");
  return 0;
}
