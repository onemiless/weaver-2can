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
  uint8_t c39b = 0, c399 = 0, c286 = 0, c118 = 0, c257 = 0, c145 = 0, c155 = 0, c2b9 = 0;

  void feed39b(SpeedOrchRuntimePure &rt, uint32_t nowMs, uint8_t apState, uint8_t limitKph) {
    uint8_t d[8] = {};
    d[0] = (uint8_t)(apState & 0x0Fu);
    d[1] = (uint8_t)((limitKph / 5u) & 0x1Fu);
    d[6] = (uint8_t)((c39b++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x39Bu, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x39Bu, 8u, d, nowMs);
  }

  void feed399(SpeedOrchRuntimePure &rt, uint32_t nowMs, uint8_t apState, uint8_t limitKph) {
    uint8_t d[8] = {};
    d[0] = (uint8_t)(apState & 0x0Fu);
    d[1] = (uint8_t)((limitKph / 5u) & 0x1Fu);
    d[6] = (uint8_t)((c399++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x399u, d, 7u);
    speedOrchObserveChassisFramePure(rt, 0x399u, 8u, d, nowMs);
  }

  void feed286(SpeedOrchRuntimePure &rt, uint32_t nowMs, uint8_t cruiseState,
               uint16_t speedHalf, bool metric = true, bool enabled = true) {
    uint8_t d[8] = {};
    d[1] = (uint8_t)((c286++ & 0x0Fu) | ((cruiseState & 0x07u) << 4) | ((speedHalf & 1u) << 7));
    d[2] = (uint8_t)(speedHalf >> 1);
    d[3] = metric ? 1u : 0u;
    d[0] = calcChecksum(0x286u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x286u, 8u, d, nowMs, enabled);
  }

  void feedAllHealthy(SpeedOrchRuntimePure &rt, uint32_t nowMs,
                      uint8_t apState = 6u, uint8_t fusedLimitKph = 30u,
                      uint8_t cruiseState = 2u, uint16_t speedHalf = 60u,
                      bool metric = true, uint8_t gear = 4u,
                      uint8_t accelRaw = 0u, bool gas = false,
                      bool brake = false, bool standstill = false,
                      uint8_t aeb = 0u, bool use399Only = false,
                      bool enabled = true) {
    uint8_t d[8] = {};
    if (!use399Only) feed39b(rt, nowMs, apState, fusedLimitKph);
    else feed399(rt, nowMs, apState, fusedLimitKph);

    feed286(rt, nowMs, cruiseState, speedHalf, metric, enabled);

    // 0x118 DI_systemStatus
    memset(d, 0, 8);
    d[1] = (uint8_t)(c118++ & 0x0Fu);
    d[2] = (uint8_t)((gear & 0x07u) << 5);
    d[4] = accelRaw;
    d[0] = calcChecksum(0x118u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x118u, 8u, d, nowMs, enabled);

    // 0x257 DI_speed (DI_vehicleSpeed = 60 km/h -> raw = (60 + 40) / 0.08 = 1250;
    // set data[4] = 0x04 to verify bit 34 = DI_uiSpeedHighSpeed LSB never triggers PEDAL_PRESSED)
    memset(d, 0, 8);
    const uint16_t spdRaw = gas ? 500u : 1250u;
    d[1] = (uint8_t)((c257++ & 0x0Fu) | ((spdRaw & 0x0Fu) << 4));
    d[2] = (uint8_t)((spdRaw >> 4) & 0xFFu);
    d[4] = 0x04u;
    d[0] = calcChecksum(0x257u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x257u, 8u, d, nowMs, enabled);

    // 0x145 ESP_status (1 = released, 2 = applied)
    memset(d, 0, 8);
    d[1] = (uint8_t)(c145++ & 0x0Fu);
    d[3] = (uint8_t)((brake ? 2u : 1u) << 5);
    d[0] = calcChecksum(0x145u, d, 0u);
    speedOrchObservePartyFramePure(rt, 0x145u, 8u, d, nowMs, enabled);

    // 0x155 ESP_B (bit 0 = wheelSpeedsQf, bit 1 = standstill)
    memset(d, 0, 8);
    d[5] = (uint8_t)(0x01u | (standstill ? 0x02u : 0x00u));
    d[6] = (uint8_t)((c155++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x155u, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x155u, 8u, d, nowMs, enabled);

    // 0x2B9 DAS_control
    memset(d, 0, 8);
    d[2] = (uint8_t)(aeb & 0x03u);
    d[6] = (uint8_t)((c2b9++ & 0x07u) << 5);
    d[7] = calcChecksum(0x2B9u, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x2B9u, 8u, d, nowMs, enabled);
  }

  void feedIdle3c2(SpeedOrchRuntimePure &rt, uint32_t nowMs, uint8_t b7 = 0x80u) {
    uint8_t idle[8] = {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0u, b7};
    speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, idle, nowMs);
  }

  void feedScroll3c2(SpeedOrchRuntimePure &rt, uint32_t nowMs, int8_t tick, bool enabled = true) {
    uint8_t f[8] = {0x29u, 0x55u, 0u, (uint8_t)((uint8_t)tick & 0x3Fu), 0u, 0u, 0u, 0x80u};
    speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, f, nowMs, enabled);
  }

  void feedPress3c2(SpeedOrchRuntimePure &rt, uint32_t nowMs, bool enabled = true) {
    // Right scroll wheel press (swBits != 0x15, rawTick == 0)
    uint8_t f[8] = {0x29u, 0x65u, 0u, 0u, 0u, 0u, 0u, 0x80u};
    speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, f, nowMs, enabled);
  }

  void feedParty399(SpeedOrchRuntimePure &rt, uint32_t nowMs, uint8_t apState, uint8_t limitKph) {
    uint8_t d[8] = {};
    d[0] = (uint8_t)(apState & 0x0Fu);
    d[1] = (uint8_t)((limitKph / 5u) & 0x1Fu);
    d[6] = (uint8_t)((c399++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x399u, d, 7u);
    speedOrchObservePartyFramePure(rt, 0x399u, 8u, d, nowMs);
  }
};

static void testConfigValidation() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  assert(!cfg.enabled);
  assert(speedOrchConfigValidPure(cfg));
  assert(speedOrchRuleCountPure(cfg) == 0u);
  assert(speedOrchTargetKphPure(cfg, 60u) == 0u);

  cfg.offsets[5] = 5;   // 30 -> 35
  cfg.offsets[0] = 0;   // 5 -> 5
  cfg.offsets[28] = -5; // 145 -> 140
  assert(speedOrchConfigValidPure(cfg));
  assert(speedOrchRuleCountPure(cfg) == 3u);
  assert(speedOrchTargetKphPure(cfg, 30u) == 35u);
  assert(speedOrchTargetKphPure(cfg, 5u) == 5u);
  assert(speedOrchTargetKphPure(cfg, 145u) == 140u);
  assert(speedOrchTargetKphPure(cfg, 33u) == 0u);

  assert(!speedOrchOffsetValidPure(5u, -5));
  assert(!speedOrchOffsetValidPure(145u, 5));
  assert(!speedOrchOffsetValidPure(60u, 3));
  assert(!speedOrchOffsetValidPure(60u, 35));
  assert(!speedOrchOffsetValidPure(60u, -35));
}

static void testTiltAndScrollConvergenceBothDirections() {
  for (int sign = -1; sign <= 1; sign += 2) {
    SpeedOrchConfigPure cfg;
    speedOrchConfigInitPure(cfg);
    cfg.enabled = true;
    cfg.offsets[15] = 0; // limit 80 -> 80

    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    int current = 80 - 14 * sign; // 66 or 94 -> two +/-5 tilts + four +/-1 scrolls
    uint8_t out[8] = {};

    gen.feedAllHealthy(rt, 100u, 6u, 80u, 2u, (uint16_t)(current * 2));
    gen.feedIdle3c2(rt, 100u, 0x40u);
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);

    gen.feedAllHealthy(rt, 599u, 6u, 80u, 2u, (uint16_t)(current * 2));
    assert(!speedOrchStepPure(rt, cfg, true, 599u, out));

    for (unsigned step = 1; step <= 6; ++step) {
      const uint32_t t = 100u + step * 500u;
      gen.feedAllHealthy(rt, t, 6u, 80u, 2u, (uint16_t)(current * 2));
      gen.feedIdle3c2(rt, t, 0x40u);
      assert(speedOrchStepPure(rt, cfg, true, t, out));
      speedOrchRecordTxOkPure(rt);
      const int amount = (step <= 2u) ? 5 : 1;
      assert(out[0] == 0x29u);
      assert(out[1] == (amount == 5 ? (sign > 0 ? 0x59u : 0x56u) : 0x55u));
      assert(out[3] == (amount == 5 ? 0u : (sign > 0 ? 1u : 63u)));
      assert(out[7] == 0x40u);
      // Pending blocks duplicate send
      assert(!speedOrchStepPure(rt, cfg, true, t + 20u, out));
      current += sign * amount;
      // Fast feedback arrives immediately after TX -> matches via pre-TX sentDiSeq
      gen.feed286(rt, t + 5u, 2u, (uint16_t)(current * 2));
      assert(rt.wheel.pending == 0);
      assert(!rt.wheel.blocked);
    }
    assert(current == 80);
    gen.feedAllHealthy(rt, 3600u, 6u, 80u, 2u, 160u);
    assert(!speedOrchStepPure(rt, cfg, true, 3600u, out));
    assert(!rt.wheel.blocked);
    assert(rt.wheel.feedbackMatched == 6u);
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_AT_TARGET);
  }
}

static void testDevSpUpDownResumeAndLimitChangeResume() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[5] = 10; // 30 -> 40
  cfg.offsets[7] = 10; // 40 -> 50

  // 1) UP -> DOWN gesture within 1.5 s clears manual pause and ignores gesture's own 0x286 tick
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  uint8_t out[8] = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  assert(!speedOrchStepPure(rt, cfg, true, 100u, out));

  // Driver scrolls UP -> pauses current limit zone (30)
  gen.feedScroll3c2(rt, 200u, 1);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_MANUAL_WHEEL);
  assert(rt.wheel.pausedLimitKph == 30u);

  // Driver scrolls DOWN within 1500 ms -> dev-sp resume gesture
  gen.feedScroll3c2(rt, 600u, -1);
  assert(!rt.wheel.blocked);
  assert(rt.wheel.resumeWaitIdle);
  assert(speedOrchResumeGuardActivePure(rt.wheel, 700u));

  // Trailing non-zero frame of the resume gesture must NOT re-pause
  gen.feedScroll3c2(rt, 650u, -1);
  assert(!rt.wheel.blocked);

  // Idle returns, then car's 0x286 reflects the gesture's +1/-1 tick within 1200 ms guard
  gen.feedIdle3c2(rt, 700u);
  assert(!rt.wheel.resumeWaitIdle);
  gen.feedAllHealthy(rt, 750u, 6u, 30u, 2u, 62u); // changed from 60 -> 62 during guard
  assert(!rt.wheel.blocked);
  // Step stabilizes and fires +5 after 500 ms
  assert(!speedOrchStepPure(rt, cfg, true, 750u, out));
  gen.feedAllHealthy(rt, 1250u, 6u, 30u, 2u, 62u);
  assert(speedOrchStepPure(rt, cfg, true, 1250u, out));
  assert(out[1] == 0x59u);

  // 2) DOWN -> UP gesture also resumes
  rt = {};
  gen = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  gen.feedScroll3c2(rt, 200u, -1);
  assert(rt.wheel.blocked);
  gen.feedScroll3c2(rt, 1700u, 1); // exactly 1500 ms later -> resumes
  assert(!rt.wheel.blocked);

  // 3) Same direction twice or > 1500 ms stays paused
  rt = {};
  gen = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  gen.feedScroll3c2(rt, 200u, 1);
  gen.feedScroll3c2(rt, 500u, 1); // same dir
  assert(rt.wheel.blocked);
  gen.feedScroll3c2(rt, 2100u, -1); // 1600 ms > 1500 ms -> stays paused
  assert(rt.wheel.blocked);

  // 4) Driver pause auto-resumes when fused speed limit changes (30 -> 40)
  gen.feedAllHealthy(rt, 2200u, 6u, 40u, 2u, 60u);
  gen.feedIdle3c2(rt, 2200u);
  assert(!speedOrchStepPure(rt, cfg, true, 2200u, out)); // resumes & starts stabilizing for 50
  assert(!rt.wheel.blocked);
  assert(rt.wheel.target == 50u);
  gen.feedAllHealthy(rt, 2700u, 6u, 40u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 2700u, out));
  assert(out[1] == 0x59u);

  // 5) Fault lock (FEEDBACK_TIMEOUT) does NOT auto-resume on limit change or UP<->DOWN;
  //    only cruise exit (cruise == 1) or explicit Resume clears it.
  speedOrchRecordTxOkPure(rt);
  // Late feedback at exactly 1200 ms MUST lock (cannot bypass timeout!)
  gen.feed286(rt, 3900u, 2u, 70u); // 3900 - 2700 = 1200 ms
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT);
  // Limit change to 30 does NOT clear fault lock
  gen.feedAllHealthy(rt, 4000u, 6u, 30u, 2u, 70u);
  gen.feedIdle3c2(rt, 4000u);
  assert(!speedOrchStepPure(rt, cfg, true, 4000u, out));
  assert(rt.wheel.blocked);
  // UP -> DOWN does NOT clear fault lock
  gen.feedScroll3c2(rt, 4100u, 1);
  gen.feedScroll3c2(rt, 4300u, -1);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT);
  // Explicit web Resume clears fault lock
  speedOrchResumePure(rt.wheel, 4400u, true, false);
  assert(!rt.wheel.blocked);
}

static void testRecoveryWithPendingAndTxRollbackAndDisabledOverride() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[5] = 5; // 30 -> 35

  // 1) CAN recovery while pending != 0 MUST latch FEEDBACK_TIMEOUT so no second +5 fires
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  uint8_t out[8] = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
  gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 600u, out));
  speedOrchRecordTxOkPure(rt);
  assert(rt.wheel.pending == 5);
  speedOrchRuntimeInvalidatePure(rt);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT);
  assert(rt.wheel.pending == 0);

  // 2) Config save never clears active lock
  speedOrchWheelConfigUpdatedPure(rt.wheel, true);
  assert(rt.wheel.blocked);

  // 3) Cruise exit (cruise == 1) clears fault lock
  gen.feed286(rt, 700u, 1u, 60u);
  assert(!rt.wheel.blocked);

  // 4) Real TX failure rolls back pending and latches TX_FAILED
  gen.feedAllHealthy(rt, 800u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 800u);
  assert(!speedOrchStepPure(rt, cfg, true, 800u, out));
  gen.feedAllHealthy(rt, 1300u, 6u, 30u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 1300u, out));
  speedOrchRollbackTxFailPure(rt);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_TX_FAILED);
  assert(rt.wheel.pending == 0);
  assert(rt.wheel.txFail == 1u);

  // 5) Speed change while disabled does NOT falsely lock DRIVER_OVERRIDE
  rt = {};
  gen = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, false, false);
  gen.feedAllHealthy(rt, 200u, 6u, 30u, 2u, 70u, true, 4u, 0u, false, false, false, 0u, false, false);
  assert(!rt.wheel.blocked);
}

static void testPracticalSafetyGatesAndMcpDropTolerance() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[5] = 5; // 30 -> 35

  // Every safety gate reports its exact gateReason on continuous streams
  struct Case { uint8_t expected; };
  const Case cases[] = {
    {SPEED_ORCH_GATE_AEB},            // 0: AEB
    {SPEED_ORCH_GATE_NOT_KPH},        // 1: MPH
    {SPEED_ORCH_GATE_BRAKE_OR_STOP},  // 2: Brake
    {SPEED_ORCH_GATE_PEDAL_PRESSED},  // 3: Accel pedal
    {SPEED_ORCH_GATE_NO_CRUISE},      // 4: Cruise state != 2
    {SPEED_ORCH_GATE_NO_FSD},         // 5: AP != ACTIVE_FSD
    {SPEED_ORCH_GATE_NO_GEAR_D},      // 6: Gear P
    {SPEED_ORCH_GATE_NO_LIMIT},       // 7: No speed limit
    {SPEED_ORCH_GATE_BRAKE_OR_STOP},  // 8: Standstill
  };
  for (int tc = 0; tc < 9; ++tc) {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
    gen.feedIdle3c2(rt, 100u);
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    switch (tc) {
      case 0: gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 1u); break;
      case 1: gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, false); break;
      case 2: gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, true); break;
      case 3: gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 4u, 2u); break;
      case 4: gen.feedAllHealthy(rt, 600u, 6u, 30u, 7u, 60u); break;
      case 5: gen.feedAllHealthy(rt, 600u, 2u, 30u, 2u, 60u); break;
      case 6: gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 1u); break;
      case 7: gen.feedAllHealthy(rt, 600u, 6u, 0u, 2u, 60u); break;
      case 8: gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, true); break;
    }
    assert(!speedOrchStepPure(rt, cfg, true, 600u, out));
    assert(rt.wheel.gateReason == cases[tc].expected);
  }

  // 0x257 moving fallback when 0x155 ESP_B is absent: stopped (raw 500) blocks, moving (raw 1250) fires
  {
    SpeedOrchRuntimePure rt = {};
    speedOrchRuntimeResetPure(rt, false);
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_DISABLED);
    FrameGen gen;
    uint8_t out[8] = {};
    auto feedNo155 = [&](uint32_t nowMs, uint16_t spdRaw) {
      uint8_t d[8] = {};
      gen.feed39b(rt, nowMs, 6u, 30u);
      gen.feed286(rt, nowMs, 2u, 60u, true, true);
      memset(d, 0, 8); d[1] = gen.c118++ & 0x0Fu; d[2] = 4u << 5; d[4] = 0u;
      d[0] = calcChecksum(0x118u, d, 0u);
      speedOrchObservePartyFramePure(rt, 0x118u, 8u, d, nowMs, true);
      memset(d, 0, 8);
      d[1] = (uint8_t)((gen.c257++ & 0x0Fu) | ((spdRaw & 0x0Fu) << 4));
      d[2] = (uint8_t)((spdRaw >> 4) & 0xFFu);
      d[4] = 0x04u; // odd UI speed bit 34 must NOT trigger PEDAL_PRESSED
      d[0] = calcChecksum(0x257u, d, 0u);
      speedOrchObservePartyFramePure(rt, 0x257u, 8u, d, nowMs, true);
      memset(d, 0, 8); d[1] = gen.c145++ & 0x0Fu; d[3] = 1u << 5;
      d[0] = calcChecksum(0x145u, d, 0u);
      speedOrchObservePartyFramePure(rt, 0x145u, 8u, d, nowMs, true);
      memset(d, 0, 8); d[6] = (gen.c2b9++ & 0x07u) << 5;
      d[7] = calcChecksum(0x2B9u, d, 7u);
      speedOrchObservePartyFramePure(rt, 0x2B9u, 8u, d, nowMs, true);
      gen.feedIdle3c2(rt, nowMs);
    };
    feedNo155(100u, 500u); // 0 km/h -> BRAKE_OR_STOP
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_BRAKE_OR_STOP);
    feedNo155(200u, 1250u); // 60 km/h -> starts stabilizing
    assert(!speedOrchStepPure(rt, cfg, true, 200u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);
    feedNo155(700u, 1250u); // after 500 ms -> fires +5
    assert(speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(out[1] == 0x59u);
  }

  // Cruise speed change while not tracking a rule (target == 0) must NOT falsely lock DRIVER_OVERRIDE
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
    gen.feedIdle3c2(rt, 100u);
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    assert(rt.wheel.target == 35u);
    // Enter an unconfigured limit zone (80 km/h has no rule) -> target clears to 0
    gen.feedAllHealthy(rt, 200u, 6u, 80u, 2u, 60u);
    assert(!speedOrchStepPure(rt, cfg, true, 200u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_NO_RULE);
    assert(rt.wheel.target == 0u);
    // Car changes cruise speed in the unconfigured zone -> must NOT lock DRIVER_OVERRIDE
    gen.feedAllHealthy(rt, 300u, 6u, 80u, 2u, 160u);
    assert(!rt.wheel.blocked);
    // Re-enter configured 30 km/h zone -> orchestrates cleanly
    gen.feedAllHealthy(rt, 400u, 6u, 30u, 2u, 80u);
    assert(!speedOrchStepPure(rt, cfg, true, 400u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);
    gen.feedAllHealthy(rt, 900u, 6u, 30u, 2u, 80u);
    assert(speedOrchStepPure(rt, cfg, true, 900u, out));
    assert(out[1] == 0x56u); // 40 -> 35 (-5)
  }

  // MCP2515 drop tolerance: counter skip of +2 on fast streams does NOT invalidate freshness
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  uint8_t out[8] = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u);
  gen.feedIdle3c2(rt, 100u);
  assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
  // Simulate dropped frames (counters jump by +3) and 400 ms gap (still <= 500 ms)
  gen.c118 += 3; gen.c257 += 3; gen.c145 += 3; gen.c155 += 3; gen.c2b9 += 3;
  gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u);
  assert(speedOrchStepPure(rt, cfg, true, 600u, out));
  assert(out[1] == 0x59u);

  // Chassis 0x399 automatic fallback when 0x39B is absent or stale
  rt = {};
  gen = {};
  gen.feedAllHealthy(rt, 100u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, true);
  gen.feedIdle3c2(rt, 100u);
  assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
  gen.feedAllHealthy(rt, 600u, 6u, 30u, 2u, 60u, true, 4u, 0u, false, false, false, 0u, true);
  assert(speedOrchStepPure(rt, cfg, true, 600u, out));
  assert(out[1] == 0x59u);
}

static void testOpusReviewFixes() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[11] = 5;  // 60 -> 65
  cfg.offsets[15] = 10; // 80 -> 90

  // 1) Car's own set-speed change after limit transition (60 -> 80) must NOT latch DRIVER_OVERRIDE
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 60u, 2u, 130u); // at target 65
    gen.feedIdle3c2(rt, 100u);
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    // Fused limit changes 60 -> 80 (target becomes 90)
    gen.feedAllHealthy(rt, 600u, 6u, 80u, 2u, 130u);
    gen.feedIdle3c2(rt, 600u);
    assert(!speedOrchStepPure(rt, cfg, true, 600u, out));
    assert(rt.wheel.target == 90u);
    // 300 ms later, car's FSD itself updates cruise set speed 65 -> 80 on 0x286
    gen.feedAllHealthy(rt, 900u, 6u, 80u, 2u, 160u);
    gen.feedIdle3c2(rt, 900u);
    assert(!rt.wheel.blocked);
    // Stabilization was reset to 900 ms, so at 1300 ms still stabilizing, at 1400 ms fires +5 toward 90
    gen.feedAllHealthy(rt, 1300u, 6u, 80u, 2u, 160u);
    assert(!speedOrchStepPure(rt, cfg, true, 1300u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);
    gen.feedAllHealthy(rt, 1400u, 6u, 80u, 2u, 160u);
    gen.feedIdle3c2(rt, 1400u);
    assert(speedOrchStepPure(rt, cfg, true, 1400u, out));
    assert(out[1] == 0x59u);
  }

  // 2) Right-wheel press engaging FSD (trailing press frame after cruise==2 before idle) must NOT pause
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 60u, 1u, 120u); // cruise off
    gen.feedPress3c2(rt, 120u, true);                // driver presses wheel to engage
    gen.feedAllHealthy(rt, 150u, 6u, 60u, 2u, 120u); // cruise engages
    gen.feedPress3c2(rt, 180u, true);                // trailing pressed frame before release
    assert(!rt.wheel.blocked);
    gen.feedIdle3c2(rt, 220u);                       // wheel released -> idle seen in cruise
    assert(rt.wheel.seenIdleInCruise);
    assert(!speedOrchStepPure(rt, cfg, true, 220u, out));
    gen.feedAllHealthy(rt, 720u, 6u, 60u, 2u, 120u);
    gen.feedIdle3c2(rt, 720u);
    assert(speedOrchStepPure(rt, cfg, true, 720u, out));
    assert(out[1] == 0x59u);
    // Once idle has been seen in cruise, a subsequent wheel press DOES pause
    gen.feedPress3c2(rt, 800u, true);
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_MANUAL_WHEEL);
  }

  // 3) Wheel input while disabled must NOT latch a pause before enabling
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 60u, 2u, 120u, true, 4u, 0u, false, false, false, 0u, false, false);
    gen.feedIdle3c2(rt, 100u);
    gen.feedScroll3c2(rt, 150u, 1, false);
    assert(!rt.wheel.blocked);
    gen.feedIdle3c2(rt, 200u);
    // Now user enables speed orchestration -> should work immediately without BLOCKED
    assert(!speedOrchStepPure(rt, cfg, true, 200u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);
    gen.feedAllHealthy(rt, 700u, 6u, 60u, 2u, 120u);
    gen.feedIdle3c2(rt, 700u);
    assert(speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(out[1] == 0x59u);
  }

  // 4) Party 0x399/8 fallback (e.g. Model YL) works when 0x39B and Chassis 0x399 are absent
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    auto feedWithParty399 = [&](uint32_t t) {
      gen.feedAllHealthy(rt, t, 6u, 60u, 2u, 120u, true, 4u, 0u, false, false, false, 0u, true);
      rt.sig.das399 = SpeedOrchRxSlotPure{}; // remove chassis 0x399
      gen.feedParty399(rt, t, 6u, 60u);
      gen.feedIdle3c2(rt, t);
    };
    feedWithParty399(100u);
    uint8_t ap = 0, lim = 0, src = 0;
    assert(speedOrchActiveDasSourcePure(rt.sig, 100u, ap, lim, src));
    assert(src == SPEED_ORCH_DAS_PARTY_399 && ap == 6u && lim == 60u);
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    feedWithParty399(600u);
    assert(speedOrchStepPure(rt, cfg, true, 600u, out));
    assert(out[1] == 0x59u);
  }

  // 5) Pause taken while fused limit is 0 adopts first known limit, then resumes on next change
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 0u, 2u, 120u);
    gen.feedIdle3c2(rt, 100u);
    gen.feedScroll3c2(rt, 150u, 1, true);
    assert(rt.wheel.blocked && rt.wheel.pausedLimitKph == 0u);
    // First known limit (60) is adopted as paused zone -> stays paused
    gen.feedAllHealthy(rt, 200u, 6u, 60u, 2u, 120u);
    gen.feedIdle3c2(rt, 200u);
    assert(!speedOrchStepPure(rt, cfg, true, 200u, out));
    assert(rt.wheel.blocked && rt.wheel.pausedLimitKph == 60u);
    // Next limit change (60 -> 80) auto-resumes!
    gen.feedAllHealthy(rt, 300u, 6u, 80u, 2u, 120u);
    gen.feedIdle3c2(rt, 300u);
    assert(!speedOrchStepPure(rt, cfg, true, 300u, out));
    assert(!rt.wheel.blocked && rt.wheel.target == 90u);
  }

  // 6) Transient TWAI queue full (rollbackTxBusy) retries after 500 ms and hard-locks only on 3rd streak
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    uint8_t out[8] = {};
    gen.feedAllHealthy(rt, 100u, 6u, 60u, 2u, 120u);
    gen.feedIdle3c2(rt, 100u);
    assert(!speedOrchStepPure(rt, cfg, true, 100u, out));
    // Attempt 1 & 2 busy -> not blocked, retries after 500 ms
    const uint32_t retryTimes[2] = {600u, 1100u};
    for (uint32_t t : retryTimes) {
      gen.feedAllHealthy(rt, t, 6u, 60u, 2u, 120u);
      gen.feedIdle3c2(rt, t);
      assert(speedOrchStepPure(rt, cfg, true, t, out));
      speedOrchRollbackTxBusyPure(rt, t);
      assert(!rt.wheel.blocked && rt.wheel.pending == 0);
    }
    // Attempt 3 busy -> hard-locks TX_FAILED
    gen.feedAllHealthy(rt, 1600u, 6u, 60u, 2u, 120u);
    gen.feedIdle3c2(rt, 1600u);
    assert(speedOrchStepPure(rt, cfg, true, 1600u, out));
    speedOrchRollbackTxBusyPure(rt, 1600u);
    assert(rt.wheel.blocked && rt.wheel.blockReason == SPEED_ORCH_BLOCK_TX_FAILED);
  }
}

int main() {
  testConfigValidation();
  testTiltAndScrollConvergenceBothDirections();
  testDevSpUpDownResumeAndLimitChangeResume();
  testRecoveryWithPendingAndTxRollbackAndDisabledOverride();
  testPracticalSafetyGatesAndMcpDropTolerance();
  testOpusReviewFixes();
  puts("test_speed_orchestration_pure: OK");
  return 0;
}
