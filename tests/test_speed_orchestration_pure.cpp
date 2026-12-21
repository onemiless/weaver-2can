#include <cassert>
#include <cstdio>
#include <cstring>
#include "../speed_orchestration_pure.h"

static uint8_t calcChecksum(uint16_t id, const uint8_t *d, uint8_t len, uint8_t cbyte) {
  uint8_t sum = (uint8_t)((id & 0xFFu) + ((id >> 8) & 0xFFu));
  for (uint8_t i = 0; i < len; ++i) {
    if (i != cbyte) sum = (uint8_t)(sum + d[i]);
  }
  return sum;
}

// Vehicle state fed on every tick. Defaults = healthy FSD cruise at 30 km/h limit.
struct Scene {
  uint8_t apState = 6u;
  uint8_t limitKph = 30u;
  uint8_t cruiseState = 2u;
  uint16_t speedHalf = 60u;
  bool metric = true;
  uint8_t gear = 4u;
  uint8_t accelRaw = 0u;
  bool gas = false;
  bool brake = false;
  bool standstill = false;
  uint8_t aeb = 0u;
  bool drive = true;
  bool send39b = true;
  bool send399 = false;
  uint8_t ap399 = 6u;        // 0x399 fields when sent alongside 0x39B
  uint8_t limit399 = 30u;
  bool corrupt39b = false;
  bool steeringFault = false;
  uint8_t eacStatus = 2u;
  bool send370 = true;
  bool send488 = true;
  bool send286 = true;
  bool idle3c2 = true;
  uint8_t idleB7 = 0x80u;
};

struct FrameGen {
  uint8_t c39b = 0, c399 = 0, c286 = 0, c118 = 0, c257 = 0, c145 = 0, c155 = 0, c2b9 = 0,
          c221 = 0, c370 = 0, c488 = 0;
  uint32_t last286Ms = 0;

  void send286(SpeedOrchRuntimePure &rt, const Scene &sc, uint32_t t) {
    uint8_t d[8] = {};
    d[1] = (uint8_t)((c286++ & 0x0Fu) | ((sc.cruiseState & 0x07u) << 4) | ((sc.speedHalf & 1u) << 7));
    d[2] = (uint8_t)(sc.speedHalf >> 1);
    d[3] = sc.metric ? 1u : 0u;
    d[0] = calcChecksum(0x286u, d, 8u, 0u);
    speedOrchObservePartyFramePure(rt, 0x286u, 8u, d, t);
    last286Ms = t;
  }

  void tick(SpeedOrchRuntimePure &rt, const Scene &sc, uint32_t t) {
    uint8_t d[8] = {};
    if (sc.send39b) {
      memset(d, 0, 8);
      d[0] = (uint8_t)(sc.apState & 0x0Fu);
      d[1] = (uint8_t)((sc.limitKph / 5u) & 0x1Fu);
      d[6] = (uint8_t)((c39b++ & 0x0Fu) << 4);
      d[7] = calcChecksum(0x39Bu, d, 8u, 7u);
      if (sc.corrupt39b) d[7] ^= 0x5Au;
      speedOrchObservePartyFramePure(rt, 0x39Bu, 8u, d, t);
    }
    if (sc.send399) {
      memset(d, 0, 8);
      d[0] = (uint8_t)(sc.ap399 & 0x0Fu);
      d[1] = (uint8_t)((sc.limit399 / 5u) & 0x1Fu);
      d[6] = (uint8_t)((c399++ & 0x0Fu) << 4);
      d[7] = calcChecksum(0x399u, d, 8u, 7u);
      speedOrchObserveChassisFramePure(rt, 0x399u, 8u, d, t);
    }
    if (sc.send286 && (last286Ms == 0u || t - last286Ms >= 80u)) send286(rt, sc, t);

    memset(d, 0, 8);
    d[1] = (uint8_t)(c118++ & 0x0Fu);
    d[2] = (uint8_t)((sc.gear & 0x07u) << 5);
    d[4] = sc.accelRaw;
    d[0] = calcChecksum(0x118u, d, 8u, 0u);
    speedOrchObservePartyFramePure(rt, 0x118u, 8u, d, t);

    memset(d, 0, 8);
    d[1] = (uint8_t)(c257++ & 0x0Fu);
    d[4] = sc.gas ? 0x04u : 0x00u;
    d[0] = calcChecksum(0x257u, d, 8u, 0u);
    speedOrchObservePartyFramePure(rt, 0x257u, 8u, d, t);

    memset(d, 0, 8);
    d[1] = (uint8_t)(c145++ & 0x0Fu);
    d[3] = (uint8_t)((sc.brake ? 2u : 1u) << 5);
    d[0] = calcChecksum(0x145u, d, 8u, 0u);
    speedOrchObservePartyFramePure(rt, 0x145u, 8u, d, t);

    memset(d, 0, 8);
    d[5] = (uint8_t)(0x01u | (sc.standstill ? 0x02u : 0x00u));
    d[6] = (uint8_t)((c155++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x155u, d, 8u, 7u);
    speedOrchObservePartyFramePure(rt, 0x155u, 8u, d, t);

    memset(d, 0, 8);
    d[2] = (uint8_t)(sc.aeb & 0x03u);
    d[6] = (uint8_t)((c2b9++ & 0x07u) << 5);
    d[7] = calcChecksum(0x2B9u, d, 8u, 7u);
    speedOrchObservePartyFramePure(rt, 0x2B9u, 8u, d, t);

    memset(d, 0, 8);
    d[0] = (uint8_t)((sc.drive ? 3u : 0u) << 5);
    d[6] = (uint8_t)((c221++ & 0x0Fu) << 4);
    d[7] = calcChecksum(0x221u, d, 8u, 7u);
    speedOrchObservePartyFramePure(rt, 0x221u, 8u, d, t);

    if (sc.send370) {
      memset(d, 0, 8);
      d[0] = sc.steeringFault ? 0x04u : 0x00u;
      d[6] = (uint8_t)(((sc.eacStatus & 0x07u) << 5) | (c370++ & 0x0Fu));
      d[7] = calcChecksum(0x370u, d, 8u, 7u);
      speedOrchObservePartyFramePure(rt, 0x370u, 8u, d, t);
    }
    if (sc.send488) {
      memset(d, 0, 8);
      d[2] = (uint8_t)(c488++ & 0x0Fu);
      d[3] = calcChecksum(0x488u, d, 4u, 3u);
      speedOrchObservePartyFramePure(rt, 0x488u, 4u, d, t);
    }
    if (sc.idle3c2) {
      uint8_t idle[8] = {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0u, sc.idleB7};
      speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, idle, t);
    }
  }

  // Continuous stream every 20 ms in (from, to].
  void run(SpeedOrchRuntimePure &rt, const Scene &sc, uint32_t from, uint32_t to) {
    for (uint32_t t = from + 20u; t <= to; t += 20u) tick(rt, sc, t);
  }
};

static SpeedOrchConfigPure cfg30to35() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  cfg.enabled = true;
  cfg.offsets[5] = 5; // 30 -> 35
  return cfg;
}

// Prime healthy stream to t=200 and establish target (STABILIZING at 200).
static void primeStabilized(SpeedOrchRuntimePure &rt, FrameGen &gen, const Scene &sc,
                            const SpeedOrchConfigPure &cfg) {
  uint8_t out[8] = {};
  gen.run(rt, sc, 0u, 200u);
  assert(!speedOrchStepPure(rt, cfg, true, 200u, out));
  assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);
}

static void testConfigValidation() {
  SpeedOrchConfigPure cfg;
  speedOrchConfigInitPure(cfg);
  assert(!cfg.enabled);
  assert(speedOrchConfigValidPure(cfg));
  assert(speedOrchRuleCountPure(cfg) == 0u);
  assert(speedOrchTargetKphPure(cfg, 60u) == 0u);

  cfg.offsets[5] = 5;
  cfg.offsets[0] = 0;
  cfg.offsets[28] = -5;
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
    cfg.offsets[15] = 0; // 80 -> 80

    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.limitKph = 80u;
    sc.idleB7 = 0x40u;
    int current = 80 - 14 * sign;
    sc.speedHalf = (uint16_t)(current * 2);
    uint8_t out[8] = {};
    primeStabilized(rt, gen, sc, cfg);
    gen.run(rt, sc, 200u, 680u);
    assert(!speedOrchStepPure(rt, cfg, true, 680u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_STABILIZING);

    uint32_t t = 700u;
    gen.run(rt, sc, 680u, t);
    for (unsigned step = 1; step <= 6; ++step) {
      assert(speedOrchStepPure(rt, cfg, true, t, out));
      speedOrchRecordTxResultPure(rt, SPEED_ORCH_TX_OK, t);
      const int amount = (step <= 2u) ? 5 : 1;
      assert(out[0] == 0x29u);
      assert(out[1] == (amount == 5 ? (sign > 0 ? 0x59u : 0x56u) : 0x55u));
      assert(out[3] == (amount == 5 ? 0u : (sign > 0 ? 1u : 63u)));
      assert(out[7] == 0x40u);
      assert(!speedOrchStepPure(rt, cfg, true, t, out));
      assert(rt.wheel.gateReason == SPEED_ORCH_GATE_PENDING_FEEDBACK);
      current += sign * amount;
      sc.speedHalf = (uint16_t)(current * 2);
      gen.run(rt, sc, t, t + 500u);
      t += 500u;
      assert(rt.wheel.pending == 0);
      assert(!rt.wheel.blocked);
    }
    assert(current == 80);
    assert(!speedOrchStepPure(rt, cfg, true, t, out));
    assert(rt.wheel.feedbackMatched == 6u);
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_AT_TARGET);
  }
}

// Sends one +5 step at t=700 (TX ok).
static void sendFirstStep(SpeedOrchRuntimePure &rt, FrameGen &gen, const Scene &sc,
                          const SpeedOrchConfigPure &cfg) {
  uint8_t out[8] = {};
  primeStabilized(rt, gen, sc, cfg);
  gen.run(rt, sc, 200u, 700u);
  assert(speedOrchStepPure(rt, cfg, true, 700u, out));
  speedOrchRecordTxResultPure(rt, SPEED_ORCH_TX_OK, 700u);
  assert(rt.wheel.pending == 5);
}

static void testBlocksAndCruiseExitUnlock() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  uint8_t out[8] = {};
  {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sendFirstStep(rt, gen, sc, cfg);
    gen.run(rt, sc, 700u, 1900u);
    assert(!speedOrchStepPure(rt, cfg, true, 1900u, out));
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_TIMEOUT);
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_BLOCKED);

    sc.cruiseState = 0u;
    gen.run(rt, sc, 1900u, 2300u);
    assert(!speedOrchStepPure(rt, cfg, true, 2300u, out));
    assert(rt.wheel.blocked);

    // Continuous validated cruise==1 clears the lock.
    sc.cruiseState = 1u;
    gen.run(rt, sc, 2300u, 2500u);
    assert(!rt.wheel.blocked);
  }
  {
    // Feedback mismatch: expected +5 (70), got +2 (64).
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sendFirstStep(rt, gen, sc, cfg);
    sc.speedHalf = 64u;
    gen.run(rt, sc, 700u, 900u);
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_FEEDBACK_MISMATCH);
  }
  const uint8_t inputs[] = {0x56u, 0x59u, 0x65u};
  for (uint8_t b1 : inputs) {
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    primeStabilized(rt, gen, sc, cfg);
    uint8_t pressed[8] = {0x29u, b1, 0u, 0u, 0u, 0u, 0u, 0x80u};
    speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, pressed, 210u);
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_MANUAL_WHEEL);
    gen.run(rt, sc, 200u, 700u);
    assert(!speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_BLOCKED);
  }
  {
    // Already at 60 (40+20), driver lowers to 55 -> override block.
    SpeedOrchConfigPure cfg2 = cfg;
    cfg2.offsets[7] = 20;
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.limitKph = 40u;
    sc.speedHalf = 120u;
    primeStabilized(rt, gen, sc, cfg2);
    gen.run(rt, sc, 200u, 700u);
    assert(!speedOrchStepPure(rt, cfg2, true, 700u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_AT_TARGET);
    sc.speedHalf = 110u;
    gen.run(rt, sc, 700u, 900u);
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_DRIVER_OVERRIDE);
  }
}

static void testDiscontinuousCruiseExitKeepsLock() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  Scene sc;
  primeStabilized(rt, gen, sc, cfg);
  uint8_t pressed[8] = {0x29u, 0x59u, 0u, 0u, 0u, 0u, 0u, 0x80u};
  speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, pressed, 210u);
  assert(rt.wheel.blocked);

  // Single cruise==1 frame after a 0x286 gap (> 500 ms) restarts continuity: no unlock.
  sc.send286 = false;
  gen.run(rt, sc, 200u, 1000u);
  sc.cruiseState = 1u;
  gen.send286(rt, sc, 1000u);
  assert(rt.wheel.blocked);
  // Bad checksum then a single good cruise==1 frame: still no unlock.
  uint8_t bad[8] = {0u, 0x10u, 0u, 1u, 0u, 0u, 0u, 0u};
  speedOrchObservePartyFramePure(rt, 0x286u, 8u, bad, 1100u);
  gen.send286(rt, sc, 1200u);
  assert(rt.wheel.blocked);
  // Third continuous frame reaches the minimum sample count: unlock.
  gen.send286(rt, sc, 1300u);
  assert(rt.wheel.blocked);
  gen.send286(rt, sc, 1400u);
  assert(!rt.wheel.blocked);
}

static void testLockSurvivesRecoveryAndConfig() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  Scene sc;
  primeStabilized(rt, gen, sc, cfg);
  uint8_t pressed[8] = {0x29u, 0x56u, 0u, 0u, 0u, 0u, 0u, 0x80u};
  speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, pressed, 210u);
  assert(rt.wheel.blocked);
  const uint16_t baseline = rt.wheel.observedHalf;
  assert(baseline == 60u);

  speedOrchRuntimeInvalidatePure(rt);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_MANUAL_WHEEL);
  assert(rt.wheel.observedHalf == baseline);
  assert(!rt.wheel.idleValid);

  speedOrchWheelSoftResetPure(rt.wheel);
  assert(rt.wheel.blocked);
  assert(rt.wheel.observedHalf == baseline);

  uint8_t out[8] = {};
  gen = FrameGen{};
  gen.run(rt, sc, 1000u, 1700u);
  assert(!speedOrchStepPure(rt, cfg, true, 1700u, out));
  assert(rt.wheel.gateReason == SPEED_ORCH_GATE_BLOCKED);
}

static void testIntermediate286Override() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  Scene sc;
  primeStabilized(rt, gen, sc, cfg);
  // Speed blips 60 -> 62 -> 60 between two step() calls.
  sc.speedHalf = 62u;
  gen.send286(rt, sc, 300u);
  sc.speedHalf = 60u;
  gen.send286(rt, sc, 400u);
  assert(rt.wheel.blocked);
  assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_DRIVER_OVERRIDE);

  // A 0x286 update between step() and TX admission is an override, never feedback.
  SpeedOrchRuntimePure rt2 = {};
  FrameGen gen2;
  Scene sc2;
  uint8_t out[8] = {};
  primeStabilized(rt2, gen2, sc2, cfg);
  gen2.run(rt2, sc2, 200u, 700u);
  assert(speedOrchStepPure(rt2, cfg, true, 700u, out));
  sc2.speedHalf = 70u;
  gen2.send286(rt2, sc2, 705u);
  speedOrchRecordTxResultPure(rt2, SPEED_ORCH_TX_OK, 710u);
  assert(rt2.wheel.blocked);
  assert(rt2.wheel.blockReason == SPEED_ORCH_BLOCK_DRIVER_OVERRIDE);
  assert(rt2.wheel.feedbackMatched == 0u);
}

static void testDas39b399Selection() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  uint8_t out[8] = {};
  {
    // 0x399 fallback when 0x39B never seen.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.send39b = false;
    sc.send399 = true;
    primeStabilized(rt, gen, sc, cfg);
    gen.run(rt, sc, 200u, 700u);
    assert(speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(out[1] == 0x59u);
  }
  {
    // 0x39B seen then stale: fail closed, no fallback.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.send399 = true;
    primeStabilized(rt, gen, sc, cfg);
    sc.send39b = false;
    gen.run(rt, sc, 200u, 1500u);
    assert(!speedOrchStepPure(rt, cfg, true, 1500u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_NO_DAS);
  }
  {
    // 0x39B only ever corrupt: still no fallback.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.send399 = true;
    sc.corrupt39b = true;
    gen.run(rt, sc, 0u, 700u);
    assert(!speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_NO_DAS);
  }
  {
    // 0x39B valid then corrupt: no fallback.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.send399 = true;
    primeStabilized(rt, gen, sc, cfg);
    sc.corrupt39b = true;
    gen.run(rt, sc, 200u, 700u);
    assert(!speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_NO_DAS);
  }
  for (int mode = 0; mode < 2; ++mode) {
    // Both fresh but disagree on AP state / fused limit: DAS_CONFLICT.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    sc.send399 = true;
    if (mode == 0) sc.ap399 = 2u; else sc.limit399 = 40u;
    gen.run(rt, sc, 0u, 700u);
    assert(!speedOrchStepPure(rt, cfg, true, 700u, out));
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_DAS_CONFLICT);
  }
}

static void testSafetyGates() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  struct Case { int id; uint8_t gate; };
  const Case cases[] = {
    {0, SPEED_ORCH_GATE_AEB},
    {1, SPEED_ORCH_GATE_NOT_KPH},
    {2, SPEED_ORCH_GATE_BRAKE_OR_STOP},
    {3, SPEED_ORCH_GATE_PEDAL_PRESSED},
    {4, SPEED_ORCH_GATE_NO_CRUISE},
    {5, SPEED_ORCH_GATE_NO_FSD},
    {6, SPEED_ORCH_GATE_NO_GEAR_D},
    {7, SPEED_ORCH_GATE_NO_LIMIT},
    {8, SPEED_ORCH_GATE_PEDAL_PRESSED},
    {9, SPEED_ORCH_GATE_BRAKE_OR_STOP},
    {10, SPEED_ORCH_GATE_NO_LV_DRIVE},
    {11, SPEED_ORCH_GATE_STEERING}, // 0x370 steering_fault
    {12, SPEED_ORCH_GATE_STEERING}, // 0x370 eac_status FAULT
    {13, SPEED_ORCH_GATE_STEERING}, // 0x370 stale
    {14, SPEED_ORCH_GATE_STEERING}, // 0x488 stale
    {15, SPEED_ORCH_GATE_NO_SWITCH_IDLE},
    {16, SPEED_ORCH_GATE_NO_DI_STATE},
    {17, SPEED_ORCH_GATE_NO_RULE},
    {18, SPEED_ORCH_GATE_BUS_NOT_READY},
    {19, SPEED_ORCH_GATE_DISABLED},
  };
  for (const Case &c : cases) {
    SpeedOrchConfigPure cf = cfg;
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    bool busReady = true;
    uint8_t out[8] = {};
    primeStabilized(rt, gen, sc, cf);
    switch (c.id) {
      case 0: sc.aeb = 1u; break;
      case 1: sc.metric = false; break;
      case 2: sc.brake = true; break;
      case 3: sc.accelRaw = 2u; break;
      case 4: sc.cruiseState = 7u; break;
      case 5: sc.apState = 2u; break;
      case 6: sc.gear = 1u; break;
      case 7: sc.limitKph = 0u; break;
      case 8: sc.gas = true; break;
      case 9: sc.standstill = true; break;
      case 10: sc.drive = false; break;
      case 11: sc.steeringFault = true; break;
      case 12: sc.eacStatus = SPEED_ORCH_EAC_FAULT; break;
      case 13: sc.send370 = false; break;
      case 14: sc.send488 = false; break;
      case 15: sc.idle3c2 = false; break;
      case 16: sc.send286 = false; break;
      case 17: sc.limitKph = 50u; break;
      case 18: busReady = false; break;
      case 19: cf.enabled = false; break;
    }
    gen.run(rt, sc, 200u, 1800u);
    assert(!speedOrchStepPure(rt, cf, busReady, 1800u, out));
    if (rt.wheel.gateReason != c.gate) {
      fprintf(stderr, "case %d gate %u != %u\n", c.id, rt.wheel.gateReason, c.gate);
      assert(false);
    }
  }
  // Healthy control: the same timeline transmits.
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  Scene sc;
  uint8_t out[8] = {};
  primeStabilized(rt, gen, sc, cfg);
  gen.run(rt, sc, 200u, 1800u);
  assert(speedOrchStepPure(rt, cfg, true, 1800u, out));
  assert(rt.wheel.gateReason == SPEED_ORCH_GATE_READY);

  // Idle template invalidated by unrelated switch action.
  uint8_t nonIdle[8] = {0x29u, 0x55u, 1u, 0u, 0u, 0u, 0u, 0x80u};
  speedOrchObserveChassisFramePure(rt, 0x3C2u, 8u, nonIdle, 1810u);
  assert(!rt.wheel.idleValid);

  // 0x488 wrong DLC counts as corrupt.
  uint8_t d[8] = {};
  const uint32_t bad = rt.sig.dasSteer.rxBad;
  speedOrchObservePartyFramePure(rt, 0x488u, 8u, d, 1820u);
  assert(rt.sig.dasSteer.rxBad == bad + 1u);
  assert(!rt.sig.dasSteer.valid);
}

static void testTxResultClassification() {
  const SpeedOrchConfigPure cfg = cfg30to35();
  uint8_t out[8] = {};
  {
    // Contention / not admitted: no lock, no pending, retry allowed.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    primeStabilized(rt, gen, sc, cfg);
    gen.run(rt, sc, 200u, 700u);
    assert(speedOrchStepPure(rt, cfg, true, 700u, out));
    speedOrchRecordTxResultPure(rt, SPEED_ORCH_TX_NOT_ADMITTED, 700u);
    assert(!rt.wheel.blocked);
    assert(rt.wheel.pending == 0);
    assert(rt.wheel.txFail == 0u);
    gen.run(rt, sc, 700u, 720u);
    assert(speedOrchStepPure(rt, cfg, true, 720u, out));
    speedOrchRecordTxResultPure(rt, SPEED_ORCH_TX_OK, 720u);
    assert(rt.wheel.pending == 5);
    assert(rt.wheel.sentDiSeq == rt.sig.diSeq);
  }
  {
    // Real transmit failure latches TX_FAILED.
    SpeedOrchRuntimePure rt = {};
    FrameGen gen;
    Scene sc;
    primeStabilized(rt, gen, sc, cfg);
    gen.run(rt, sc, 200u, 700u);
    assert(speedOrchStepPure(rt, cfg, true, 700u, out));
    speedOrchRecordTxResultPure(rt, SPEED_ORCH_TX_FAILED, 700u);
    assert(rt.wheel.blocked);
    assert(rt.wheel.blockReason == SPEED_ORCH_BLOCK_TX_FAILED);
    assert(rt.wheel.txFail == 1u);
    assert(rt.wheel.pending == 0);
  }
}

static void testConfigChangeGate() {
  SpeedOrchRuntimePure rt = {};
  FrameGen gen;
  Scene sc;
  // No live evidence (car asleep): allowed.
  assert(speedOrchConfigChangeAllowedPure(rt.sig, 1000u));
  // Driving: locked.
  gen.run(rt, sc, 0u, 400u);
  assert(!speedOrchConfigChangeAllowedPure(rt.sig, 400u));
  // Standstill + ignition off: unlocked.
  sc.standstill = true;
  sc.drive = false;
  gen.run(rt, sc, 400u, 800u);
  assert(speedOrchConfigChangeAllowedPure(rt.sig, 800u));
  // Standstill + drive power + gear P + idle cruise/AP: unlocked.
  sc.drive = true;
  sc.gear = SPEED_ORCH_GEAR_P;
  sc.cruiseState = 0u;
  sc.apState = 1u;
  gen.run(rt, sc, 800u, 1200u);
  assert(speedOrchConfigChangeAllowedPure(rt.sig, 1200u));
  // Gear P but FSD active: locked.
  sc.apState = 6u;
  gen.run(rt, sc, 1200u, 1600u);
  assert(!speedOrchConfigChangeAllowedPure(rt.sig, 1600u));
  // Gear D at standstill: locked.
  sc.apState = 1u;
  sc.gear = 4u;
  gen.run(rt, sc, 1600u, 2000u);
  assert(!speedOrchConfigChangeAllowedPure(rt.sig, 2000u));
  // Evidence goes quiet for > 2 s: allowed again.
  assert(speedOrchConfigChangeAllowedPure(rt.sig, 4100u));
}

int main() {
  testConfigValidation();
  testTiltAndScrollConvergenceBothDirections();
  testBlocksAndCruiseExitUnlock();
  testDiscontinuousCruiseExitKeepsLock();
  testLockSurvivesRecoveryAndConfig();
  testIntermediate286Override();
  testDas39b399Selection();
  testSafetyGates();
  testTxResultClassification();
  testConfigChangeGate();
  puts("test_speed_orchestration_pure: OK");
  return 0;
}
