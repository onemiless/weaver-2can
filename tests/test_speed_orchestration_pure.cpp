#include <cassert>
#include <cstdio>
#include <cstring>
#include "../speed_orchestration_pure.h"

static bool observe(SpeedOrchRuntimePure &rt, const SpeedOrchConfigPure &cfg, bool chassisB,
                    uint16_t id, const uint8_t *d, uint32_t nowMs, uint8_t dlc = 8u) {
  SpeedOrchFramePure f;
  if (!speedOrchDecodePure(chassisB, id, dlc, d, f)) return false;
  speedOrchObservePure(rt, cfg, chassisB, f, nowMs);
  return true;
}

static void sign(uint16_t id, uint8_t d[8], uint8_t cbyte) {
  uint8_t sum = (uint8_t)((id & 0xFFu) + (id >> 8));
  for (uint8_t i = 0; i < 8u; ++i) {
    if (i != cbyte) sum = (uint8_t)(sum + d[i]);
  }
  d[cbyte] = sum;
}

struct Inputs {
  uint8_t ap = 6u, limit = 60u, cruise = 2u;
  uint16_t half = 120u;
  bool kph = true;
  uint8_t gear = 4u, accel = 0u, brake = 1u, espQf = 1u, aeb = 0u, acc = 0u, autopark = 0u;
  bool standstill = false, with155 = true;
  uint16_t speedRaw = 1250u; // 60 km/h
  uint16_t dasId = 0x39Bu;
  bool dasChassis = false;
};

// One simulated car + controller. Rules: 30->35, 60->65, 80->90.
struct Sim {
  SpeedOrchConfigPure cfg;
  SpeedOrchRuntimePure rt;
  Inputs in;
  uint8_t out[8] = {};

  Sim() {
    speedOrchConfigInitPure(cfg);
    cfg.enabled = true;
    cfg.offsets[5] = 5;
    cfg.offsets[11] = 5;
    cfg.offsets[15] = 10;
    speedOrchRuntimeResetPure(rt);
    assert(rt.wheel.gateReason == SPEED_ORCH_GATE_DISABLED);
  }

  bool das(uint32_t t, uint8_t ap, uint8_t rawLimit) {
    uint8_t d[8] = {ap, rawLimit};
    sign(in.dasId, d, 7u);
    return observe(rt, cfg, in.dasChassis, in.dasId, d, t);
  }
  bool f286(uint32_t t, uint8_t cruise, uint16_t half) {
    uint8_t d[8] = {};
    d[1] = (uint8_t)((cruise << 4) | ((half & 1u) << 7));
    d[2] = (uint8_t)(half >> 1);
    d[3] = (uint8_t)((in.kph ? 1u : 0u) | (in.autopark << 1));
    sign(0x286u, d, 0u);
    return observe(rt, cfg, false, 0x286u, d, t);
  }
  bool speed(uint32_t t, uint16_t half) { in.half = half; return f286(t, 2u, half); }
  bool f118(uint32_t t, uint8_t gear, uint8_t accel) {
    uint8_t d[8] = {0, 0, (uint8_t)(gear << 5), 0, accel};
    sign(0x118u, d, 0u);
    return observe(rt, cfg, false, 0x118u, d, t);
  }
  bool f257(uint32_t t, uint16_t raw) {
    // data[4] = 0x04: bit 34 is DI_uiSpeedHighSpeed LSB and must never read as a pedal press.
    uint8_t d[8] = {0, (uint8_t)((raw & 0x0Fu) << 4), (uint8_t)(raw >> 4), 0, 0x04u};
    sign(0x257u, d, 0u);
    return observe(rt, cfg, false, 0x257u, d, t);
  }
  bool f145(uint32_t t, uint8_t brake) {
    uint8_t d[8] = {0, 0, 0, (uint8_t)(brake << 5)};
    sign(0x145u, d, 0u);
    return observe(rt, cfg, false, 0x145u, d, t);
  }
  bool f155(uint32_t t, uint8_t qf, bool standstill) {
    uint8_t d[8] = {0, 0, 0, 0, 0, (uint8_t)(qf | (standstill ? 2u : 0u))};
    sign(0x155u, d, 7u);
    return observe(rt, cfg, false, 0x155u, d, t);
  }
  bool f2b9(uint32_t t, uint8_t acc, uint8_t aeb) {
    uint8_t d[8] = {0, (uint8_t)(acc << 4), aeb};
    sign(0x2B9u, d, 7u);
    return observe(rt, cfg, false, 0x2B9u, d, t);
  }
  bool wheel(uint32_t t, uint8_t sw, int8_t tick = 0, uint8_t tail = 0x80u, uint8_t b2 = 0u) {
    const uint8_t d[8] = {0x29u, sw, b2, (uint8_t)((uint8_t)tick & 0x3Fu), 0, 0, 0, tail};
    return observe(rt, cfg, true, 0x3C2u, d, t);
  }
  void idle(uint32_t t, uint8_t tail = 0x80u) { assert(wheel(t, 0x55u, 0, tail)); }
  void scroll(uint32_t t, int8_t tick) { assert(wheel(t, 0x55u, tick)); }

  // Feed one full healthy set (everything from `in`), then run the state machine.
  bool tick(uint32_t t) {
    assert(das(t, in.ap, (uint8_t)(in.limit / 5u)));
    assert(f286(t, in.cruise, in.half));
    assert(f118(t, in.gear, in.accel));
    assert(f257(t, in.speedRaw));
    assert(f145(t, in.brake));
    if (in.with155) assert(f155(t, in.espQf, in.standstill));
    assert(f2b9(t, in.acc, in.aeb));
    idle(t);
    return step(t);
  }
  bool step(uint32_t t) { return speedOrchStepPure(rt, cfg, true, t, out); }
  bool gate(uint8_t reason) const { return rt.wheel.gateReason == reason; }
  bool paused(uint8_t reason) const { return rt.wheel.blocked && rt.wheel.blockReason == reason; }
  // Stabilize from t and send the first step at t + 500.
  void sendFirst(uint32_t t) {
    assert(!tick(t));
    assert(gate(SPEED_ORCH_GATE_STABILIZING));
    assert(tick(t + 500u));
    assert(rt.wheel.pending != 0);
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
  assert(speedOrchTargetKphPure(cfg, 150u) == 0u);

  assert(!speedOrchOffsetValidPure(5u, -5));
  assert(!speedOrchOffsetValidPure(145u, 5));
  assert(!speedOrchOffsetValidPure(60u, 3));
  assert(!speedOrchOffsetValidPure(60u, 35));
  assert(!speedOrchOffsetValidPure(60u, -35));
}

static void testConvergenceBothDirections() {
  for (int dir = -1; dir <= 1; dir += 2) {
    Sim s;
    s.cfg.offsets[15] = 0; // 80 -> 80
    s.in.limit = 80u;
    int kph = 80 - 8 * dir; // 5 + 1 + 1 + 1
    s.in.half = (uint16_t)(kph * 2);
    assert(!s.tick(100u));
    assert(!s.tick(599u));
    uint32_t t = 600u;
    for (unsigned n = 1; n <= 4u; ++n) {
      const int step = (n == 1 ? 5 : 1) * dir;
      assert(!s.rt.wheel.pending);
      s.in.half = (uint16_t)(kph * 2);
      assert(s.tick(t));
      const uint8_t want[8] = {0x29u, 0x55u, 0u, (uint8_t)(step & 0x3F), 0u, 0u, 0u, 0x80u};
      assert(memcmp(s.out, want, 8u) == 0);
      assert(s.rt.wheel.pending == step && s.rt.wheel.lastSentStep == step);
      assert(!s.step(t + 20u)); // pending blocks a duplicate
      assert(s.gate(SPEED_ORCH_GATE_PENDING_FEEDBACK));
      kph += step;
      assert(s.speed(t + 5u, (uint16_t)(kph * 2)));
      assert(s.rt.wheel.pending == 0);
      if (n < 4u) {
        assert(!s.tick(t + 504u)); // 500 ms after the feedback, not after the step
        assert(s.gate(SPEED_ORCH_GATE_STABILIZING));
      }
      t += 505u;
    }
    assert(kph == 80);
    assert(!s.tick(t));
    assert(s.gate(SPEED_ORCH_GATE_AT_TARGET));
    assert(!s.rt.wheel.blocked && s.rt.wheel.feedbackMatched == 4u);

    for (int halfGap = 9; halfGap <= 10; ++halfGap) {
      Sim edge;
      edge.in.half = (uint16_t)(130 - dir * halfGap);
      edge.sendFirst(100u);
      const uint8_t expected = halfGap == 10 ? (dir > 0 ? 0x05 : 0x3B) : (dir > 0 ? 0x01 : 0x3F);
      assert(edge.out[1] == 0x55 && edge.out[3] == expected);
    }
  }

  Sim s; // the live idle frame (QF=1, voice=OFF, recline=INACTIVE, arbitrary seat/buckle byte 7) is cloned verbatim
  assert(!s.tick(100u));
  s.tick(599u);
  const uint8_t liveIdle[8] = {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0x31u, 0x95u};
  assert(observe(s.rt, s.cfg, true, 0x3C2u, liveIdle, 600u));
  assert(s.step(600u));
  const uint8_t wantClone[8] = {0x29u, 0x55u, 0u, 0x05u, 0u, 0u, 0x31u, 0x95u};
  assert(memcmp(s.out, wantClone, 8u) == 0);

  // QF=1 with byte 7 = 0x55 / 0x00 is also accepted and cloned verbatim for scroll trim
  Sim q;
  q.in.half = 128u; // 64 -> 65 (+1 scroll)
  assert(!q.tick(100u));
  q.tick(599u);
  const uint8_t qfIdle[8] = {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0x10u, 0x55u};
  assert(observe(q.rt, q.cfg, true, 0x3C2u, qfIdle, 600u));
  assert(q.step(600u));
  const uint8_t wantScrollClone[8] = {0x29u, 0x55u, 0u, 0x01u, 0u, 0u, 0x10u, 0x55u};
  assert(memcmp(q.out, wantScrollClone, 8u) == 0);

  // Active voice/camera/recline/double-press bits are NOT treated as idle
  Sim v;
  v.tick(100u);
  const uint8_t nonIdle[][8] = {
    {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0x12u, 0x80u}, // voice button ON
    {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0x14u, 0x80u}, // camera button SOFT_PRESS
    {0x29u, 0x55u, 0u, 0u, 0u, 0u, 0x50u, 0x80u}, // 2Row seat recline active (2<<5)
    {0x29u, 0x55u, 0u, 0u, 0u, 0x04u, 0x10u, 0x80u}, // right double press
    {0x29u, 0x55u, 0u, 0u, 0x01u, 0u, 0x10u, 0x80u}, // window switch active
  };
  for (const auto &raw : nonIdle) {
    assert(observe(v.rt, v.cfg, true, 0x3C2u, raw, 200u));
    assert(v.rt.wheel.idleMs == 100u); // previous idle frame untouched
  }

  // AP active states 3, 4, 5, 6 are all eligible (not only 6)
  for (uint8_t ap = 3u; ap <= 6u; ++ap) {
    Sim a;
    a.in.ap = ap;
    a.sendFirst(100u);
  }
}

static void testWheelPauseAndResume() {
  { // Pause disabled: scroll or tilt never pauses, only waits for switch idle to return
    Sim s;
    assert(!s.tick(100u));
    s.scroll(200u, 1);
    assert(!s.rt.wheel.blocked && !s.step(201u));
    assert(s.gate(SPEED_ORCH_GATE_NO_SWITCH_IDLE));
    s.idle(300u);
    s.in.half = 122u;
    s.sendFirst(350u);
  }
  { // Repeated scrolls and tilts never pause
    Sim s;
    s.tick(100u);
    s.scroll(200u, -1);
    s.scroll(500u, -1);
    assert(!s.rt.wheel.blocked);
    assert(s.wheel(600u, 0x59u));
    assert(!s.rt.wheel.blocked && !s.step(601u));
    assert(s.gate(SPEED_ORCH_GATE_NO_SWITCH_IDLE));
    s.idle(650u);
    s.sendFirst(700u);
  }
  { // Press waits for switch idle to return and never pauses
    Sim s;
    s.tick(100u);
    assert(s.wheel(150u, 0x65u));
    assert(!s.rt.wheel.blocked && !s.step(151u));
    assert(s.gate(SPEED_ORCH_GATE_NO_SWITCH_IDLE));
    s.idle(200u);
    s.sendFirst(250u);
  }
  { // Press that engages FSD, with a trailing pressed frame, never pauses
    Sim s;
    s.in.cruise = 1u;
    s.tick(100u);
    s.wheel(120u, 0x65u);
    s.speed(150u, 120u);
    s.wheel(180u, 0x65u);
    assert(!s.rt.wheel.blocked);
    s.in.cruise = 2u;
    s.sendFirst(220u);
  }
}

static void testCarMovesItsOwnSetSpeed() {
  { // Limit 60 -> 80, our +5 goes out at 500 ms, car jumps to 80 at 700 ms
    Sim s;
    s.in.half = 130u;
    s.tick(100u);
    s.in.limit = 80u;
    s.sendFirst(600u);
    s.speed(1300u, 160u);
    assert(!s.rt.wheel.blocked && s.rt.wheel.pending == 0 && s.rt.wheel.zoneCorrections == 0u);
    assert(!s.tick(1700u));
    assert(s.tick(1800u) && s.out[1] == 0x55u && s.out[3] == 0x05u); // recomputed from the real 80
  }
  { // Same, before our step: stabilization restarts
    Sim s;
    s.in.half = 130u;
    s.tick(100u);
    s.in.limit = 80u;
    s.tick(600u);
    s.speed(900u, 160u);
    assert(!s.tick(1399u));
    assert(s.tick(1400u));
    assert(s.rt.wheel.zoneCorrections == 0u);
  }
  { // +5 reported as a +1 ramp
    Sim s;
    s.sendFirst(100u);
    for (unsigned i = 1; i <= 5u; ++i) s.speed(600u + i * 100u, (uint16_t)(120u + 2u * i));
    assert(!s.rt.wheel.blocked && s.rt.wheel.zoneCorrections == 0u);
    assert(s.rt.wheel.feedbackMatched == 1u);
    assert(!s.tick(1700u));
    assert(s.gate(SPEED_ORCH_GATE_AT_TARGET));
  }
  { // +5 snapped to the next multiple of 5 (66 -> 70)
    Sim s;
    s.in.limit = 80u;
    s.in.half = 132u;
    s.sendFirst(100u);
    s.speed(700u, 140u);
    assert(!s.rt.wheel.blocked && s.rt.wheel.zoneCorrections == 0u);
    assert(s.tick(1200u));
  }
  { // Pause disabled: unexplained changes re-stabilize and never pause
    Sim s;
    s.in.half = 130u;
    s.tick(100u);
    uint32_t t = 1500u;
    for (unsigned i = 1; i <= 5u; ++i, t += 1500u) {
      s.tick(t);
      s.speed(t + 10u, (uint16_t)(130u - 10u * i));
      assert(!s.rt.wheel.blocked);
      s.rt.wheel.pending = 0; // keep our own steps out of this scenario
    }
    assert(s.rt.wheel.zoneCorrections == 5u);
    s.in.limit = 80u;
    s.tick(t);
    assert(!s.rt.wheel.blocked && s.rt.wheel.zoneCorrections == 0u);
  }
  { // Pause disabled: car reverting our step keeps retrying without pausing
    Sim s;
    uint32_t t = 100u;
    unsigned sent = 0;
    for (; t < 6000u; t += 100u) {
      if (s.tick(t)) {
        ++sent;
        s.speed(t + 10u, 130u);
        s.speed(t + 60u, 120u);
      }
      assert(!s.rt.wheel.blocked);
    }
    assert(sent > 4u);
  }
  { // Pause disabled: overshoot keeps retrying without pausing
    Sim s;
    s.in.half = 126u; // 63, target 65
    unsigned sent = 0;
    for (uint32_t t = 100u; t < 6000u; t += 100u) {
      if (s.tick(t)) {
        ++sent;
        s.speed(t + 10u, (uint16_t)(s.in.half + (s.rt.wheel.pending > 0 ? 10 : -10)));
      }
      assert(!s.rt.wheel.blocked);
    }
    assert(sent > 4u);
  }
}

static void testFeedbackTimeoutBacksOff() {
  { // Pause disabled: repeated timeouts always back off and retry after a fresh 0x286
    Sim s;
    s.sendFirst(100u);
    s.tick(1799u);
    assert(s.rt.wheel.pending != 0);
    assert(!s.tick(1800u));
    assert(!s.rt.wheel.blocked && s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    assert(!s.step(3800u)); // 2 s passed, but no new 0x286
    assert(s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    s.sendFirst(3800u);
    s.tick(5500u);
    assert(!s.rt.wheel.blocked && s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    s.sendFirst(7500u);
    assert(s.rt.wheel.txAttempt == 3u);
    assert(!s.tick(9200u));
    assert(!s.rt.wheel.blocked && s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    s.sendFirst(11200u);
    assert(s.rt.wheel.txAttempt == 4u);
    assert(!s.tick(12900u));
    assert(!s.rt.wheel.blocked && s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    s.in.limit = 80u;
    s.sendFirst(14900u);
    assert(s.rt.wheel.zoneFailures == 0u);
  }
  { // Late feedback during back-off is accepted as the new baseline
    Sim s;
    s.sendFirst(100u);
    s.tick(1800u);
    s.speed(1900u, 130u);
    assert(!s.rt.wheel.blocked && s.rt.wheel.zoneCorrections == 0u);
    assert(!s.tick(3800u));
    assert(!s.tick(4300u));
    assert(s.gate(SPEED_ORCH_GATE_AT_TARGET));
  }
  { // No 0x286 at all after the step: back off without counting a failure
    Sim s;
    s.sendFirst(100u);
    assert(!s.step(1800u));
    assert(s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF) && s.rt.wheel.zoneFailures == 0u);
  }
  { // Success resets the consecutive failure count
    Sim s;
    s.in.limit = 80u;
    s.sendFirst(100u);
    s.tick(1800u);
    assert(s.rt.wheel.zoneFailures == 1u);
    s.sendFirst(3800u);
    s.speed(4400u, 130u);
    assert(s.rt.wheel.zoneFailures == 0u);
  }
}

static void testCruiseExitAndOverrideWhilePending() {
  { // Accelerator override (cruise 4) cancels the step without a failure
    Sim s;
    s.sendFirst(100u);
    s.in.cruise = 4u;
    s.in.half = 0u;
    s.tick(650u);
    s.tick(1900u);
    assert(!s.rt.wheel.blocked && s.rt.wheel.pending == 0 && s.rt.wheel.zoneFailures == 0u);
    assert(s.gate(SPEED_ORCH_GATE_NO_CRUISE));
    s.in.cruise = 2u;
    s.in.half = 120u;
    s.sendFirst(2000u);
  }
  const uint8_t exits[] = {0u, 1u, 5u};
  for (uint8_t cruise : exits) {
    Sim s; // exit with speed 0 while pending
    s.sendFirst(100u);
    assert(s.f286(700u, cruise, 0u));
    assert(!s.rt.wheel.blocked && s.rt.wheel.pending == 0);
  }
}

static void testTxFailure() {
  const bool busyCases[] = {true, false};
  for (bool busy : busyCases) {
    Sim s;
    uint32_t t = 100u;
    for (unsigned i = 1; i <= 5u; ++i) { // never locks
      s.sendFirst(t);
      t += 500u;
      speedOrchRollbackTxPure(s.rt, s.rt.wheel.txAttempt, busy, t);
      assert(!s.rt.wheel.blocked && s.rt.wheel.pending == 0 && s.rt.wheel.txFail == i);
      const uint32_t wait = busy ? 500u : 2000u;
      assert(!s.tick(t + wait - 1u));
      assert(s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
      t += wait;
    }
  }
  { // A failure reported after Resume must not disturb the resumed state
    Sim s;
    s.sendFirst(100u);
    speedOrchResumePure(s.rt.wheel);
    speedOrchRollbackTxPure(s.rt, s.rt.wheel.txAttempt, false, 600u);
    assert(s.rt.wheel.holdMs == 0u && s.rt.wheel.txFail == 1u);
    s.sendFirst(700u); // stale attempt number: newer step stays armed
    speedOrchRollbackTxPure(s.rt, s.rt.wheel.txAttempt - 1u, false, 1201u);
    assert(s.rt.wheel.pending != 0);
  }
}

static void testCanRecovery() {
  { // CAN B: Party evidence survives, no lock, quiet 1200 ms and a new 0x286 required
    Sim s;
    s.sendFirst(100u);
    speedOrchRuntimeInvalidatePure(s.rt, false, true, 650u);
    assert(!s.rt.wheel.blocked && s.rt.wheel.pending == 0 && !s.rt.wheel.idleValid);
    assert(s.rt.sig.diState.seen && s.rt.sig.das[SPEED_ORCH_DAS_PARTY_39B - 1u].slot.seen);
    assert(!s.step(1849u));
    assert(s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    assert(!s.step(1850u));
    assert(s.gate(SPEED_ORCH_GATE_RETRY_BACKOFF));
    s.sendFirst(1850u);
  }
  { // CAN A: idle template and Chassis 0x399 survive
    Sim s;
    s.in.dasId = 0x399u;
    s.in.dasChassis = true;
    s.tick(100u);
    speedOrchRuntimeInvalidatePure(s.rt, true, false, 200u);
    assert(s.rt.wheel.idleValid && !s.rt.sig.diState.seen && !s.rt.sig.dasCtrl.seen);
    assert(speedOrchActiveDasPure(s.rt.sig, 200u).source == SPEED_ORCH_DAS_CHASSIS_399);
  }
  { // Wheel scroll before recovery leaves no pause
    Sim s;
    s.tick(100u);
    s.scroll(150u, 1);
    speedOrchRuntimeInvalidatePure(s.rt, true, true, 200u);
    assert(!s.rt.wheel.blocked);
  }
  { // First 0x286 with an autopark state: Summon only if cruise is off
    Sim s;
    s.in.autopark = 3u;
    s.sendFirst(100u);
    Sim p;
    p.in.autopark = 3u;
    p.in.cruise = 1u;
    p.tick(100u);
    assert(p.rt.sig.summonActive);
    p.in.cruise = 2u;
    p.tick(200u);
    assert(p.gate(SPEED_ORCH_GATE_STOCK_PARKING));
    p.in.autopark = 0u;
    p.tick(300u);
    assert(!p.gate(SPEED_ORCH_GATE_STOCK_PARKING));
  }
}

static void testConfigUpdate() {
  Sim s;
  s.tick(100u);
  s.scroll(150u, 1);
  speedOrchWheelConfigUpdatedPure(s.rt.wheel, true);
  assert(!s.rt.wheel.blocked);
  speedOrchWheelConfigUpdatedPure(s.rt.wheel, false);
  assert(!s.rt.wheel.blocked && s.gate(SPEED_ORCH_GATE_DISABLED));

  Sim p; // disabling with a step in flight clears pending cleanly
  p.sendFirst(100u);
  p.cfg.enabled = false;
  speedOrchWheelConfigUpdatedPure(p.rt.wheel, false);
  p.tick(1900u);
  assert(!p.rt.wheel.blocked && p.rt.wheel.pending == 0 && p.gate(SPEED_ORCH_GATE_DISABLED));
}

static void testSafetyGates() {
  struct Case { uint8_t gate; void (*set)(Inputs &); };
  const Case cases[] = {
    {SPEED_ORCH_GATE_AEB, [](Inputs &i) { i.aeb = 1u; }},
    {SPEED_ORCH_GATE_AEB, [](Inputs &i) { i.aeb = 2u; }},
    {SPEED_ORCH_GATE_NOT_KPH, [](Inputs &i) { i.kph = false; }},
    {SPEED_ORCH_GATE_BRAKE_OR_STOP, [](Inputs &i) { i.brake = 2u; }},
    {SPEED_ORCH_GATE_BRAKE_OR_STOP, [](Inputs &i) { i.standstill = true; }},
    {SPEED_ORCH_GATE_PEDAL_PRESSED, [](Inputs &i) { i.accel = 5u; }},
    {SPEED_ORCH_GATE_NO_CRUISE, [](Inputs &i) { i.cruise = 7u; }},
    {SPEED_ORCH_GATE_NO_FSD, [](Inputs &i) { i.ap = 2u; }},
    {SPEED_ORCH_GATE_NO_GEAR_D, [](Inputs &i) { i.gear = 1u; }},
    {SPEED_ORCH_GATE_STOCK_PARKING, [](Inputs &i) { i.acc = 5u; }},
    {SPEED_ORCH_GATE_NO_RULE, [](Inputs &i) { i.limit = 40u; }},
    {SPEED_ORCH_GATE_NO_RULE, [](Inputs &i) { i.limit = 150u; }},
  };
  for (const Case &c : cases) {
    Sim s;
    assert(!s.tick(100u));
    const Inputs healthy = s.in;
    c.set(s.in);
    assert(!s.tick(600u));
    assert(s.gate(c.gate) && !s.rt.wheel.blocked);
    s.in = healthy; // every gate recovers by itself
    s.sendFirst(700u);
  }
  { // Pedal noise below the deadband
    Sim s;
    s.in.accel = 4u;
    s.sendFirst(100u);
  }
  { // Unknown limit from the start
    Sim s;
    s.in.limit = 0u;
    s.tick(3000u);
    assert(s.gate(SPEED_ORCH_GATE_NO_LIMIT));
  }
  { // 0x257 is the moving fallback when 0x155 is absent
    Sim s;
    s.in.with155 = false;
    s.in.speedRaw = 500u;
    assert(!s.tick(100u));
    assert(s.gate(SPEED_ORCH_GATE_BRAKE_OR_STOP));
    s.in.speedRaw = 1250u;
    s.sendFirst(200u);
  }
  { // Set-speed changes in a zone without a rule are none of our business
    Sim s;
    s.in.limit = 40u;
    s.tick(100u);
    s.in.half = 160u;
    s.tick(200u);
    assert(s.rt.wheel.zoneCorrections == 0u && !s.rt.wheel.blocked);
  }
  { // Evaluate never arms a step
    Sim s;
    s.tick(100u);
    s.tick(599u);
    assert(speedOrchEvaluatePure(s.rt, s.cfg, true, 600u) == 5);
    assert(s.rt.wheel.pending == 0 && s.rt.wheel.txAttempt == 0u);
    assert(!speedOrchStepPure(s.rt, s.cfg, false, 600u, s.out));
    assert(s.gate(SPEED_ORCH_GATE_BUS_NOT_READY));
  }
}

static void testDasFallback() {
  struct Src { uint16_t id; bool chassis; uint8_t source; };
  const Src all[] = {{0x39Bu, false, SPEED_ORCH_DAS_PARTY_39B},
                     {0x399u, true, SPEED_ORCH_DAS_CHASSIS_399},
                     {0x399u, false, SPEED_ORCH_DAS_PARTY_399}};
  for (const Src &src : all) {
    Sim s;
    s.in.dasId = src.id;
    s.in.dasChassis = src.chassis;
    s.sendFirst(100u);
    const SpeedOrchDasViewPure v = speedOrchActiveDasPure(s.rt.sig, 600u);
    assert(v.source == src.source && v.apState == 6u && v.limitKph == 60u);
  }
  Sim s; // 0x39B wins while fresh, then falls back
  s.das(100u, 6u, 12u);
  s.in.dasId = 0x399u;
  s.das(1000u, 3u, 16u);
  assert(speedOrchActiveDasPure(s.rt.sig, 2100u).source == SPEED_ORCH_DAS_PARTY_39B);
  assert(speedOrchActiveDasPure(s.rt.sig, 2101u).source == SPEED_ORCH_DAS_PARTY_399);
  assert(speedOrchActiveDasPure(s.rt.sig, 3001u).source == SPEED_ORCH_DAS_NONE);
}

// A bad frame must change nothing at all: not the values, not the freshness, not the gates.
static void testBadFramesAreDropped() {
  const uint16_t ids[] = {0x39Bu, 0x399u, 0x286u, 0x118u, 0x257u, 0x145u, 0x155u, 0x2B9u};
  for (int pending = 0; pending <= 1; ++pending) {
    Sim s;
    s.tick(100u);
    if (pending) assert(s.tick(600u));
    const uint32_t t = 650u;
    uint8_t before[sizeof(s.rt)];
    memcpy(before, &s.rt, sizeof(before));
#define DROPPED(call) do { assert(!(call)); assert(memcmp(before, &s.rt, sizeof(before)) == 0); } while (0)
    for (uint16_t id : ids) {
      uint8_t d[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
      DROPPED(observe(s.rt, s.cfg, false, id, d, t));
      uint8_t z[8] = {};
      DROPPED(observe(s.rt, s.cfg, false, id, z, t)); // checksum
      DROPPED(observe(s.rt, s.cfg, false, id, z, t, 3u));
      DROPPED(observe(s.rt, s.cfg, false, id, nullptr, t));
    }
    DROPPED(s.das(t, 15u, 12u));
    DROPPED(s.f286(t, 2u, 511u));
    DROPPED(s.f286(t, 2u, 301u));
    DROPPED(s.f286(t, 2u, 0u));
    DROPPED(s.f118(t, 0u, 0u));
    DROPPED(s.f118(t, 7u, 0u));
    DROPPED(s.f118(t, 4u, 255u));
    DROPPED(s.f257(t, 0x0FFFu));
    DROPPED(s.f145(t, 0u));
    DROPPED(s.f145(t, 3u));
    DROPPED(s.f155(t, 0u, true));
    DROPPED(s.f2b9(t, 0u, 3u));
    const uint8_t badSwitch[] = {0x40u, 0x7Fu, 0x54u, 0x57u, 0x51u, 0x5Du, 0x45u, 0x75u};
    for (uint8_t sw : badSwitch) {
      DROPPED(s.wheel(t, sw));
      DROPPED(s.wheel(t, sw, 1));
    }
    const uint8_t mux0[8] = {0x28u, 0x59u, 0, 0, 0, 0, 0, 0x80u};
    DROPPED(observe(s.rt, s.cfg, true, 0x3C2u, mux0, t));
    const uint8_t tilt[8] = {0x29u, 0x59u, 0, 0, 0, 0, 0, 0x80u};
    DROPPED(observe(s.rt, s.cfg, false, 0x3C2u, tilt, t)); // wrong bus
    DROPPED(observe(s.rt, s.cfg, true, 0x3C2u, tilt, t, 7u));
#undef DROPPED
  }
  { // Another switch active: keep the still-fresh idle template, never copy the frame
    Sim s;
    s.tick(100u);
    assert(s.wheel(200u, 0x55u, 0, 0x80u, 0x02u));
    assert(s.rt.wheel.idleValid && s.rt.wheel.idleMs == 100u && !s.rt.wheel.blocked);
  }
  { // A persistent fault does not refresh old values: brake evidence ages out in 500 ms
    Sim s;
    s.tick(100u);
    for (uint32_t t = 200u; t <= 700u; t += 100u) {
      s.das(t, 6u, 12u); s.speed(t, 120u); s.f118(t, 4u, 0u); s.f155(t, 1u, false);
      s.f2b9(t, 0u, 0u); s.idle(t);
      s.f145(t, 3u);
      const bool sent = s.step(t);
      assert(sent == (t == 600u));
    }
    assert(s.gate(SPEED_ORCH_GATE_BRAKE_OR_STOP));
  }
  { // Unknown limit (0 / 31): AP state still updates, the old limit survives at most 2 s
    const uint8_t unknown[] = {0u, 31u};
    for (uint8_t raw : unknown) {
      Sim s;
      s.das(100u, 6u, 12u);
      s.das(1000u, 6u, raw);
      s.das(2000u, 6u, raw);
      assert(speedOrchActiveDasPure(s.rt.sig, 2100u).limitKph == 60u);
      assert(speedOrchActiveDasPure(s.rt.sig, 2101u).limitKph == 0u);
      s.das(2200u, 2u, raw);
      assert(speedOrchActiveDasPure(s.rt.sig, 2200u).apState == 2u);
    }
  }
}

int main() {
  testConfigValidation();
  testConvergenceBothDirections();
  testWheelPauseAndResume();
  testCarMovesItsOwnSetSpeed();
  testFeedbackTimeoutBacksOff();
  testCruiseExitAndOverrideWhilePending();
  testTxFailure();
  testCanRecovery();
  testConfigUpdate();
  testSafetyGates();
  testDasFallback();
  testBadFramesAreDropped();
  puts("test_speed_orchestration_pure: OK");
  return 0;
}
