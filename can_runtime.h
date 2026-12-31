#pragma once

// CAN TASKS / RECOVERY SUPERVISOR
// Kept in the same translation unit to preserve proven runtime behavior.

// ═══════════════════════════════════════════════════════════════
// CAN TASKS
// ═══════════════════════════════════════════════════════════════

// Recovery invalidates only observations owned by the controller that reset.
// A new global epoch still cancels in-flight TX, while freshness for an
// unaffected, physically-live bus may cross the local recovery boundary.
static uint8_t canPhysicalFreshMaskNow(uint32_t now) {
  uint8_t mask = SUMMON_BUS_NONE;
  const uint32_t lastA = lastCanAFrameMs;
  const uint32_t lastB = lastCanBFrameMs;
  if (lastA != 0 && (uint32_t)(now - lastA) <= RECOVERY_BUS_FRESH_MS)
    mask = (uint8_t)(mask | SUMMON_BUS_A);
  if (lastB != 0 && (uint32_t)(now - lastB) <= RECOVERY_BUS_FRESH_MS)
    mask = (uint8_t)(mask | SUMMON_BUS_B);
  return mask;
}

static void invalidateCanTxStateInternal(uint8_t invalidatedBusMask) {
  const uint32_t now = (uint32_t)millis();
  const uint8_t physicalFreshMask = canPhysicalFreshMaskNow(now);
  const bool barrierLocked = canTxBarrierMutex &&
                             xSemaphoreTake(canTxBarrierMutex, portMAX_DELAY) == pdTRUE;
  if (barrierLocked) {
    const uint8_t preserved = canTxPreservedFreshMaskPure(
        canTxBarrierState.freshMask, invalidatedBusMask, physicalFreshMask);
    canTxBarrierInvalidatePreservePure(canTxBarrierState, preserved);
    __atomic_store_n(&canTxEpochFast, canTxBarrierState.epoch, __ATOMIC_RELEASE);
    __atomic_store_n(&canTxFreshMaskFast, preserved, __ATOMIC_RELEASE);
  }

  const SummonRoutePure route = activeSummonRoute();
  const SummonInvalidationPure inv =
      summonInvalidationPure(route, invalidatedBusMask);

  portENTER_CRITICAL(&stateMux);
  if (inv.invalidateDas || inv.invalidateTemplate) {
    __atomic_add_fetch(&mux1DisplayGeneration, 1u, __ATOMIC_ACQ_REL);
  }
  if (inv.invalidateDas) {
    gateAPActive = false;
    gateAPActiveSinceMs = 0;
    gateNOAActive = false;
    dasAutopilotStateValid = false;
    dasAutopilotState4 = 0xFF;
    dasAutoLaneChangeState = 0xFF;
    dasAutoLaneChangeStateValid = false;
    lastDASStatusMillis = 0;
  }
  if (inv.invalidateGear) {
    // Recovery clears fresh gear evidence.
    gateParked = true;
    lastAca = false;
    acaValid = false;
    lastAcaMillis = 0;
    last280Millis = 0;
    gear118State = -1;
    gear186State = -1;
    gear118Raw = TESLA_GEAR_INVALID;
    gear186Raw = TESLA_GEAR_INVALID;
    gear118Ms = 0;
    gear186Ms = 0;
    summonGearSource = SUMMON_GEAR_NONE;
    summonGearObservedMs = 0;
  }
  if (inv.invalidateSpr) {
    sprSeen = false;
    sprValid = false;
    lastSprRaw = 0;
    lastSprMillis = 0;
  }
  if (inv.invalidateGear || inv.invalidateSpr) {
    gateSummoning = false;
  }
  // Keep the Summon monitor coherent after source reset.
  refreshSummonDerivedStateLocked(now);
  portEXIT_CRITICAL(&stateMux);

  if (inv.invalidateTemplate) {
    portENTER_CRITICAL(&dmsMux);
    dmsStockValid = false;
    dmsLastTxValid = false;
    portEXIT_CRITICAL(&dmsMux);
  }
  turnIntentReset();
  preheatRuntimeResetUnderTxBarrier();

  if (barrierLocked) xSemaphoreGive(canTxBarrierMutex);
}

static void invalidateNagPartySpeedState() {
  portENTER_CRITICAL(&nagCtxMux);
  nagCtx.vehicleSpeedRaw = 0;
  nagCtx.vehicleSpeedValid = false;
  nagCtx.lastVehicleSpeedMs = 0;
  portEXIT_CRITICAL(&nagCtxMux);
}

static void invalidateCanTxStateForCanARecovery() {
  invalidateNagPartySpeedState();
  invalidateCanTxStateInternal(SUMMON_BUS_A);
  // A recovered controller re-detects its bus role before any TX resumes.
  canADetectReset();
  nagExactEchoReset();
  nagHumanRuntimeReset(true);
  speedOrchInvalidateCanState(true, false);
}

static void invalidateCanTxStateForCanBRecovery() {
  const bool invalidatesNagGate = activeProfileNagGateDependsOnCanB();
  invalidateCanTxStateInternal(SUMMON_BUS_B);
  canBDetectReset();
  if (invalidatesNagGate) {
    nagExactEchoReset();
    nagHumanRuntimeReset(true);
  }
  speedOrchInvalidateCanState(false, true);
}

static void invalidateCanTxStateForFullRecovery() {
  invalidateNagPartySpeedState();
  invalidateCanTxStateInternal(SUMMON_BUS_BOTH);
  canADetectReset();
  canBDetectReset();
  nagExactEchoReset();
  nagHumanRuntimeReset(true);
  speedOrchInvalidateCanState(true, true);
}

static void recordTwaiBusOffSnapshot(const twai_status_info_t &st, uint32_t now) {
  CanTwaiRecoverySnapshot snap = {};
  snap.valid = true;
  snap.state = (uint8_t)st.state;
  snap.capturedMs = now;
  const uint32_t lastB = lastCanBFrameMs;
  snap.rxGapMs = lastB ? (uint32_t)(now - lastB) : 0;
  snap.msgsToTx = st.msgs_to_tx;
  snap.msgsToRx = st.msgs_to_rx;
  snap.txErrorCounter = st.tx_error_counter;
  snap.rxErrorCounter = st.rx_error_counter;
  snap.txFailedCount = st.tx_failed_count;
  snap.rxMissedCount = st.rx_missed_count;
  snap.rxOverrunCount = st.rx_overrun_count;
  snap.arbLostCount = st.arb_lost_count;
  snap.busErrorCount = st.bus_error_count;
  portENTER_CRITICAL(&canRecoveryMux);
  if (canTwaiBusOffAlertEvidence.valid) {
    snap.alertSeenMask = canTwaiBusOffAlertEvidence.seenMask;
    snap.alertBatchMask = canTwaiBusOffAlertEvidence.batchMask;
    snap.txFailedAlertAgeMs = canTwaiBusOffAlertEvidence.txFailedAgeMs;
    snap.errPassAlertAgeMs = canTwaiBusOffAlertEvidence.errPassAgeMs;
    snap.busErrorAlertAgeMs = canTwaiBusOffAlertEvidence.busErrorAgeMs;
  }
  canTwaiLastBusOffSnapshot = snap;
  portEXIT_CRITICAL(&canRecoveryMux);
}

static void canTwaiResetErrorAlertWindow() {
  portENTER_CRITICAL(&canRecoveryMux);
  canTwaiErrorAlertWindow = {};
  portEXIT_CRITICAL(&canRecoveryMux);
  // Called on the TWAI task or while it is stopped. Restart cannot shorten backoff.
  mux1Retry = {};
  mux1Keepalive = {};
  mux1BusPhase = {};
  mux1IsolatedShotArmed = false;
}

static void canTwaiObserveErrorAlerts(uint32_t errorMask, bool busOff,
                                      uint32_t now) {
  const bool longBackoff = busOff || (errorMask & TWAI_ALERT_ERR_PASS);
  const bool pause = longBackoff || (errorMask & TWAI_ALERT_BUS_ERROR);
  const int64_t nowUs = esp_timer_get_time();
  portENTER_CRITICAL(&canRecoveryMux);
  // Isolated: a lone BUS_ERROR with no pause running and no BUS_ERROR in the last gap.
  const bool isolatedBusError = pause && !longBackoff && nowUs >= mux1BackoffUntilUs &&
      (!(canTwaiErrorAlertWindow.seenMask & TWAI_ALERT_BUS_ERROR) ||
       (uint32_t)(now - canTwaiErrorAlertWindow.lastBusErrorMs) >= MUX1_ISOLATED_BUS_ERROR_GAP_MS);
  canTwaiErrorAlertWindow.seenMask |= errorMask;
  if (pause) {
    const int64_t untilUs = nowUs + (longBackoff ? 1000000 : 250000);
    if (untilUs > mux1BackoffUntilUs) mux1BackoffUntilUs = untilUs;
    if (busOff) mux1BackoffBusOffCount++;
    else if (longBackoff) mux1BackoffErrPassCount++;
    else mux1BackoffBusErrorCount++;
  }
  if (errorMask & TWAI_ALERT_TX_FAILED)
    canTwaiErrorAlertWindow.lastTxFailedMs = now;
  if (errorMask & TWAI_ALERT_ERR_PASS)
    canTwaiErrorAlertWindow.lastErrPassMs = now;
  if (errorMask & TWAI_ALERT_BUS_ERROR)
    canTwaiErrorAlertWindow.lastBusErrorMs = now;
  if (busOff) {
    canTwaiBusOffAlertEvidence.valid = true;
    canTwaiBusOffAlertEvidence.seenMask = canTwaiErrorAlertWindow.seenMask;
    canTwaiBusOffAlertEvidence.batchMask = errorMask;
    canTwaiBusOffAlertEvidence.txFailedAgeMs =
        (canTwaiErrorAlertWindow.seenMask & TWAI_ALERT_TX_FAILED)
            ? (uint32_t)(now - canTwaiErrorAlertWindow.lastTxFailedMs)
            : 999999UL;
    canTwaiBusOffAlertEvidence.errPassAgeMs =
        (canTwaiErrorAlertWindow.seenMask & TWAI_ALERT_ERR_PASS)
            ? (uint32_t)(now - canTwaiErrorAlertWindow.lastErrPassMs)
            : 999999UL;
    canTwaiBusOffAlertEvidence.busErrorAgeMs =
        (canTwaiErrorAlertWindow.seenMask & TWAI_ALERT_BUS_ERROR)
            ? (uint32_t)(now - canTwaiErrorAlertWindow.lastBusErrorMs)
            : 999999UL;
  }
  portEXIT_CRITICAL(&canRecoveryMux);

  if ((errorMask & TWAI_ALERT_BUS_ERROR) && mux1KeepaliveLastTxUs &&
      nowUs - mux1KeepaliveLastTxUs <= MUX1_KEEPALIVE_COLLISION_WINDOW_US) {
    mux1KeepaliveCollisionCount++;
    mux1KeepaliveLastTxUs = 0;
  }
  if (pause) {
    // ERR_PASS/BUS_OFF or a repeated BUS_ERROR disarms; only an isolated one arms.
    mux1IsolatedShotArmed = isolatedBusError;
    mux1IsolatedShotArmedMs = now;
    mux1Retry.left = 0;
    mux1Keepalive.valid = false;
  } else if (errorMask & TWAI_ALERT_TX_FAILED) {
    mux1RetryCheckCompletion();
  }
}

static void canBTraceFreezeBusOff(uint32_t now) {
  portENTER_CRITICAL(&canBTxTraceMux);
  const uint8_t count = canBTxTraceLiveCount;
  const uint8_t start = (uint8_t)((canBTxTraceLiveHead + CAN_B_TX_TRACE_CAPACITY - count) % CAN_B_TX_TRACE_CAPACITY);
  for (uint8_t i = 0; i < count; i++)
    canBTxTraceFrozen[i] = canBTxTraceLive[(uint8_t)((start + i) % CAN_B_TX_TRACE_CAPACITY)];
  for (uint8_t i = count; i < CAN_B_TX_TRACE_CAPACITY; i++) canBTxTraceFrozen[i] = {};
  canBTxTraceFrozenCount = count;
  canBTxTraceFrozenMs = now;
  canBTxTraceFrozenBusOffOrdinal = canTwaiBusOffCount + 1U;
  portEXIT_CRITICAL(&canBTxTraceMux);
}

static void canATraceFreezeBusOff(uint32_t now, uint8_t eflg, uint8_t txFailConsecutive) {
  uint32_t overflowCount = 0, overflowLastMs = 0;
  uint8_t overflowFlags = 0;
  mcpRxOverflowSnapshot(overflowCount, overflowLastMs, overflowFlags);
  (void)overflowLastMs;
  (void)overflowFlags;
  const uint32_t ordinal = __atomic_add_fetch(&canAMcpBusOffCount, 1U, __ATOMIC_RELAXED);
  const uint32_t lastA = lastCanAFrameMs;

  portENTER_CRITICAL(&canATxTraceMux);
  const uint8_t count = canATxTraceLiveCount;
  const uint8_t start = (uint8_t)((canATxTraceLiveHead + CAN_A_TX_TRACE_CAPACITY - count) % CAN_A_TX_TRACE_CAPACITY);
  for (uint8_t i = 0; i < count; i++)
    canATxTraceFrozen[i] = canATxTraceLive[(uint8_t)((start + i) % CAN_A_TX_TRACE_CAPACITY)];
  for (uint8_t i = count; i < CAN_A_TX_TRACE_CAPACITY; i++) canATxTraceFrozen[i] = {};
  canATxTraceFrozenCount = count;
  canATxTraceFrozenMs = now;
  canATxTraceFrozenBusOffOrdinal = ordinal;
  canALastBusOffSnapshot.valid = true;
  canALastBusOffSnapshot.capturedMs = now;
  canALastBusOffSnapshot.eflg = eflg;
  canALastBusOffSnapshot.txFailConsecutive = txFailConsecutive;
  canALastBusOffSnapshot.rxAgeMs = lastA ? (uint32_t)(now - lastA) : 0;
  canALastBusOffSnapshot.rxOverflowCount = overflowCount;
  canALastBusOffSnapshot.txOk = mcpTxOk;
  canALastBusOffSnapshot.txFail = mcpTxFail;
  portEXIT_CRITICAL(&canATxTraceMux);
  canBusOffPersistenceMarkDirty(CAN_BUS_OFF_BUS_A_PURE);
}

// Initialize the MCP2515 and publish readiness only after every stage succeeds.
// All setup/recovery paths use the same checked sequence and MCP_CLOCK.
static bool mcpInitChecked() {
  mcpReady = false;
  const MCP2515::ERROR resetErr = Can_A.reset();
  delay(2); // conservative margin beyond MCP2515 128-cycle oscillator startup
  const MCP2515::ERROR rateErr = (resetErr == MCP2515::ERROR_OK)
                                   ? Can_A.setBitrate(CAN_500KBPS, MCP_CLOCK)
                                   : resetErr;
  const MCP2515::ERROR modeErr = (rateErr == MCP2515::ERROR_OK)
                                   ? Can_A.setNormalMode()
                                   : rateErr;
  const bool ok = resetErr == MCP2515::ERROR_OK &&
                  rateErr == MCP2515::ERROR_OK &&
                  modeErr == MCP2515::ERROR_OK;
  mcpReady = ok;
  if (ok) {
    mcpTxFailConsecutive = 0;
    mcpState = 0;
  } else {
    mcpState = 2;
    T2CAN_SERIAL_PRINTF("[CAN A] init failed: reset=%d bitrate=%d mode=%d\n",
                  (int)resetErr, (int)rateErr, (int)modeErr);
  }
  return ok;
}

static bool mcpReinit() {
  return mcpInitChecked();
}

static void canTwaiHandleAlerts() {
  uint32_t twaiAlerts = 0;
  if (twai_read_alerts(&twaiAlerts, 0) != ESP_OK || twaiAlerts == 0) return;
  const uint32_t errorAlerts = twaiAlerts &
      (TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_ERROR);
  const bool busOff = (twaiAlerts & TWAI_ALERT_BUS_OFF) != 0;
  if (!(errorAlerts || busOff)) return;
  const uint32_t alertNow = (uint32_t)millis();
  canTwaiObserveErrorAlerts(errorAlerts, busOff, alertNow);
  if (busOff) {
    twai_status_info_t alertSt = {};
    canBTraceFreezeBusOff(alertNow);
    if (twai_get_status_info(&alertSt) == ESP_OK) {
      recordTwaiBusOffSnapshot(alertSt, alertNow);
    }
  }
}

static void canTaskMcp(void* arg) {
  T2CAN_SERIAL_PRINTLN("[CAN A] MCP2515 task started");
  canTaskDiagnosticsResetPure(canTaskMcpDiagnostics);
  for (;;) {
    const uint32_t loopStartMs = (uint32_t)millis();
    canTaskMcpHeartbeatMs = loopStartMs;
    canTaskDiagnosticsHeartbeatPure(canTaskMcpDiagnostics, loopStartMs,
                                    (uint32_t)micros());
    if (canTasksStopping || canMaintenanceActive()) {
      canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                       CAN_TASK_STAGE_QUIESCE,
                                       (uint32_t)millis());
      canTaskMcpQuiesced = true;
      while (canTasksStopping || canMaintenanceActive()) vTaskDelay(pdMS_TO_TICKS(5));
      canTaskMcpQuiesced = false;
      continue;
    }
    // ── BOUNDED READ LOOP ──
    // Process each MCP2515 frame before reading the next. The 32-frame yield
    // budget and task priority remain unchanged; saved settings cannot batch RX.
    static constexpr uint8_t MCP_PREFETCH_CAPACITY = canARxReadBatchBudgetPure();
    const uint8_t readBatchBudget = canARxReadBatchBudgetPure();
    struct can_frame prefetched[MCP_PREFETCH_CAPACITY];
    uint32_t prefetchedRxMs[MCP_PREFETCH_CAPACITY];
    uint8_t processed = 0;
    bool noMoreFrames = false;
    canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                     CAN_TASK_STAGE_RECEIVE,
                                     (uint32_t)millis());
    while (processed < MCP_RX_BUDGET && !noMoreFrames) {
      const uint32_t countryRxEpoch = canTxEpochSnapshot();
      uint8_t batch = 0;
      while (batch < readBatchBudget &&
             processed + batch < MCP_RX_BUDGET &&
             Can_A.readMessage(&prefetched[batch]) == MCP2515::ERROR_OK) {
        prefetchedRxMs[batch] = (uint32_t)millis();
        batch++;
      }
      if (batch == 0) break;
      noMoreFrames = batch < readBatchBudget;
      for (uint8_t bi = 0; bi < batch; ++bi) {
      canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                       CAN_TASK_STAGE_PROCESS,
                                       (uint32_t)millis());
      const struct can_frame &rxf = prefetched[bi];
      processed++;
      const uint32_t frameNow = (uint32_t)millis();
      lastCanAFrameMs = frameNow;
      mcpRxCount++;
      canRxObserve(CAN_RX_BUS_PARTY, frameNow);
      if ((rxf.can_id & 0xC0000000UL) == 0) preheatRuntimeIngestCanA(rxf);
      // All downstream decoders and TX decisions expect standard
      // 11-bit DATA frames. Aggregate telemetry still counts rejected frames.
      if ((rxf.can_id & 0xC0000000UL) != 0) continue;
      const uint16_t partyId = (uint16_t)(rxf.can_id & 0x7FF);
      canTxMarkFresh(CAN_TX_FRESH_PARTY); // physical CAN A fresh in this recovery epoch
      bootCaptureObservePartyFrame(partyId, rxf.can_dlc, rxf.data);
      researchCaptureObserveParty(partyId, rxf.can_dlc, rxf.data);
      driverMonitorCaptureObserve(DRIVER_MONITOR_BUS_A, partyId, rxf.can_dlc, rxf.data);
      if (partyId == 0x7FF && rxf.can_dlc == 8)
        countryOverrideObserve7ffCanA(rxf, countryRxEpoch);
      if (partyId == 0x238 && rxf.can_dlc == 8)
        countryOverrideObserve238CanA(rxf, countryRxEpoch);
      canADetectObserve(partyId, rxf.can_dlc, rxf.data);
      if (canADetectedRole == CAN_BUS_DETECT_PARTY)
        speedOrchObserveCan(false, partyId, rxf.can_dlc, rxf.data);
      if (partyId == 0x3FD && rxf.can_dlc == 8)
        visionControlObserveBody(rxf, countryRxEpoch, prefetchedRxMs[bi]);
      if (activeCanAIsParty()) {
        // Detected Party CAN on CAN A: Nag Killer torque path.
        nagProcessMcpFrame(rxf);
      } else if (activeCanAIsBody()) {
        if (partyId == LEFTSTALK_ID)
          turnIntentObserve249(rxf.data, rxf.can_dlc);
      }
      }
      canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                       CAN_TASK_STAGE_RECEIVE,
                                       (uint32_t)millis());
    }

    canARxDiagnosticsCompleteLoopPure(canARxDiagnostics, processed,
                                      MCP_RX_BUDGET);
    canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                     CAN_TASK_STAGE_SERVICE,
                                     (uint32_t)millis());

    // ── STATUS CHECK / RECOVERY (1 Hz) ──
    canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                     CAN_TASK_STAGE_STATUS,
                                     (uint32_t)millis());
    unsigned long now = millis();
    if (now - lastMcpStatusMs >= 1000) {
      lastMcpStatusMs = now;

      // Read the REAL MCP2515 error flags (EFLG register).
      uint8_t eflg = Can_A.getErrorFlags();
      mcpLastErrorFlags = eflg;
      mcpLastErrorFlagsMs = (uint32_t)now;

      // 1) RX overflow: MUST be cleared, otherwise the controller stops
      //    receiving in this buffer and the Nag Killer appears frozen.
      if (eflg & (MCP2515::EFLG_RX0OVR | MCP2515::EFLG_RX1OVR)) {
        mcpRxOverflowObserve((uint32_t)now, eflg);
        canARxDiagnosticsObserveOverflowPure(
            canARxDiagnostics, (uint32_t)now, eflg,
            (eflg & MCP2515::EFLG_RX0OVR) != 0,
            (eflg & MCP2515::EFLG_RX1OVR) != 0);
        Can_A.clearRXnOVR();
        T2CAN_SERIAL_PRINTLN("[CAN A] RX overflow flags cleared");
      }

      // 2) REAL bus-off via EFLG_TXBO (not only TX failures).
      uint8_t consecutive = mcpTxFailConsecutive;
      bool busOff = (eflg & MCP2515::EFLG_TXBO) || (consecutive > 5);

      if (busOff) {
        const bool newlyObservedBusOff = mcpState != 2;
        if (newlyObservedBusOff) canATraceFreezeBusOff((uint32_t)now, eflg, consecutive);
        mcpState = 2; // BUS-OFF
        if (now - lastMcpRecoverMs > 3000) {
          lastMcpRecoverMs = now;
          T2CAN_SERIAL_PRINTF("[CAN A] MCP2515 bus-off (eflg=0x%02X txFailSeq=%u), reset...\n",
                        eflg, consecutive);
          invalidateCanTxStateForCanARecovery();
          if (!mcpReinit()) requestCanSubsystemRestart(CAN_SUP_HARD_STALE, CAN_REC_MCP_REINIT_FAIL);
        }
      } else if (consecutive > 0 || (eflg & (MCP2515::EFLG_TXWAR | MCP2515::EFLG_RXWAR))) {
        mcpState = 1; // Warning
      } else {
        mcpState = 0; // OK
      }
    }

    canTaskDiagnosticsEnterStagePure(canTaskMcpDiagnostics,
                                     CAN_TASK_STAGE_DELAY,
                                     (uint32_t)millis());
    canTaskDiagnosticsFinishLoopPure(canTaskMcpDiagnostics,
                                     (uint32_t)micros());
    vTaskDelay(1);
  }
}

static void canTaskTwai(void* arg) {
  T2CAN_SERIAL_PRINTLN("[CAN B] TWAI task started");
  unsigned long lastTwaiStatusMs = 0;
  unsigned long lastNoCanWarn = 0;
  uint32_t lastQueueStatusMs = 0;
  uint32_t lastTwaiYieldMs = (uint32_t)millis();

  canTaskDiagnosticsResetPure(canTaskTwaiDiagnostics);
  for (;;) {
    const uint32_t loopStartMs = (uint32_t)millis();
    canTaskTwaiHeartbeatMs = loopStartMs;
    canTaskDiagnosticsHeartbeatPure(canTaskTwaiDiagnostics, loopStartMs,
                                    (uint32_t)micros());
    if (canTasksStopping || canMaintenanceActive()) {
      canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                       CAN_TASK_STAGE_QUIESCE,
                                       (uint32_t)millis());
      canTaskTwaiQuiesced = true;
      while (canTasksStopping || canMaintenanceActive()) vTaskDelay(pdMS_TO_TICKS(5));
      canTaskTwaiQuiesced = false;
      continue;
    }
    // Drain completion/error alerts before the potentially busy RX batch so
    // TX_SUCCESS observation latency stays bounded by one task loop.
    canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                     CAN_TASK_STAGE_ALERTS,
                                     (uint32_t)millis());
    canTwaiHandleAlerts();
    twai_message_t f;
    uint8_t rxBudget = 0;
    canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                     CAN_TASK_STAGE_RECEIVE,
                                     (uint32_t)millis());
    uint32_t countryRxEpoch = canTxEpochSnapshot();
    // Keep draining RX first. Block in twai_receive while idle or waiting for
    // the winning higher-priority frame to finish (~250 us) so Core 1 stays
    // responsive to canTaskMcp without busy-spinning or blind 1 ms sleeps.
    const uint32_t rxWaitTicks = mux1RetryReadyNow() ? 0u
        : (mux1Retry.left ? pdMS_TO_TICKS(1) : pdMS_TO_TICKS(2));
    const uint32_t rxWaitStartUs = (uint32_t)micros();
    esp_err_t rxResult = twai_receive(&f, rxWaitTicks);
    const bool rxBlocked = rxWaitTicks != 0u &&
        (uint32_t)((uint32_t)micros() - rxWaitStartUs) >= 100u;
    uint32_t stockRxMs = (uint32_t)millis();
    while (rxBudget < TWAI_RX_DRAIN_BUDGET && rxResult == ESP_OK) {
      rxBudget++;
      if (!f.extd && !f.rtr) canTxMarkFresh(CAN_TX_FRESH_VH);
      canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                       CAN_TASK_STAGE_PROCESS,
                                       (uint32_t)millis());
      // 0x3FD mux1 fast path: the DMS clone is sent before RX-gap accounting,
      // capture, and normal decoding to keep it close to the stock frame.
      bool mux1StockClaimed = false;
      if (!f.extd && !f.rtr && f.identifier == 0x3FD && f.data_length_code == 8u) {
        const bool isMux1 = readMuxID(f.data) == 1u;
        mux1ObserveAny3fd(stockRxMs, isMux1);
        if (isMux1) {
          visionControlCacheStock(VISION_CONTROL_CHASSIS_PURE, f.data, countryRxEpoch, stockRxMs);
          mux1KeepaliveObserveStock(f, countryRxEpoch, stockRxMs);
          mux1StockClaimed = dmsTransmit(f, stockRxMs);
        }
      }
      // A full drain must not starve a pending retry: read alerts first so a bus
      // error still cancels it.
      if (mux1Retry.left && (rxBudget % TWAI_RX_RETRY_SERVICE_FRAMES) == 0u) {
        canTwaiHandleAlerts();
        mux1RetryService();
      }
      // Keep the supervisor heartbeat alive even under sustained CAN B traffic.
      const uint32_t frameNow = (uint32_t)millis();
      canTaskTwaiHeartbeatMs = frameNow;
      canTaskDiagnosticsPulsePure(canTaskTwaiDiagnostics, frameNow);
      const uint32_t previousCanBFrameMs = lastCanBFrameMs;
      if (previousCanBFrameMs != 0) {
        const uint32_t rxGapMs = (uint32_t)(frameNow - previousCanBFrameMs);
        canBLastRxGapMs = rxGapMs;
        if (rxGapMs > canBMaxRxGapMs) canBMaxRxGapMs = rxGapMs;
      }
      lastCanBFrameMs = frameNow;
      canRxObserve(CAN_RX_BUS_VH, frameNow);
      if (!f.extd && !f.rtr) preheatRuntimeIngestCanB(f);
      // Only standard 11-bit DATA frames may reach Tesla decoders or TX paths.
      if (!f.extd && !f.rtr) {
        canTxMarkFresh(CAN_TX_FRESH_VH);
        bootCaptureObserveVhFrame(f.identifier, f.data_length_code);
        researchCaptureObserveVh((uint16_t)f.identifier, f.data_length_code, f.data);
        driverMonitorCaptureObserve(DRIVER_MONITOR_BUS_B, (uint16_t)f.identifier, f.data_length_code, f.data);
        canBDetectObserve(f.identifier, f.data_length_code, f.data);
        switch (f.identifier) {
        case VISUAL_DEBUG_ID:
          if (activeCanBIsChassis()) turnIntentObserve24A(f.data, f.data_length_code, frameNow);
          break;
        case 280:
          if (activeCanBIsChassis() && f.data_length_code >= 7) handle280(f.data);
          break;
        case 390:
          if (activeCanBIsChassis() && f.data_length_code >= 8) handle390(f.data);
          break;
        case 921:
          if (canBDetectedRole == CAN_BUS_DETECT_CHASSIS)
            speedOrchObserveCan(true, 0x399u, f.data_length_code, f.data);
          if (activeCanBIsChassis() && f.data_length_code >= 6) {
            (void)isaProcessTwai399(f);
            handle921(f.data, f.data_length_code);
          }
          break;
        case 0x3C2:
          if (canBDetectedRole == CAN_BUS_DETECT_CHASSIS)
            speedOrchObserveCan(true, 0x3C2u, f.data_length_code, f.data);
          break;
        // Public-DBC reference: UI_driverAssistMapData road context.
        case 0x238:
          if (f.data_length_code >= 5) handleRoadContext238(f.data, f.data_length_code);
          countryOverrideObserve238CanB(f, countryRxEpoch);
          break;
        case 0x7FF:
          countryOverrideObserve7ffCanB(f, countryRxEpoch);
          break;

        // 1016 (SPR) is read on CAN B.
        case DRIVER_ASSIST_ID:
          handle1016(f.data, f.data_length_code);
          break;
        case 1021:
          if (f.data_length_code >= 8) {
            uint8_t mux = readMuxID(f.data);
            if (mux == 1) {
              dmsObserveStock(f.data, f.data_length_code);
              visionControlObserveStock(f, countryRxEpoch, mux1StockClaimed, stockRxMs);
            }
          }
          break;

        default:
          break;
        }
      }
      canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                       CAN_TASK_STAGE_RECEIVE,
                                       (uint32_t)millis());
      countryRxEpoch = canTxEpochSnapshot();
      rxResult = rxBudget < TWAI_RX_DRAIN_BUDGET ? twai_receive(&f, 0) : ESP_ERR_TIMEOUT;
      stockRxMs = (uint32_t)millis();
    }

    // Refresh Summon evidence before periodic servicing. Queue priority uses
    // fresh real gear rather than gateParked.
    canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                     CAN_TASK_STAGE_SERVICE,
                                     (uint32_t)millis());
    refreshSummonState();
    preheatRuntimeTick();
    speedOrchServiceTwai();
    const uint32_t captureNow = (uint32_t)millis();
    researchCaptureTick(captureNow);
    driverMonitorCaptureTick(captureNow);
    const uint32_t queueNow = (uint32_t)millis();
    if ((uint32_t)(queueNow - lastQueueStatusMs) >= TWAI_QUEUE_TELEMETRY_PERIOD_MS) {
      lastQueueStatusMs = queueNow;
      twaiReadQueueStatus();
    }

    // Read alerts again after RX/tick work. BUS_OFF snapshot behavior is
    // preserved; d3 additionally consumes TX_IDLE/TX_SUCCESS for diagnostics.
    canTwaiHandleAlerts();
    // After the RX drain and alert read, so a newer stock frame or a bus error
    // always wins over a pending retry.
    if (rxBudget < TWAI_RX_DRAIN_BUDGET) mux1RetryService();
    if (rxBudget < TWAI_RX_DRAIN_BUDGET) mux1KeepaliveService();

    // TWAI status / recovery. Recovery ends in STOPPED, so explicitly
    // restart the driver instead of leaving CAN B silent after BUS_OFF.
    canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                     CAN_TASK_STAGE_STATUS,
                                     (uint32_t)millis());
    unsigned long now = millis();
    if (now - lastTwaiStatusMs >= 1000) {
      lastTwaiStatusMs = now;
      twai_status_info_t st = {};
      if (twai_get_status_info(&st) == ESP_OK) {
        if (st.state == TWAI_STATE_RUNNING) {
          twaiReady = true;
        } else if (st.state == TWAI_STATE_BUS_OFF) {
          twaiReady = false;
          canTwaiBusOffCount++;
          canTwaiLastEventReason = CAN_REC_TWAI_BUS_OFF;
          canTwaiLastEventMs = (uint32_t)now;
          uint32_t frozenOrdinal = 0, frozenMs = 0;
          portENTER_CRITICAL(&canBTxTraceMux);
          frozenOrdinal = canBTxTraceFrozenBusOffOrdinal;
          frozenMs = canBTxTraceFrozenMs;
          portEXIT_CRITICAL(&canBTxTraceMux);
          bool snapshotValid = false;
          uint32_t snapshotCapturedMs = 0;
          portENTER_CRITICAL(&canRecoveryMux);
          snapshotValid = canTwaiLastBusOffSnapshot.valid;
          snapshotCapturedMs = canTwaiLastBusOffSnapshot.capturedMs;
          portEXIT_CRITICAL(&canRecoveryMux);
          bool snapshotMatchesFrozen = snapshotValid &&
              snapshotCapturedMs == frozenMs &&
              frozenOrdinal == canTwaiBusOffCount;
          if (frozenOrdinal != canTwaiBusOffCount) {
            // Alert delivery is normally immediate. If it was missed, preserve
            // the old poll-based behavior as a fail-safe and freeze now.
            canTwaiObserveErrorAlerts(0u, true, (uint32_t)now);
            canBTraceFreezeBusOff((uint32_t)now);
            frozenMs = (uint32_t)now;
            snapshotMatchesFrozen = false;
          }
          if (!snapshotMatchesFrozen) {
            // The alert path may have frozen trace/evidence while its immediate
            // status read failed. Complete that snapshot from this poll.
            recordTwaiBusOffSnapshot(st, frozenMs);
          }
          canBusOffPersistenceMarkDirty(CAN_BUS_OFF_BUS_B_PURE);
          T2CAN_SERIAL_PRINTLN("[CAN B] TWAI bus-off -> recovery started");
          invalidateCanTxStateForCanBRecovery();
          const esp_err_t recoveryErr = twai_initiate_recovery();
          if (recoveryErr == ESP_OK) {
            canTwaiLocalRecoveryStartCount++;
          } else {
            canTwaiRecoveryStartFailCount++;
            canTwaiLastEventReason = CAN_REC_TWAI_RECOVERY_FAIL;
            canTwaiLastEventMs = (uint32_t)now;
            T2CAN_SERIAL_PRINTF("[CAN B] TWAI recovery start failed: %s\n", esp_err_to_name(recoveryErr));
            requestCanSubsystemRestart(CAN_SUP_HARD_STALE, CAN_REC_TWAI_RECOVERY_FAIL);
          }
        } else if (st.state == TWAI_STATE_STOPPED) {
          twaiReady = false;
          canTwaiStoppedCount++;
          if (canTwaiLastEventReason == CAN_REC_NONE) {
            canTwaiLastEventReason = CAN_REC_TWAI_STOPPED;
            canTwaiLastEventMs = (uint32_t)now;
          }
          invalidateCanTxStateForCanBRecovery();
          esp_err_t rs = twai_start();
          if (rs == ESP_OK) {
            canTwaiRestartOkCount++;
            canTwaiResetErrorAlertWindow();
            twaiReady = true;
            T2CAN_SERIAL_PRINTLN("[CAN B] TWAI recovery complete -> restarted");
          } else {
            canTwaiRestartFailCount++;
            canTwaiLastEventReason = CAN_REC_TWAI_RESTART_FAIL;
            canTwaiLastEventMs = (uint32_t)now;
            T2CAN_SERIAL_PRINTF("[CAN B] TWAI restart failed: %s\n", esp_err_to_name(rs));
            requestCanSubsystemRestart(CAN_SUP_HARD_STALE, CAN_REC_TWAI_RESTART_FAIL);
          }
        } else {
          twaiReady = false;
        }
      }
    }

    // No-CAN warning (shared counter)
    if ((millis() - bootTime) > 20000 && canRxTotal() == 0) {
      if (millis() - lastNoCanWarn > 5000) {
        T2CAN_SERIAL_PRINTLN("No CAN frames yet on either bus, staying alive.");
        lastNoCanWarn = millis();
      }
    }

    canTaskDiagnosticsEnterStagePure(canTaskTwaiDiagnostics,
                                     CAN_TASK_STAGE_DELAY,
                                     (uint32_t)millis());
    canTaskDiagnosticsFinishLoopPure(canTaskTwaiDiagnostics,
                                     (uint32_t)micros());
    const uint32_t yieldNow = (uint32_t)millis();
    if (rxBlocked || rxBudget == 0) {
      lastTwaiYieldMs = yieldNow;
    } else if (rxBudget >= TWAI_RX_DRAIN_BUDGET ||
               (uint32_t)(yieldNow - lastTwaiYieldMs) >= 5u) {
      vTaskDelay(1);
      lastTwaiYieldMs = (uint32_t)millis();
    }
  }
}


// ═══════════════════════════════════════════════════════════════
// RECOVERY-ONLY CAN SUBSYSTEM SUPERVISOR
// ═══════════════════════════════════════════════════════════════

static inline bool recoveryFresh(uint32_t now, uint32_t ts, uint32_t timeoutMs) {
  return ts != 0 && (uint32_t)(now - ts) <= timeoutMs;
}

static void recordCanTaskHeartbeatTimeout(uint32_t now, bool aDead, bool bDead) {
  const uint8_t cause = aDead
      ? (bDead ? CAN_TASK_HEARTBEAT_BOTH : CAN_TASK_HEARTBEAT_A)
      : (bDead ? CAN_TASK_HEARTBEAT_B : CAN_TASK_HEARTBEAT_NONE);
  if (cause == CAN_TASK_HEARTBEAT_NONE) return;
  const uint8_t stateA = canTaskStateCode(canTaskMcpHandle);
  const uint8_t stateB = canTaskStateCode(canTaskTwaiHandle);
  const uint32_t stackA = canTaskMcpHandle
      ? (uint32_t)uxTaskGetStackHighWaterMark(canTaskMcpHandle) : 0u;
  const uint32_t stackB = canTaskTwaiHandle
      ? (uint32_t)uxTaskGetStackHighWaterMark(canTaskTwaiHandle) : 0u;
  const CanTaskTimeoutSnapshotPure snapshotA = canTaskDiagnosticsSnapshotPure(
      canTaskMcpDiagnostics, now, stateA, stackA);
  const CanTaskTimeoutSnapshotPure snapshotB = canTaskDiagnosticsSnapshotPure(
      canTaskTwaiDiagnostics, now, stateB, stackB);
  portENTER_CRITICAL(&canRecoveryMux);
  // Snapshot once for the restart request that is about to be queued. The
  // supervisor may loop again before reinitialization starts.
  if (canSupervisorCommand < CAN_SUP_HARD_STALE) {
    canTaskHeartbeatLastCause = cause;
    canTaskHeartbeatLastAgeAms = snapshotA.heartbeatAgeMs;
    canTaskHeartbeatLastAgeBms = snapshotB.heartbeatAgeMs;
    canTaskHeartbeatLastSnapshotA = snapshotA;
    canTaskHeartbeatLastSnapshotB = snapshotB;
    if (cause == CAN_TASK_HEARTBEAT_A) canTaskHeartbeatTimeoutCountA++;
    else if (cause == CAN_TASK_HEARTBEAT_B) canTaskHeartbeatTimeoutCountB++;
    else canTaskHeartbeatTimeoutCountBoth++;
  }
  portEXIT_CRITICAL(&canRecoveryMux);
}

static void requestCanSubsystemRestart(uint8_t reason, uint8_t diagReason) {
  portENTER_CRITICAL(&canRecoveryMux);
  // Keep the first cause at a given supervisor priority. A higher-priority
  // request (for example MANUAL over STALE) replaces both command and cause.
  if (reason > canSupervisorCommand) {
    canSupervisorCommand = reason;
    canPendingHardDiagReason = diagReason;
  }
  portEXIT_CRITICAL(&canRecoveryMux);
}

static bool recoveryMcpColdInit() {
  mcpReady = false;
  if (mcpSpiStarted) {
    SPI.end();
    mcpSpiStarted = false;
    delay(20);
  }

  pinMode(MCP2515_CS, OUTPUT);
  digitalWrite(MCP2515_CS, HIGH);
  if (MCP2515_RST >= 0) {
    pinMode(MCP2515_RST, OUTPUT);
    digitalWrite(MCP2515_RST, HIGH);
    delay(1);
    digitalWrite(MCP2515_RST, LOW);
    delay(2);
    digitalWrite(MCP2515_RST, HIGH);
    delay(2);
  }

  SPI.begin(MCP2515_SCLK, MCP2515_MISO, MCP2515_MOSI, MCP2515_CS);
  mcpSpiStarted = true;
  delay(20);

  return mcpInitChecked();
}

static bool recoveryTwaiInstallFresh() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX,
      TWAI_MODE_NORMAL);
  g.rx_queue_len = 256;
  g.tx_queue_len = TWAI_TX_QUEUE_LEN;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t ie = twai_driver_install(&g, &t, &f);
  if (ie != ESP_OK) {
    twaiReady = false;
    T2CAN_SERIAL_PRINTF("[CAN B] fresh install failed: %s\n", esp_err_to_name(ie));
    return false;
  }
  esp_err_t se = twai_start();
  if (se != ESP_OK) {
    twaiReady = false;
    T2CAN_SERIAL_PRINTF("[CAN B] fresh start failed: %s\n", esp_err_to_name(se));
    twai_driver_uninstall();
    return false;
  }
  uint32_t alerts = TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS |
                    TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF |
                    TWAI_ALERT_RX_DATA | TWAI_ALERT_RX_QUEUE_FULL;
  twai_reconfigure_alerts(alerts, NULL);
  canTwaiResetErrorAlertWindow();
  twaiReady = true;
  return true;
}

static bool recoveryTwaiFullReinit() {
  twaiReady = false;
  twai_status_info_t st = {};
  esp_err_t gs = twai_get_status_info(&st);

  if (gs == ESP_OK) {
    if (st.state == TWAI_STATE_RUNNING) {
      esp_err_t e = twai_stop();
      if (e != ESP_OK) {
        T2CAN_SERIAL_PRINTF("[CAN B] hard stop failed: %s\n", esp_err_to_name(e));
        return false;
      }
    } else if (st.state == TWAI_STATE_BUS_OFF || st.state == TWAI_STATE_RECOVERING) {
      if (st.state == TWAI_STATE_BUS_OFF) {
        esp_err_t e = twai_initiate_recovery();
        if (e != ESP_OK) {
          T2CAN_SERIAL_PRINTF("[CAN B] hard recovery start failed: %s\n", esp_err_to_name(e));
          return false;
        }
      }
      uint32_t start = (uint32_t)millis();
      while ((uint32_t)((uint32_t)millis() - start) < RECOVERY_TWAI_WAIT_MS) {
        twai_status_info_t cur = {};
        if (twai_get_status_info(&cur) != ESP_OK) break;
        if (cur.state == TWAI_STATE_STOPPED) break;
        delay(25);
      }
      twai_status_info_t cur = {};
      if (twai_get_status_info(&cur) == ESP_OK && cur.state != TWAI_STATE_STOPPED) {
        T2CAN_SERIAL_PRINTLN("[CAN B] recovery did not reach STOPPED");
        return false;
      }
    }
  }

  esp_err_t ue = twai_driver_uninstall();
  if (ue != ESP_OK && ue != ESP_ERR_INVALID_STATE) {
    T2CAN_SERIAL_PRINTF("[CAN B] uninstall failed: %s\n", esp_err_to_name(ue));
    return false;
  }

  pinMode(CAN_TX, INPUT);
  pinMode(CAN_RX, INPUT);
  delay(50);
  return recoveryTwaiInstallFresh();
}

// Maintenance never deletes tasks while they may own SPI/state locks and never
// starts a controller. OTA must not touch flash until every owner has parked.
static bool prepareCanForMaintenance() {
  __atomic_store_n(&canMaintenanceRequested, true, __ATOMIC_RELEASE);
  const bool supervisorSelf = canSupervisorHandle &&
      xTaskGetCurrentTaskHandle() == canSupervisorHandle;
  if (supervisorSelf)
    __atomic_store_n(&canMaintenanceSupervisorParked, true, __ATOMIC_RELEASE);
  bool expected = false;
  if (!__atomic_compare_exchange_n(&canMaintenancePreparing, &expected, true,
                                  false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return false;
  const auto finish = [](bool ok) {
    __atomic_store_n(&canMaintenancePreparing, false, __ATOMIC_RELEASE);
    return ok;
  };
  if (__atomic_load_n(&canMaintenanceStopped, __ATOMIC_ACQUIRE)) return finish(true);
  canMaintenanceObservedCanRuntime = canMaintenanceObservedCanRuntime ||
      mcpReady || twaiReady || canSupervisorHandle ||
      canTaskMcpHandle || canTaskTwaiHandle;
  // Publish the hold first; then drain any sender that already owns the barrier.
  canTxAdministrativeHold = true;
  if (canTxBarrierMutex) {
    if (xSemaphoreTake(canTxBarrierMutex, pdMS_TO_TICKS(500)) != pdTRUE) return finish(false);
    canTxAdministrativeHold = true;
    xSemaphoreGive(canTxBarrierMutex);
  }
  uint32_t started = (uint32_t)millis();
  while (canSupervisorHandle &&
         !__atomic_load_n(&canMaintenanceSupervisorParked, __ATOMIC_ACQUIRE)) {
    if ((uint32_t)((uint32_t)millis() - started) >= 2000u) return finish(false);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  started = (uint32_t)millis();
  while ((canTaskMcpHandle && !canTaskMcpQuiesced) ||
         (canTaskTwaiHandle && !canTaskTwaiQuiesced)) {
    if ((uint32_t)((uint32_t)millis() - started) >= 500u) return finish(false);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  // NVS-error safe mode never starts CAN. Capture this before clearing readiness:
  // ESP-IDF 5.5.5 returns INVALID_ARG for the legacy TWAI API's null driver
  // handle, whereas earlier drivers report INVALID_STATE. Do not extend this
  // exception to configured operation or a partially initialized controller.
  const bool setupOnly = !canMaintenanceObservedCanRuntime &&
      vehicleProfileNvsError &&
      !canSupervisorHandle && !canTaskMcpHandle && !canTaskTwaiHandle &&
      !mcpReady && !twaiReady;
  // All CAN owners are parked; a reset GPIO, when present, holds CAN A inactive.
  mcpReady = false;
  if (MCP2515_RST >= 0) {
    pinMode(MCP2515_RST, OUTPUT);
    digitalWrite(MCP2515_RST, LOW);
  }
  twaiReady = false;
  twai_status_info_t st = {};
  const esp_err_t status = twai_get_status_info(&st);
  if (status == ESP_OK) {
    if (st.state == TWAI_STATE_RUNNING && twai_stop() != ESP_OK) return finish(false);
    if (st.state == TWAI_STATE_RECOVERING) return finish(false);
    // Uninstall is legal in STOPPED or BUS_OFF; no bus recovery/start is needed.
    if (twai_driver_uninstall() != ESP_OK) return finish(false);
  } else if (status != ESP_ERR_INVALID_STATE &&
             !(setupOnly && status == ESP_ERR_INVALID_ARG)) {
    return finish(false);
  }
  // Driver uninstall discards both queues and disables the peripheral.
  pinMode(CAN_TX, INPUT);
  pinMode(CAN_RX, INPUT);
  invalidateCanTxStateForFullRecovery();
  __atomic_store_n(&canMaintenanceStopped, true, __ATOMIC_RELEASE);
  return finish(true);
}

static void restartT2CanSafely() {
  // A failed handshake never falls through to an uncoordinated reboot.
  while (!prepareCanForMaintenance()) vTaskDelay(pdMS_TO_TICKS(100));
  ESP.restart();
}

static void recoveryStopCanTasks() {
  canTasksStopping = true;
  canTaskMcpQuiesced = false;
  canTaskTwaiQuiesced = false;

  uint32_t start = (uint32_t)millis();
  while ((!canTaskMcpQuiesced || !canTaskTwaiQuiesced) &&
         (uint32_t)((uint32_t)millis() - start) < 300) {
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  TaskHandle_t a = canTaskMcpHandle;
  TaskHandle_t b = canTaskTwaiHandle;
  canTaskMcpHandle = nullptr;
  canTaskTwaiHandle = nullptr;
  if (a) vTaskDelete(a);
  if (b) vTaskDelete(b);

  canTasksStopping = false;
  canTaskMcpQuiesced = false;
  canTaskTwaiQuiesced = false;
  canTaskMcpHeartbeatMs = 0;
  canTaskTwaiHeartbeatMs = 0;
  canTaskDiagnosticsResetPure(canTaskMcpDiagnostics);
  canTaskDiagnosticsResetPure(canTaskTwaiDiagnostics);
  vTaskDelay(pdMS_TO_TICKS(RECOVERY_TASK_STOP_SETTLE_MS));
}

static bool recoveryStartCanTasks() {
  BaseType_t a = xTaskCreatePinnedToCore(canTaskMcp, "canA", 8192, nullptr, 5, &canTaskMcpHandle, 1);
  if (a != pdPASS) {
    canTaskMcpHandle = nullptr;
    return false;
  }
  BaseType_t b = xTaskCreatePinnedToCore(canTaskTwai, "canB", 8192, nullptr, 6, &canTaskTwaiHandle, 1);
  if (b != pdPASS) {
    vTaskDelete(canTaskMcpHandle);
    canTaskMcpHandle = nullptr;
    canTaskTwaiHandle = nullptr;
    return false;
  }
  return true;
}

static bool recoveryHardReinitialize(uint8_t reason, uint8_t diagReason) {
  if (canSubsystemBusy) return false;
  canSubsystemBusy = true;
  const int8_t bootCapHardIdx = bootCaptureHardStart(reason);
  canLastHardReinitReason = reason;
  canLastHardDiagReason = diagReason;
  canHardReinitCount++;
  T2CAN_SERIAL_PRINTF("[CAN SUP] hard CAN reinitialize #%lu reason=%u diag=%s\n",
                (unsigned long)canHardReinitCount, (unsigned)reason,
                canRecoveryDiagnosticReasonName(diagReason));

  // Preserve only the dashboard presentation. invalidateCanTxStateForFullRecovery()
  // still closes every functional AP/NOA gate before the controllers restart.
  portENTER_CRITICAL(&stateMux);
  apDisplayBeginHardInitPure(apDisplayHold, (uint32_t)millis());
  portEXIT_CRITICAL(&stateMux);

  recoveryStopCanTasks();
  invalidateCanTxStateForFullRecovery();
  bool aOk = recoveryMcpColdInit();
  bool bOk = recoveryTwaiFullReinit();
  bool tasksOk = aOk && bOk && recoveryStartCanTasks();

  lastCanAFrameMs = 0;
  lastCanBFrameMs = 0;
  canInitTime = millis();
  recoveryOneBusStaleStartMs = 0;
  recoveryWakeAcquireStartMs = (reason == CAN_SUP_HARD_ACQUIRE || recoveryEverBothActive)
                                 ? (uint32_t)millis() : 0;
  canSubsystemBusy = false;

  if (!(aOk && bOk && tasksOk)) {
    bootCaptureHardFinish(bootCapHardIdx, false);
    canHardReinitFailCount++;
    T2CAN_SERIAL_PRINTF("[CAN SUP] hard CAN reinitialize FAILED A=%u B=%u tasks=%u\n",
                  aOk ? 1 : 0, bOk ? 1 : 0, tasksOk ? 1 : 0);
    return false;
  }
  bootCaptureHardFinish(bootCapHardIdx, true);
  T2CAN_SERIAL_PRINTLN("[CAN SUP] hard CAN reinitialize complete");
  return true;
}

static void canRecoverySupervisorTick(uint32_t now) {
  canBusOffPersistenceService(now);
}

static void canSupervisorTask(void* arg) {
  T2CAN_SERIAL_PRINTLN("[CAN SUP] recovery-only supervisor started");
  for (;;) {
    uint32_t now = (uint32_t)millis();
    if (canMaintenanceActive()) {
      __atomic_store_n(&canMaintenanceSupervisorParked, true, __ATOMIC_RELEASE);
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    canRecoverySupervisorTick(now);

    // BUS-OFF persistence performs synchronous NVS write/read-back work.
    // Re-sample time afterwards, then use half-range age handling so a
    // concurrently published heartbeat can never look almost 2^32 ms old.
    now = (uint32_t)millis();

    if (!canSubsystemBusy) {
      // Independent task heartbeat: still advances while the vehicle is asleep.
      // Therefore silence on the CAN wires is not confused with a wedged task.
      bool graceDone = (uint32_t)(now - canInitTime) >= RECOVERY_TASK_START_GRACE_MS;
      bool aTaskDead = canTaskMcpHandle && graceDone &&
                       canTaskHeartbeatTimedOutPure(
                           now, canTaskMcpHeartbeatMs,
                           RECOVERY_TASK_HEARTBEAT_TIMEOUT_MS);
      bool bTaskDead = canTaskTwaiHandle && graceDone &&
                       canTaskHeartbeatTimedOutPure(
                           now, canTaskTwaiHeartbeatMs,
                           RECOVERY_TASK_HEARTBEAT_TIMEOUT_MS);
      if (aTaskDead || bTaskDead) {
        T2CAN_SERIAL_PRINTF("[CAN SUP] task heartbeat stale A=%u B=%u\n", aTaskDead ? 1 : 0, bTaskDead ? 1 : 0);
        recordCanTaskHeartbeatTimeout(now, aTaskDead, bTaskDead);
        requestCanSubsystemRestart(CAN_SUP_HARD_STALE, CAN_REC_TASK_HEARTBEAT_TIMEOUT);
      }

      bool aFresh = recoveryFresh(now, lastCanAFrameMs, RECOVERY_BUS_FRESH_MS);
      bool bFresh = recoveryFresh(now, lastCanBFrameMs, RECOVERY_BUS_FRESH_MS);
      bool bothFresh = aFresh && bFresh;
      bool anyFresh = aFresh || bFresh;

      if (bothFresh) {
        if (!recoveryEverBothActive || recoverySleeping || recoveryWakeAcquireStartMs != 0) {
          T2CAN_SERIAL_PRINTLN("[CAN SUP] CAN A+B active");
        }
        recoveryEverBothActive = true;
        recoverySleeping = false;
        recoveryWakeAcquireStartMs = 0;
        recoveryOneBusStaleStartMs = 0;
        recoveryLastBothActiveMs = now;
        recoveryColdRetryCount = 0;
        recoveryColdRetriesExhausted = false;
      } else if (recoveryEverBothActive) {
        // Once a real active session has been observed, both buses going quiet
        // together is treated as normal Tesla sleep, never as a CAN failure.
        if (!anyFresh) {
          recoveryOneBusStaleStartMs = 0;
          if (!recoverySleeping && recoveryLastBothActiveMs != 0 &&
              (uint32_t)(now - recoveryLastBothActiveMs) >= RECOVERY_SLEEP_QUIET_MS) {
            recoverySleeping = true;
            recoveryWakeAcquireStartMs = 0;
            canRecoverySleepCount++;
            T2CAN_SERIAL_PRINTF("[CAN SUP] vehicle CAN sleep #%lu -> passive wait\n",
                          (unsigned long)canRecoverySleepCount);
          }
        } else {
          if (recoverySleeping) {
            recoverySleeping = false;
            recoveryWakeAcquireStartMs = now;
            canRecoveryWakeCount++;
            T2CAN_SERIAL_PRINTF("[CAN SUP] vehicle CAN wake #%lu -> acquire other bus\n",
                          (unsigned long)canRecoveryWakeCount);
          }

          if (recoveryWakeAcquireStartMs == 0) {
            if (recoveryOneBusStaleStartMs == 0) recoveryOneBusStaleStartMs = now;
            if ((uint32_t)(now - recoveryOneBusStaleStartMs) >= RECOVERY_ONE_BUS_STALE_MS &&
                (recoveryLastHardRequestMs == 0 ||
                 (uint32_t)(now - recoveryLastHardRequestMs) >= RECOVERY_HARD_COOLDOWN_MS)) {
              recoveryLastHardRequestMs = now;
              recoveryOneBusStaleStartMs = 0;
              requestCanSubsystemRestart(CAN_SUP_HARD_STALE, CAN_REC_ONE_BUS_STALE);
            }
          }
        }

        if (!recoverySleeping && recoveryWakeAcquireStartMs != 0 &&
            (uint32_t)(now - recoveryWakeAcquireStartMs) >= RECOVERY_WAKE_ACQUIRE_MS &&
            (recoveryLastHardRequestMs == 0 ||
             (uint32_t)(now - recoveryLastHardRequestMs) >= RECOVERY_HARD_COOLDOWN_MS)) {
          recoveryLastHardRequestMs = now;
          recoveryWakeAcquireStartMs = now;
          requestCanSubsystemRestart(CAN_SUP_HARD_ACQUIRE, CAN_REC_WAKE_ACQUIRE_TIMEOUT);
        }
      } else {
        // Cold boot / T-2CAN reset before a full A+B acquisition.
        // Retry hard initialization only a bounded number of times. If the
        // vehicle is simply asleep, stop tearing controllers down and wait for
        // a real CAN frame to wake the acquisition path.
        if (anyFresh && recoveryWakeAcquireStartMs == 0) recoveryWakeAcquireStartMs = now;

        uint32_t sinceInit = (uint32_t)(now - canInitTime);
        bool acquisitionTimedOut = (recoveryWakeAcquireStartMs != 0)
          ? ((uint32_t)(now - recoveryWakeAcquireStartMs) >= RECOVERY_COLD_FIRST_ACQUIRE_MS)
          : (sinceInit >= RECOVERY_COLD_FIRST_ACQUIRE_MS);

        uint32_t interval = (recoveryColdRetryCount == 0)
          ? RECOVERY_COLD_FIRST_ACQUIRE_MS : RECOVERY_COLD_RETRY_INTERVAL_MS;
        bool intervalPassed = (recoveryLastHardRequestMs == 0) ||
                              ((uint32_t)(now - recoveryLastHardRequestMs) >= interval);

        if (acquisitionTimedOut && intervalPassed &&
            recoveryColdRetryCount < RECOVERY_COLD_MAX_RETRIES) {
          recoveryColdRetryCount++;
          recoveryLastHardRequestMs = now;
          recoveryWakeAcquireStartMs = 0;
          T2CAN_SERIAL_PRINTF("[CAN SUP] cold acquire retry %u/%u\n",
                        (unsigned)recoveryColdRetryCount,
                        (unsigned)RECOVERY_COLD_MAX_RETRIES);
          requestCanSubsystemRestart(CAN_SUP_HARD_ACQUIRE, CAN_REC_COLD_ACQUIRE_TIMEOUT);
        } else if (recoveryColdRetryCount >= RECOVERY_COLD_MAX_RETRIES &&
                   !recoveryColdRetriesExhausted) {
          recoveryColdRetriesExhausted = true;
          recoverySleeping = true;
          T2CAN_SERIAL_PRINTLN("[CAN SUP] no RX after bounded retries -> passive sleep/wake wait");
        }

        // If a real frame arrives after passive wait, resume bounded acquisition.
        if (recoveryColdRetriesExhausted && anyFresh) {
          recoveryColdRetriesExhausted = false;
          recoverySleeping = false;
          recoveryColdRetryCount = 0;
          recoveryWakeAcquireStartMs = now;
        }
      }
    }

    uint8_t cmd = CAN_SUP_NONE;
    uint8_t diagReason = CAN_REC_NONE;
    portENTER_CRITICAL(&canRecoveryMux);
    cmd = canSupervisorCommand;
    diagReason = canPendingHardDiagReason;
    canSupervisorCommand = CAN_SUP_NONE;
    canPendingHardDiagReason = CAN_REC_NONE;
    portEXIT_CRITICAL(&canRecoveryMux);

    if (cmd != CAN_SUP_NONE && !canSubsystemBusy) {
      if (!recoveryHardReinitialize(cmd, diagReason)) {
        T2CAN_SERIAL_PRINTLN("[CAN SUP] subsystem recovery failed -> reboot T-2CAN");
        restartT2CanSafely();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ═══════════════════════════════════════════════════════════════
// SETUP / LOOP
// ═══════════════════════════════════════════════════════════════
