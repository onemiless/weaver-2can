#pragma once
#include "text_format_arduino.h"
#include <esp_wifi.h>
#include <esp_netif.h>

// WEB API / OTA / DASHBOARD SERVICE
// Kept in the same translation unit to preserve proven runtime behavior.

// ═══════════════════════════════════════════════════════════════
// WEB SERVER
// ═══════════════════════════════════════════════════════════════


static String nagCfgToJson() {
  NagConfig c;
  const uint8_t variant = nagHumanVariantSnapshot();
  const ModeHConfigPure humanV4 = modeHRuntimeConfigSnapshot();
  portENTER_CRITICAL(&nagCfgMux);
  c = nagCfg;
  portEXIT_CRITICAL(&nagCfgMux);
  bool torqueRightScrollEnabled, tsl9RightPeriodicEnabled;
  uint16_t torqueRightScrollInterval, tsl9RightPeriodicInterval;
  uint8_t torqueRightScrollPattern;
  portENTER_CRITICAL(&nagRightScrollMux);
  torqueRightScrollEnabled = nagTorqueRightScrollEnabled;
  torqueRightScrollInterval = nagTorqueRightScrollIntervalSeconds;
  torqueRightScrollPattern =
      nagRightScrollPatternSanitize(nagTorqueRightScrollPattern);
  tsl9RightPeriodicEnabled = nagTsl9RightPeriodicEnabled;
  tsl9RightPeriodicInterval = nagTsl9RightPeriodicIntervalSeconds;
  portEXIT_CRITICAL(&nagRightScrollMux);
  String s;
  s.reserve(820);
  JsonWriterArduino jw(s);
  jw.boolean("enabled", c.enabled);
  jw.boolean("ignoreApState", c.ignoreApState);
  jw.u32("method", nagMethodSanitizePure(c.method));
  jw.string("methodName", nagMethodNamePure(c.method));
  jw.u32("tsl9Sequence", tsl9SequenceSanitizePure(c.tsl9Sequence));
  jw.string("tsl9SequenceName", tsl9SequenceNamePure(c.tsl9Sequence));
  jw.u32("tsl9Window", tsl9DowngradeWindowSanitizePure(
      c.tsl9DowngradeWindow));
  jw.string("tsl9WindowName", tsl9DowngradeWindowNamePure(
      c.tsl9DowngradeWindow));
  jw.u32("tsl9InputMode", tsl9InputModeSanitizePure(c.tsl9InputMode));
  jw.boolean("torqueRightScrollEnabled", torqueRightScrollEnabled);
  jw.u32("torqueRightScrollIntervalSeconds", torqueRightScrollInterval);
  jw.u32("torqueRightScrollPattern", torqueRightScrollPattern);
  jw.boolean("tsl9RightPeriodicEnabled", tsl9RightPeriodicEnabled);
  jw.u32("tsl9RightPeriodicIntervalSeconds", tsl9RightPeriodicInterval);
  jw.u32("tsl9LegacyRoute", tsl9LegacyRouteSanitizePure(c.tsl9LegacyRoute));
  jw.boolean("tsl9LegacyRouteSelectable",
      vehicleProfileLegacyTsl9RouteSelectable(
          activeVehicleProfile, activeVehicleTopology));
  jw.string("tsl9EffectiveRoute", nagTsl9Body39BSelected()
      ? "BODY_0x39B" : "CHASSIS_0x399");
  jw.boolean("pauseAtZeroSpeed", c.pauseAtZeroSpeed);
  jw.u32("modeHStopBehavior", c.modeHStopBehavior);
  jw.string("modeHStopBehaviorName", nagModeHStopBehaviorNamePure(c.modeHStopBehavior));
  jw.u32("mode", c.mode);
  jw.u32("targetId", c.targetId);
  jw.u32("hoRatePct", c.hoRatePct);
  jw.u32("burstMs", c.burstMs);
  jw.u32("pauseMs", c.pauseMs);
  jw.u32("apStateId", c.apStateId);
  jw.u32("steeringId", c.steeringId);
  jw.u32("humanVariant", variant);
  jw.string("humanVariantCode", nagModeHVariantCodePure(variant));
  jw.string("humanVariantLabel", nagModeHVariantLabelPure(variant));
{
    jw.string("humanPreset", "HUMAN_INTERACTION_OPPOSITE_CARRIER");
    jw.fixed("humanPeakMinNm", (int32_t)humanV4.base.peakMinRaw, 2u);
    jw.fixed("humanPeakMaxNm", (int32_t)humanV4.base.peakMaxRaw, 2u);
    jw.u32("hoPolicy", (uint32_t)humanV4.hoPolicy);
    jw.string("hoPolicyName", modeHHandsOnHoPolicyNamePure(humanV4.hoPolicy));
    jw.fixed("ho1ThresholdNm", (int32_t)humanV4.ho1ThresholdRaw, 2u);
    jw.fixed("ho2ThresholdNm", (int32_t)humanV4.ho2ThresholdRaw, 2u);
    jw.boolean("visualRescueEnabled", humanV4.visualRescueEnabled);
    jw.u32("visualRescueDelayMs", (uint32_t)humanV4.visualRescueDelayMs);
  }
  jw.beginArray("torque");
  for (uint8_t i = 0; i < c.torqueCount; i++) {
    if (i) s += ',';
    JsonWriterArduino tw(s);
    tw.u32("b2", c.torqueB2[i]);
    tw.u32("b3", c.torqueB3[i]);
    const uint16_t raw = ((c.torqueB2[i] & 0x0F) << 8) | c.torqueB3[i];
    const int16_t centiNm = (int16_t)raw - 2050;
    tw.fixed("nm", (int32_t)centiNm, 2u);
    tw.finish();
  }
  jw.endArray();
  jw.finish();
  return s;
}

static String nagStatsToJson() {
  NagContext c;
  portENTER_CRITICAL(&nagCtxMux); c = nagCtx; portEXIT_CRITICAL(&nagCtxMux);
  bool apValid, apActive;
  uint8_t apState4;
  uint32_t dasLast;
  portENTER_CRITICAL(&stateMux);
  apValid = dasAutopilotStateValid;
  apActive = gateAPActive;
  apState4 = dasAutopilotState4;
  dasLast = lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);

  uint32_t txOk, txFail, skDisabled, skBoot, skWarmup, skSelf, skHo, skInvalid, skInactive, skDecision, skStopped, skSpeedStale, stopCarrierTxOk;
  uint32_t bMutex, bMcp, bEpoch, bFresh, bInvalid, sendErr, lastTx, maxGap, sessStart, sessTx;
  uint8_t lastSkip, lastBlock;
  uint32_t lastSkipMs, lastBlockMs;
  portENTER_CRITICAL(&nagDiagMux);
  txOk=nagTxOk; txFail=nagTxFail;
  skDisabled=nagSkipDisabled; skBoot=nagSkipBootDelay; skWarmup=nagSkipWarmup; skSelf=nagSkipSelfFrame;
  skHo=nagSkipHandsOn; skInvalid=nagSkipApInvalid; skInactive=nagSkipApInactive; skDecision=nagSkipDecision; skStopped=nagSkipStopped; skSpeedStale=nagSkipSpeedStale; stopCarrierTxOk=nagStopCarrierTxOk;
  bMutex=nagBlockMutex; bMcp=nagBlockMcpNotReady; bEpoch=nagBlockEpoch; bFresh=nagBlockFreshMask;
  bInvalid=nagBlockInvalidMsg; sendErr=nagSendError;
  lastTx=nagLastTxOkMs; maxGap=nagMaxTxGapMs; sessStart=nagSessionStartMs; sessTx=nagSessionTxOk;
  lastSkip=nagLastSkipReason; lastSkipMs=nagLastSkipMs; lastBlock=nagLastTxBlockReason; lastBlockMs=nagLastTxBlockMs;
  portEXIT_CRITICAL(&nagDiagMux);

  const uint32_t now = (uint32_t)millis();
  bool pauseAtZero = false;
  uint8_t nagModeNow = MODE_A;
  uint8_t nagMethodNow = NAG_METHOD_DEFAULT_PURE;
  uint8_t tsl9SequenceNow = TSL9_SEQUENCE_DEFAULT_PURE;
  uint8_t tsl9WindowNow = TSL9_DOWNGRADE_WINDOW_DEFAULT_PURE;
  uint8_t modeHStopBehavior = nagModeHDefaultStopBehaviorPure();
  portENTER_CRITICAL(&nagCfgMux);
  pauseAtZero = nagCfg.pauseAtZeroSpeed;
  nagModeNow = nagCfg.mode;
  nagMethodNow = nagMethodSanitizePure(nagCfg.method);
  tsl9SequenceNow = tsl9SequenceSanitizePure(nagCfg.tsl9Sequence);
  tsl9WindowNow = tsl9DowngradeWindowSanitizePure(
      nagCfg.tsl9DowngradeWindow);
  modeHStopBehavior = nagModeHStopBehaviorValidPure(nagCfg.modeHStopBehavior)
      ? nagCfg.modeHStopBehavior : nagModeHDefaultStopBehaviorPure();
  portEXIT_CRITICAL(&nagCfgMux);
  const uint32_t speedAgeMs = c.lastVehicleSpeedMs == 0 ? 999999UL : (uint32_t)(now - c.lastVehicleSpeedMs);
  const bool speedFresh = c.vehicleSpeedValid && c.lastVehicleSpeedMs != 0 && speedAgeMs <= NAG_SPEED_FRESH_MS;
  const int32_t speedKphX100 = !c.vehicleSpeedValid ? 0
      : (uint16_t)nagPartySpeedKphX100Pure(c.vehicleSpeedRaw);
  const bool humanMode = nagModeNow == MODE_H;
  const uint8_t humanVariant = nagHumanVariantSnapshot();
  const ModeHStatePure humanV4 = humanMode ? modeHRuntimeSnapshot() : ModeHStatePure{};
  const ModeHConfigPure humanV4Config = modeHRuntimeConfigSnapshot();
  const bool humanPaused = humanMode && humanV4.base.phase == MH_PAUSED_STOPPED;
  const bool stoppedGate = nagPauseAtZeroBlocksPure(pauseAtZero, c.vehicleSpeedValid, speedFresh, c.vehicleSpeedRaw) || humanPaused;
  uint32_t tsl9Rx, tsl9Modified, tsl9HandsOnModified;
  uint32_t tsl9TxOk, tsl9TxFail;
  portENTER_CRITICAL(&nagTsl9Mux);
  tsl9Rx = nagTsl9Rx;
  tsl9Modified = nagTsl9Modified;
  tsl9HandsOnModified = nagTsl9HandsOnModified;
  tsl9TxOk = nagTsl9TxOk;
  tsl9TxFail = nagTsl9TxFail;
  portEXIT_CRITICAL(&nagTsl9Mux);
  Tsl9InputSnapshotPure tsl9Input = {};
  bool tsl9InputTemplateValid = false;
  uint32_t tsl9InputTemplateMs = 0;
  uint32_t tsl9InputMux1Count, tsl9InputOk, tsl9InputFail, tsl9InputCleanup, tsl9InputPartialFail;
  portENTER_CRITICAL(&tsl9InputMux);
  tsl9Input = tsl9InputScheduler.snapshot(now);
  if (activeProfileTsl9InputOnBodyCanA()) {
    tsl9InputTemplateValid = tsl9InputCanATemplateValid;
    tsl9InputTemplateMs = tsl9InputCanATemplateMs;
  } else {
    tsl9InputTemplateValid = tsl9InputCanBTemplateValid;
    tsl9InputTemplateMs = tsl9InputCanBTemplateMs;
  }
  tsl9InputMux1Count = tsl9InputMux1Rx;
  tsl9InputOk = tsl9InputTxOk;
  tsl9InputFail = tsl9InputTxFail;
  tsl9InputPartialFail = tsl9InputPartialTxFail;
  tsl9InputCleanup = tsl9InputCleanupTx;
  portEXIT_CRITICAL(&tsl9InputMux);
  const uint16_t humanOutputRaw = humanV4.base.outputRaw != 0u ? humanV4.base.outputRaw : MODE_H_BASE_TORQUE_CENTER_RAW;
  const int16_t humanOutputCenti = (int16_t)humanOutputRaw - 2050;

  String s;
  s.reserve(1750);
  JsonWriterArduino jw(s);
  jw.u32("method", nagMethodNow);
  jw.string("methodName", nagMethodNamePure(nagMethodNow));
  jw.u32("tsl9Sequence", tsl9SequenceNow);
  jw.string("tsl9SequenceName", tsl9SequenceNamePure(tsl9SequenceNow));
  jw.u32("tsl9Window", tsl9WindowNow);
  jw.string("tsl9WindowName", tsl9DowngradeWindowNamePure(tsl9WindowNow));
  jw.u32("tsl9Rx", tsl9Rx);
  jw.u32("tsl9Modified", tsl9Modified);
  jw.u32("tsl9HandsOnModified", tsl9HandsOnModified);
  jw.u32("tsl9TxOk", tsl9TxOk);
  jw.u32("tsl9TxFail", tsl9TxFail);
  jw.boolean("tsl9InputActive", tsl9Input.active);
  jw.boolean("tsl9InputRetryPending", tsl9Input.retryPending);
  jw.boolean("tsl9InputCleanupPending", tsl9Input.cleanupPending);
  jw.u32("tsl9InputMode", tsl9Input.mode);
  jw.u32("tsl9InputStep", tsl9Input.step);
  jw.u32("tsl9InputIntervalMs", tsl9Input.currentIntervalMs);
  jw.u32("tsl9InputNextMs", tsl9Input.nextActionInMs);
  jw.u32("tsl9InputTriggers", tsl9Input.triggerCount);
  jw.u32("tsl9InputSuccess", tsl9Input.successCount);
  jw.u32("tsl9InputCanceled", tsl9Input.failureCancelCount);
  jw.u32("tsl9InputManualDeferrals", tsl9Input.manualDeferralCount);
  jw.u32("tsl9InputLastFailure", tsl9Input.lastFailure);
  jw.boolean("tsl9InputTemplateValid", tsl9InputTemplateValid);
  jw.u32("tsl9InputTemplateAgeMs", tsl9InputTemplateValid
      ? (uint32_t)(now - tsl9InputTemplateMs) : 999999UL);
  jw.u32("tsl9InputMux1Rx", tsl9InputMux1Count);
  jw.u32("tsl9InputTxOk", tsl9InputOk);
  jw.u32("tsl9InputTxFail", tsl9InputFail);
  jw.u32("tsl9InputPartialTxFail", tsl9InputPartialFail);
  jw.u32("tsl9InputCleanupTx", tsl9InputCleanup);
  jw.u32("rx", nagRxFrames);
  jw.u32("echo", nagEchoCount);
  jw.u32("txOk", txOk);
  jw.u32("txFail", txFail);
  jw.u32("mcpTxOkTotal", mcpTxOk);
  jw.u32("mcpTxFailTotal", mcpTxFail);
  jw.u32("latUs", nagEchoLatUs);
  jw.u32("ho", nagRealHo);
  jw.fixed("torque", (int32_t)nagRealTorqueCenti, 2u);
  jw.u32("injHo", nagLastInjectedHo);
  jw.fixed("injNm", (int32_t)nagLastInjectedCenti, 2u);
  jw.u32("uptimeS", (uint32_t)((millis() - bootTime) / 1000));
  jw.u32("apState", c.apState);
  jw.u32("dasState", (uint32_t)(apState4));
  jw.boolean("dasStateValid", apValid);
  jw.u32("handsOnState", c.handsOnState);
  jw.fixed("steeringDeg", (int32_t)c.steeringAngleDeciDeg, 1u);
  jw.fixed("vehicleSpeedKph", (int32_t)speedKphX100, 2u);
  jw.u32("vehicleSpeedRaw", (uint32_t)(c.vehicleSpeedRaw));
  jw.boolean("vehicleSpeedValid", c.vehicleSpeedValid);
  jw.boolean("vehicleSpeedFresh", speedFresh);
  jw.u32("vehicleSpeedAgeMs", speedAgeMs);
  jw.boolean("pauseAtZeroSpeed", pauseAtZero);
  jw.boolean("stoppedGate", stoppedGate);
  jw.boolean("humanMode", humanMode);
  jw.u32("humanVariant", (uint32_t)(humanVariant));
  jw.string("humanVariantCode", nagModeHVariantCodePure(humanVariant));
  jw.string("humanVariantLabel", nagModeHVariantLabelPure(humanVariant));
{
    jw.string("humanPreset", "HUMAN_INTERACTION_OPPOSITE_CARRIER");
    jw.fixed("humanPeakMinNm", (int32_t)humanV4Config.base.peakMinRaw, 2u);
    jw.fixed("humanPeakMaxNm", (int32_t)humanV4Config.base.peakMaxRaw, 2u);
    jw.boolean("visualRescueEnabled", humanV4Config.visualRescueEnabled);
    jw.u32("visualRescueDelayMs", (uint32_t)humanV4Config.visualRescueDelayMs);
    jw.boolean("visualRescuePending", humanV4.visualRescuePending);
    jw.u32("visualRescueCount", humanV4.visualRescueCount);
    jw.string("humanPhase", modeHBasePhaseNamePure(humanV4.base.phase));
    jw.string("humanMotion", modeHBaseMotionNamePure(humanV4.base.motion));
    jw.string("humanEventType", modeHBaseEventTypeNamePure(humanV4.base.event.type));
    jw.u32("humanEventCount", (uint32_t)(humanV4.base.eventCount));
    jw.i32("humanDirection", (int32_t)(humanV4.base.event.direction));
    jw.boolean("humanCarrier", humanV4.base.carrier);
    jw.fixed("humanCarrierSampleNm", (int32_t)humanV4.lastCarrierMagnitudeRaw, 2u);
    jw.boolean("humanCarrierApplied", humanV4.lastCarrierApplied);
    jw.u32("humanSessionAgeMs", (uint32_t)((humanV4.base.sessionStartMs ? now-humanV4.base.sessionStartMs : 0UL)));
  }
  jw.fixed("humanOutputNm", (int32_t)humanOutputCenti, 2u);
  jw.boolean("humanPaused", humanPaused);
  jw.u32("modeHStopBehavior", modeHStopBehavior);
  jw.string("modeHStopBehaviorName", nagModeHStopBehaviorNamePure(modeHStopBehavior));
  jw.boolean("stopCarrierActive", humanPaused && modeHStopBehavior == H_STOP_STOCK_CARRIER);
  jw.u32("stopCarrierTxOk", stopCarrierTxOk);
  jw.u32("apStaleMs", (uint32_t)((c.lastApStateMs == 0) ? 999999UL : (now - c.lastApStateMs)));
  jw.u32("dasAgeMs", (uint32_t)((dasLast == 0) ? 999999UL : (uint32_t)(now-dasLast)));
  jw.u32("stStaleMs", (uint32_t)((c.lastSteeringMs == 0) ? 999999UL : (now - c.lastSteeringMs)));
  jw.i32("canAState", (int32_t)(mcpState));
  jw.boolean("apActive", apValid && apActive);
  jw.u32("lastTxAgeMs", (uint32_t)(lastTx ? (uint32_t)(now-lastTx) : 999999UL));
  jw.u32("maxTxGapMs", maxGap);
  jw.u32("sessionAgeMs", (uint32_t)(sessStart ? (uint32_t)(now-sessStart) : 0UL));
  jw.u32("sessionTxOk", sessTx);
  jw.u32("skipDisabled", skDisabled);
  jw.u32("skipBootDelay", skBoot);
  jw.u32("skipWarmup", skWarmup);
  jw.u32("skipSelfFrame", skSelf);
  jw.u32("skipHandsOn", skHo);
  jw.u32("skipApInvalid", skInvalid);
  jw.u32("skipApInactive", skInactive);
  jw.u32("skipDecision", skDecision);
  jw.u32("skipStopped", skStopped);
  jw.u32("skipSpeedStale", skSpeedStale);
  jw.u32("blockMutex", bMutex);
  jw.u32("blockMcpNotReady", bMcp);
  jw.u32("blockEpoch", bEpoch);
  jw.u32("blockFreshMask", bFresh);
  jw.u32("blockInvalidMsg", bInvalid);
  jw.u32("sendError", sendErr);
  jw.string("lastSkip", nagSkipReasonName(lastSkip));
  jw.u32("lastSkipAgeMs", (uint32_t)(lastSkipMs ? (uint32_t)(now-lastSkipMs) : 999999UL));
  jw.string("lastTxBlock", nagTxBlockReasonName(lastBlock));
  jw.u32("lastTxBlockAgeMs", (uint32_t)(lastBlockMs ? (uint32_t)(now-lastBlockMs) : 999999UL));
  jw.finish();
  return s;
}

static String summonStatsToJson() {
  const uint32_t now = (uint32_t)millis();
  bool ap, parked, summon, aca, spr;
  bool acaStateValid, sprStateValid;
  uint8_t gearSource, sprRaw, confirmedGearState, confirmedGearSource;
  uint32_t acaObservedMs, sprObservedMs, gearObservedMs;
  uint32_t confirmedGearObservedMs, confirmedGearTransitions;
  uint32_t tok, tfail, r280, r390, r921, r1016;

  portENTER_CRITICAL(&stateMux);
  ap = gateAPActive;
  parked = gateParked;
  summon = gateSummoning;
  aca = lastAca;
  spr = sprSeen;
  acaStateValid = acaValid;
  sprStateValid = sprValid;
  acaObservedMs = lastAcaMillis;
  sprObservedMs = lastSprMillis;
  sprRaw = lastSprRaw;
  gearSource = summonGearSource;
  gearObservedMs = summonGearObservedMs;
  confirmedGearState = summonConfirmedGearLatch.state;
  confirmedGearSource = summonConfirmedGearLatch.source;
  confirmedGearObservedMs = summonConfirmedGearLatch.observedMs;
  confirmedGearTransitions = summonConfirmedGearTransitions;
  tok = sumTxOk;
  tfail = sumTxFail;
  r280 = sumRx280;
  r390 = sumRx390;
  r921 = sumRx921;
  r1016 = sumRx1016;
  portEXIT_CRITICAL(&stateMux);

  const SummonRoutePure route = activeSummonRoute();
  const uint32_t gearAge = gearObservedMs ? (uint32_t)(now - gearObservedMs) : 999999UL;
  const uint32_t confirmedGearAge = confirmedGearObservedMs
      ? (uint32_t)(now - confirmedGearObservedMs) : 999999UL;
  const uint32_t acaAge = acaObservedMs ? (uint32_t)(now - acaObservedMs) : 999999UL;
  const uint32_t sprAge = sprObservedMs ? (uint32_t)(now - sprObservedMs) : 999999UL;
  const bool acaFresh = acaStateValid && summonAgeFreshPure(now, acaObservedMs, SUMMON_ACA_FRESH_MS);
  const bool sprFresh = sprStateValid && summonAgeFreshPure(now, sprObservedMs, SUMMON_SPR_FRESH_MS);
  const bool remoteStartupEvidence = (acaFresh && aca) || (sprFresh && sprRaw != 0);
  const uint8_t priorityState = summonPriorityStateSnapshot(now);
  const char *gearBusName = route.gearBusMask == SUMMON_BUS_A
      ? activeProfileCanAName()
      : (route.gearBusMask == SUMMON_BUS_B ? activeProfileCanBName() : "NONE");
  const char *dasBusName = route.dasBusMask == SUMMON_BUS_A
      ? activeProfileCanAName()
      : (route.dasBusMask == SUMMON_BUS_B ? activeProfileCanBName() : "NONE");
  const char *sprBusName = route.sprBusMask == SUMMON_BUS_A
      ? activeProfileCanAName()
      : (route.sprBusMask == SUMMON_BUS_B ? activeProfileCanBName() : "NONE");
  const char *transportBusName = route.transportBusMask == SUMMON_BUS_A
      ? activeProfileCanAName()
      : (route.transportBusMask == SUMMON_BUS_B ? activeProfileCanBName() : "NONE");

  bool roadValid, gpsRoadMatch, navRouteActive, controlledAccess, leftOffRamp, rightOffRamp;
  uint8_t roadClass, roadDlc;
  uint16_t roadCountryCode;
  uint32_t roadLast, roadRxCount;
  uint8_t roadRaw[8];
  portENTER_CRITICAL(&roadContextMux);
  roadValid = roadContextValid;
  roadClass = roadContextRoadClass;
  gpsRoadMatch = roadContextGpsRoadMatch;
  navRouteActive = roadContextNavRouteActive;
  controlledAccess = roadContextControlledAccess;
  leftOffRamp = roadContextLeftOffRamp;
  rightOffRamp = roadContextRightOffRamp;
  roadLast = roadContextLastRxMs;
  roadRxCount = roadContextRxCount;
  roadCountryCode = roadContextCountryCode;
  roadDlc = roadContextDlc;
  memcpy(roadRaw, roadContextRaw, sizeof(roadRaw));
  portEXIT_CRITICAL(&roadContextMux);
  const uint32_t roadAge = roadLast == 0 ? 999999UL : (uint32_t)(now - roadLast);
  const bool roadFresh = roadValid && roadLast != 0 && roadAge <= ROAD_CONTEXT_FRESH_MS;

  twai_status_info_t st = {};
  const bool twaiStatusOk = (twai_get_status_info(&st) == ESP_OK);

  String out;
  out.reserve(2600);
  JsonWriterArduino jw(out);
  jw.raw("monitoring", "true");
  jw.boolean("roadContextValid", roadValid);
  jw.boolean("roadContextFresh", roadFresh);
  jw.u32("roadContextAgeMs", (uint32_t)(roadAge));
  jw.u32("roadContextRxCount", roadRxCount);
  jw.u32("roadContextCountryCode", (uint32_t)roadCountryCode);
  jw.u32("roadContextDlc", (uint32_t)roadDlc);
  jw.string("roadContextRaw", roadValid ? canFrameHexArduino(roadRaw, roadDlc) : String());
  jw.i32("roadClass", (int32_t)(roadClass));
  jw.boolean("gpsRoadMatch", gpsRoadMatch);
  jw.boolean("navRouteActive", navRouteActive);
  jw.boolean("controlledAccess", controlledAccess);
  jw.boolean("leftOffRamp", leftOffRamp);
  jw.boolean("rightOffRamp", rightOffRamp);
  jw.boolean("summonRouteValid", route.valid);
  jw.string("gearBusName", gearBusName);
  jw.string("dasBusName", dasBusName);
  jw.string("sprBusName", sprBusName);
  jw.string("transportBusName", transportBusName);
  jw.boolean("allow186Fallback", route.allow186Fallback);
  jw.u32("gearSource", (uint32_t)(gearSource));
  jw.string("gearSourceName", summonGearSourceNamePure(gearSource));
  jw.u32("gearAgeMs", (uint32_t)(gearAge));
  jw.u32("confirmedGearState", (uint32_t)(confirmedGearState));
  jw.string("confirmedGearStateName", summonConfirmedGearNamePure(confirmedGearState));
  jw.string("confirmedGearSourceName", summonGearSourceNamePure(confirmedGearSource));
  jw.u32("confirmedGearAgeMs", (uint32_t)(confirmedGearAge));
  jw.u32("confirmedGearTransitions", (uint32_t)(confirmedGearTransitions));
  jw.boolean("acaValid", acaStateValid);
  jw.boolean("acaFresh", acaFresh);
  jw.u32("acaAgeMs", (uint32_t)(acaAge));
  jw.boolean("sprValid", sprStateValid);
  jw.u32("sprRaw", (uint32_t)(sprRaw));
  jw.boolean("sprFresh", sprFresh);
  jw.u32("sprAgeMs", (uint32_t)(sprAge));
  jw.boolean("ap", ap);
  jw.boolean("parked", parked);
  jw.boolean("summon", summon);
  jw.boolean("aca", aca);
  jw.boolean("spr", spr);
  jw.boolean("remoteStartupEvidence", remoteStartupEvidence);
  jw.u32("priorityState", (uint32_t)(priorityState));
  jw.string("priorityStateName", summonPriorityStateName(priorityState));
  jw.boolean("loadSheddingActive", priorityState == SUMMON_PRIORITY_READY || priorityState == SUMMON_PRIORITY_ACTIVE);
  jw.u32("txQueueNow", (uint32_t)(twaiTxQueueNow));
  jw.u32("txQueueMax", (uint32_t)(twaiTxQueueMax));
  jw.u32("nonSummonShed", (uint32_t)(twaiNonSummonShed));
  jw.u32("parkSoftShed", (uint32_t)(twaiParkSoftShed));
  jw.u32("readyShed", (uint32_t)(twaiReadyShed));
  jw.u32("activeShed", (uint32_t)(twaiActiveShed));
  jw.u32("txOk", tok);
  jw.u32("txFail", tfail);
  jw.u32("rx280", r280);
  jw.u32("rx390", r390);
  jw.u32("rx921", r921);
  jw.u32("rx1016", r1016);
  jw.i32("canState", twaiStatusOk ? (int32_t)st.state : -1);
  jw.string("canStateName", twaiStatusOk ? twaiStateName(st.state) : "UNAVAILABLE");
  jw.u32("uptimeS", (uint32_t)((millis() - bootTime) / 1000));
  jw.finish();
  return out;
}


static String dasTelemetryStatsToJson() {
  uint32_t now = millis();
  String s;
  s.reserve(256);
  JsonWriterArduino jw(s);
  jw.u32("behaviorType", visualBehaviorType);
  jw.u32("visualDebugRx", visualDebugRxCount);
  jw.u32("visualDebugStaleMs", visualDebugLastMs == 0 ? 999999UL : (now - visualDebugLastMs));
  jw.finish();
  return s;
}


// Read-only turn / lane-change intent for the LAB view. No TX.
static String turnStatsToJson() {
  const uint32_t now = (uint32_t)millis();
  bool seen, selfTest, dasValid, alcValid;
  uint8_t behavior, turn, dlc, blindLeft, blindRight, alcState;
  uint32_t visualRx, visualLast;
  uint8_t raw[8];
  portENTER_CRITICAL(&turnIntentMux);
  seen = seen249; selfTest = cksumSelfTest; turn = realTurn; dlc = realDlc;
  behavior = visualBehaviorType; visualRx = visualDebugRxCount; visualLast = visualDebugLastMs;
  memcpy(raw, realRaw249, sizeof(raw));
  portEXIT_CRITICAL(&turnIntentMux);
  portENTER_CRITICAL(&stateMux);
  dasValid = dasAutopilotStateValid;
  blindLeft = dasBlindSpotRearLeft; blindRight = dasBlindSpotRearRight;
  alcState = dasAutoLaneChangeState; alcValid = dasAutoLaneChangeStateValid;
  portEXIT_CRITICAL(&stateMux);
  const uint32_t visualAge = visualLast == 0 ? 999999UL : (uint32_t)(now - visualLast);
  String s;
  s.reserve(400);
  JsonWriterArduino jw(s);
  jw.boolean("dasStateValid", dasValid);
  jw.u32("blindSpotLeft", blindLeft);
  jw.u32("blindSpotRight", blindRight);
  jw.u32("behaviorType", behavior);
  jw.u32("visualDebugRx", visualRx);
  jw.boolean("visualFresh", visualLast != 0 && visualAge <= VISUAL_DEBUG_FRESH_MS);
  jw.u32("visualAgeMs", visualAge);
  jw.u32("alcState", alcState);
  jw.boolean("alcValid", alcValid);
  jw.boolean("seen249", seen);
  jw.u32("realTurn", turn);
  jw.boolean("cksumSelfTest", selfTest);
  jw.string("realRaw", canFrameHexArduino(raw, dlc));
  jw.finish();
  return s;
}
static void httpTurnStats() { server.send(200, "application/json", turnStatsToJson()); }

static constexpr uint32_t CAN_TRAFFIC_UI_FRESH_MS = 1500;

struct CanTrafficUiSnapshot {
  bool mcpSeen;
  bool twaiSeen;
  bool mcpOnline;
  bool twaiOnline;
  uint32_t mcpAgeMs;
  uint32_t twaiAgeMs;
};

static CanTrafficUiSnapshot canTrafficUiSnapshot() {
  const uint32_t now = (uint32_t)millis();
  const uint32_t lastA = lastCanAFrameMs;
  const uint32_t lastB = lastCanBFrameMs;
  CanTrafficUiSnapshot t = {};
  t.mcpSeen = lastA != 0;
  t.twaiSeen = lastB != 0;
  t.mcpAgeMs = t.mcpSeen ? (uint32_t)(now - lastA) : 0;
  t.twaiAgeMs = t.twaiSeen ? (uint32_t)(now - lastB) : 0;
  t.mcpOnline = t.mcpSeen && t.mcpAgeMs <= CAN_TRAFFIC_UI_FRESH_MS;
  t.twaiOnline = t.twaiSeen && t.twaiAgeMs <= CAN_TRAFFIC_UI_FRESH_MS;
  return t;
}

static String canTrafficStatsToJson() {
  const CanTrafficUiSnapshot t = canTrafficUiSnapshot();
  uint32_t overflowCount, overflowLastMs;
  uint8_t overflowLastFlags;
  mcpRxOverflowSnapshot(overflowCount, overflowLastMs, overflowLastFlags);
  String s;
  s.reserve(384);
  JsonWriterArduino jw(s);
  jw.boolean("mcpTrafficSeen", t.mcpSeen);
  jw.boolean("mcpTrafficOnline", t.mcpOnline);
  jw.u32("mcpTrafficAgeMs", t.mcpAgeMs);
  jw.boolean("twaiTrafficSeen", t.twaiSeen);
  jw.boolean("twaiTrafficOnline", t.twaiOnline);
  jw.u32("twaiTrafficAgeMs", t.twaiAgeMs);
  jw.u32("trafficFreshMs", CAN_TRAFFIC_UI_FRESH_MS);
  jw.u32("mcpRxOverflowCount", overflowCount);
  jw.u32("mcpRxOverflowLastAgeMs", overflowLastMs ? millis() - overflowLastMs : 999999UL);
  jw.u32("mcpRxOverflowLastFlags", overflowLastFlags);
  jw.finish();
  return s;
}

static String systemStatsToJson() {
  String s;
  s.reserve(5200);
  JsonWriterArduino jw(s);
  const uint32_t freeHeap = ESP.getFreeHeap();
  const uint32_t minFreeHeap = ESP.getMinFreeHeap();
  const uint32_t largestHeapBlock = ESP.getMaxAllocHeap();
  const uint32_t stackCanA = canTaskMcpHandle ? (uint32_t)uxTaskGetStackHighWaterMark(canTaskMcpHandle) : 0;
  const uint32_t stackCanB = canTaskTwaiHandle ? (uint32_t)uxTaskGetStackHighWaterMark(canTaskTwaiHandle) : 0;
  const uint32_t stackCanSup = canSupervisorHandle ? (uint32_t)uxTaskGetStackHighWaterMark(canSupervisorHandle) : 0;
  const uint32_t stackWeb = webTaskHandle ? (uint32_t)uxTaskGetStackHighWaterMark(webTaskHandle) : 0;
  twai_status_info_t twaiNow = {};
  const bool twaiStatusOk = (twai_get_status_info(&twaiNow) == ESP_OK);
  CanTwaiRecoverySnapshot busOffSnap = {};
  uint32_t twaiBusOffCount, twaiStoppedCount, twaiLocalRecoveryStartCount;
  uint32_t twaiRecoveryStartFailCount, twaiRestartOkCount, twaiRestartFailCount;
  uint32_t twaiLastEventMs, lastRxGapMs, maxRxGapMs;
  uint8_t twaiLastEventReason, lastHardDiagReason;
  uint8_t taskHeartbeatLastCause;
  uint32_t taskHeartbeatLastAgeAms, taskHeartbeatLastAgeBms;
  uint32_t taskHeartbeatTimeoutCountA, taskHeartbeatTimeoutCountB, taskHeartbeatTimeoutCountBoth;
  CanTaskTimeoutSnapshotPure taskSnapshotA = {};
  CanTaskTimeoutSnapshotPure taskSnapshotB = {};
  portENTER_CRITICAL(&canRecoveryMux);
  busOffSnap = canTwaiLastBusOffSnapshot;
  twaiBusOffCount = canTwaiBusOffCount;
  twaiStoppedCount = canTwaiStoppedCount;
  twaiLocalRecoveryStartCount = canTwaiLocalRecoveryStartCount;
  twaiRecoveryStartFailCount = canTwaiRecoveryStartFailCount;
  twaiRestartOkCount = canTwaiRestartOkCount;
  twaiRestartFailCount = canTwaiRestartFailCount;
  twaiLastEventReason = canTwaiLastEventReason;
  twaiLastEventMs = canTwaiLastEventMs;
  lastHardDiagReason = canLastHardDiagReason;
  lastRxGapMs = canBLastRxGapMs;
  maxRxGapMs = canBMaxRxGapMs;
  taskHeartbeatLastCause = canTaskHeartbeatLastCause;
  taskHeartbeatLastAgeAms = canTaskHeartbeatLastAgeAms;
  taskHeartbeatLastAgeBms = canTaskHeartbeatLastAgeBms;
  taskHeartbeatTimeoutCountA = canTaskHeartbeatTimeoutCountA;
  taskHeartbeatTimeoutCountB = canTaskHeartbeatTimeoutCountB;
  taskHeartbeatTimeoutCountBoth = canTaskHeartbeatTimeoutCountBoth;
  taskSnapshotA = canTaskHeartbeatLastSnapshotA;
  taskSnapshotB = canTaskHeartbeatLastSnapshotB;
  portEXIT_CRITICAL(&canRecoveryMux);
  const uint32_t statsNow = (uint32_t)millis();
  const bool canARecordCurrent =
      canBusOffPersistenceBoot[0] == CAN_BUS_OFF_BOOT_CURRENT;
  const bool canBRecordCurrent =
      canBusOffPersistenceBoot[1] == CAN_BUS_OFF_BOOT_CURRENT;
  jw.string("fwVersion", FW_VERSION);
  jw.u32("freeHeap", freeHeap);
  jw.u32("minFreeHeap", minFreeHeap);
  jw.u32("largestHeapBlock", largestHeapBlock);
  jw.u32("stackCanA", stackCanA);
  jw.u32("stackCanB", stackCanB);
  jw.u32("stackCanSup", stackCanSup);
  jw.u32("stackWeb", stackWeb);
  jw.u32("uptimeS", (uint32_t)((millis() - bootTime) / 1000));
  jw.boolean("mcpReady", mcpReady);
  jw.u32("mcpState", (uint32_t)(mcpState));
  jw.boolean("twaiReady", twaiReady);
  const CanTrafficUiSnapshot traffic = canTrafficUiSnapshot();
  jw.boolean("mcpTrafficSeen", traffic.mcpSeen);
  jw.boolean("mcpTrafficOnline", traffic.mcpOnline);
  jw.u32("mcpTrafficAgeMs", (uint32_t)(traffic.mcpAgeMs));
  jw.boolean("twaiTrafficSeen", traffic.twaiSeen);
  jw.boolean("twaiTrafficOnline", traffic.twaiOnline);
  jw.u32("twaiTrafficAgeMs", (uint32_t)(traffic.twaiAgeMs));
  jw.u32("trafficFreshMs", (uint32_t)(CAN_TRAFFIC_UI_FRESH_MS));
  uint32_t mcpOverflowCount, mcpOverflowLastMs;
  uint8_t mcpOverflowLastFlags;
  mcpRxOverflowSnapshot(mcpOverflowCount, mcpOverflowLastMs, mcpOverflowLastFlags);
  jw.u32("mcpRxOverflowCount", (uint32_t)(mcpOverflowCount));
  jw.u32("mcpRxOverflowLastAgeMs", (uint32_t)((mcpOverflowLastMs ? millis() - mcpOverflowLastMs : 999999UL)));
  jw.u32("mcpRxOverflowLastFlags", (uint32_t)(mcpOverflowLastFlags));
  jw.u32("canARxFramesProcessed", (uint32_t)canARxDiagnostics.framesProcessed);
  jw.u32("canARxMaxFramesPerLoop", (uint32_t)canARxDiagnostics.maxFramesPerLoop);
  jw.u32("canARxBudgetExhaustedLoops", (uint32_t)canARxDiagnostics.budgetExhaustedLoops);
  jw.u32("mcpRx0OverflowObservations", (uint32_t)canARxDiagnostics.rx0OverflowObservations);
  jw.u32("mcpRx1OverflowObservations", (uint32_t)canARxDiagnostics.rx1OverflowObservations);
  jw.u32("mcpRxFramesAtLastOverflow", (uint32_t)canARxDiagnostics.framesAtLastOverflow);
  jw.u32("mcpRxBudgetHitsAtLastOverflow", (uint32_t)canARxDiagnostics.budgetExhaustedAtLastOverflow);
  CanABusOffSnapshot canASnap = {};
  uint8_t canATraceFrozenCountLocal = 0;
  uint32_t canATraceFrozenMsLocal = 0, canATraceBusOffOrdinalLocal = 0;
  portENTER_CRITICAL(&canATxTraceMux);
  canASnap = canALastBusOffSnapshot;
  canATraceFrozenCountLocal = canATxTraceFrozenCount;
  canATraceFrozenMsLocal = canATxTraceFrozenMs;
  canATraceBusOffOrdinalLocal = canATxTraceFrozenBusOffOrdinal;
  portEXIT_CRITICAL(&canATxTraceMux);
  jw.u32("mcpErrorFlags", (uint32_t)(mcpLastErrorFlags));
  jw.u32("mcpErrorFlagsAgeMs", (uint32_t)((mcpLastErrorFlagsMs ? statsNow - mcpLastErrorFlagsMs : 999999UL)));
  jw.u32("mcpTxFailConsecutive", (uint32_t)(mcpTxFailConsecutive));
  jw.u32("mcpTxOk", (uint32_t)(mcpTxOk));
  jw.u32("mcpTxFail", (uint32_t)(mcpTxFail));
  jw.u32("mcpLastRecoverAgeMs", (uint32_t)((lastMcpRecoverMs ? statsNow - lastMcpRecoverMs : 999999UL)));
  jw.u32("mcpBusOffCount", (uint32_t)(canAMcpBusOffCount));
  jw.boolean("mcpBusOffSnapshotValid", canASnap.valid);
  jw.u32("mcpBusOffSnapshotAgeMs", (uint32_t)((canASnap.valid && canARecordCurrent ? statsNow - canASnap.capturedMs : 999999UL)));
  jw.u32("mcpBusOffSnapshotEflg", (uint32_t)(canASnap.eflg));
  jw.u32("mcpBusOffSnapshotTxFailSeq", (uint32_t)(canASnap.txFailConsecutive));
  jw.u32("mcpBusOffSnapshotRxAgeMs", (uint32_t)(canASnap.rxAgeMs));
  jw.u32("mcpBusOffSnapshotRxOverflow", (uint32_t)(canASnap.rxOverflowCount));
  jw.u32("mcpBusOffSnapshotTxOk", (uint32_t)(canASnap.txOk));
  jw.u32("mcpBusOffSnapshotTxFail", (uint32_t)(canASnap.txFail));
  jw.u32("canATxTraceCount", (uint32_t)(canATraceFrozenCountLocal));
  jw.u32("canATxTraceAgeMs", (uint32_t)((canATraceFrozenMsLocal && canARecordCurrent ? statsNow - canATraceFrozenMsLocal : 999999UL)));
  jw.u32("canATxTraceBusOffOrdinal", (uint32_t)(canATraceBusOffOrdinalLocal));
  jw.beginObject("canABusOffRecord");
  jw.string("busOffRecordBoot", canBusOffRecordBootName(CAN_BUS_OFF_BUS_A_PURE));
  jw.u32("busOffEventUptimeMs", canATraceFrozenMsLocal);
  jw.string("busOffPersistState", canBusOffPersistStateName(CAN_BUS_OFF_BUS_A_PURE));
  jw.string("busOffPersistError", canBusOffPersistErrorName(CAN_BUS_OFF_BUS_A_PURE));
  jw.endObject();
  jw.u32("rtcBootCount", (uint32_t)(rtcBootCount));
  jw.u32("runtimeStatsResetCount", (uint32_t)(runtimeStatsResetCount));
  jw.u32("runtimeStatsLastResetMs", (uint32_t)(runtimeStatsLastResetMs));
  jw.u32("canHardReinit", (uint32_t)(canHardReinitCount));
  jw.u32("canHardReinitFail", (uint32_t)(canHardReinitFailCount));
  jw.i32("canLastHardReason", (int32_t)(canLastHardReinitReason));
  jw.i32("canLastHardDiagReason", (int32_t)(lastHardDiagReason));
  jw.string("canLastHardDiagReasonName", canRecoveryDiagnosticReasonName(lastHardDiagReason));
  jw.u32("canTaskHeartbeatLastCause", (uint32_t)taskHeartbeatLastCause);
  jw.string("canTaskHeartbeatLastCauseName", canTaskHeartbeatTimeoutCauseName(taskHeartbeatLastCause));
  jw.u32("canTaskHeartbeatLastAgeAms", (uint32_t)taskHeartbeatLastAgeAms);
  jw.u32("canTaskHeartbeatLastAgeBms", (uint32_t)taskHeartbeatLastAgeBms);
  jw.u32("canTaskHeartbeatTimeoutCountA", (uint32_t)taskHeartbeatTimeoutCountA);
  jw.u32("canTaskHeartbeatTimeoutCountB", (uint32_t)taskHeartbeatTimeoutCountB);
  jw.u32("canTaskHeartbeatTimeoutCountBoth", (uint32_t)taskHeartbeatTimeoutCountBoth);
  jw.string("canTaskSnapshotAStateName", taskHeartbeatLastCause
      ? canTaskStateName(taskSnapshotA.taskState) : "NONE");
  jw.string("canTaskSnapshotAStageName", canTaskStageNamePure(taskSnapshotA.stage));
  jw.u32("canTaskSnapshotAStageAgeMs", (uint32_t)taskSnapshotA.stageAgeMs);
  jw.u32("canTaskSnapshotAHeartbeatCount", (uint32_t)taskSnapshotA.heartbeatCount);
  jw.u32("canTaskSnapshotAMaxHeartbeatGapMs", (uint32_t)taskSnapshotA.maxHeartbeatGapMs);
  jw.u32("canTaskSnapshotALoopCount", (uint32_t)taskSnapshotA.loopCount);
  jw.u32("canTaskSnapshotALastLoopUs", (uint32_t)taskSnapshotA.lastLoopDurationUs);
  jw.u32("canTaskSnapshotAMaxLoopUs", (uint32_t)taskSnapshotA.maxLoopDurationUs);
  jw.u32("canTaskSnapshotAStackHighWater", (uint32_t)taskSnapshotA.stackHighWater);
  jw.string("canTaskSnapshotBStateName", taskHeartbeatLastCause
      ? canTaskStateName(taskSnapshotB.taskState) : "NONE");
  jw.string("canTaskSnapshotBStageName", canTaskStageNamePure(taskSnapshotB.stage));
  jw.u32("canTaskSnapshotBStageAgeMs", (uint32_t)taskSnapshotB.stageAgeMs);
  jw.u32("canTaskSnapshotBHeartbeatCount", (uint32_t)taskSnapshotB.heartbeatCount);
  jw.u32("canTaskSnapshotBMaxHeartbeatGapMs", (uint32_t)taskSnapshotB.maxHeartbeatGapMs);
  jw.u32("canTaskSnapshotBLoopCount", (uint32_t)taskSnapshotB.loopCount);
  jw.u32("canTaskSnapshotBLastLoopUs", (uint32_t)taskSnapshotB.lastLoopDurationUs);
  jw.u32("canTaskSnapshotBMaxLoopUs", (uint32_t)taskSnapshotB.maxLoopDurationUs);
  jw.u32("canTaskSnapshotBStackHighWater", (uint32_t)taskSnapshotB.stackHighWater);
  jw.boolean("canRecoverySleeping", recoverySleeping);
  jw.i32("twaiState", twaiStatusOk ? (int32_t)twaiNow.state : -1);
  jw.string("twaiStateName", twaiStatusOk ? twaiStateName(twaiNow.state) : "UNAVAILABLE");
  jw.u32("twaiBusOffCount", (uint32_t)(twaiBusOffCount));
  jw.u32("twaiStoppedCount", (uint32_t)(twaiStoppedCount));
  jw.u32("twaiLocalRecoveryStartCount", (uint32_t)(twaiLocalRecoveryStartCount));
  jw.u32("twaiRecoveryStartFailCount", (uint32_t)(twaiRecoveryStartFailCount));
  jw.u32("twaiRestartOkCount", (uint32_t)(twaiRestartOkCount));
  jw.u32("twaiRestartFailCount", (uint32_t)(twaiRestartFailCount));
  jw.i32("twaiLastEventReason", (int32_t)(twaiLastEventReason));
  jw.string("twaiLastEventReasonName", canRecoveryDiagnosticReasonName(twaiLastEventReason));
  jw.u32("twaiLastEventAgeMs", (uint32_t)((twaiLastEventMs ? statsNow - twaiLastEventMs : 999999UL)));
  jw.u32("canBLastRxGapMs", (uint32_t)(lastRxGapMs));
  jw.u32("canBMaxRxGapMs", (uint32_t)(maxRxGapMs));
  jw.u32("twaiTxErrorCounter", (uint32_t)((twaiStatusOk ? twaiNow.tx_error_counter : 0)));
  jw.u32("twaiRxErrorCounter", (uint32_t)((twaiStatusOk ? twaiNow.rx_error_counter : 0)));
  jw.u32("twaiTxFailedCount", (uint32_t)((twaiStatusOk ? twaiNow.tx_failed_count : 0)));
  jw.u32("twaiRxMissedCount", (uint32_t)((twaiStatusOk ? twaiNow.rx_missed_count : 0)));
  jw.u32("twaiRxOverrunCount", (uint32_t)((twaiStatusOk ? twaiNow.rx_overrun_count : 0)));
  jw.u32("twaiArbLostCount", (uint32_t)((twaiStatusOk ? twaiNow.arb_lost_count : 0)));
  jw.u32("twaiBusErrorCount", (uint32_t)((twaiStatusOk ? twaiNow.bus_error_count : 0)));
  jw.boolean("twaiBusOffSnapshotValid", busOffSnap.valid);
  jw.u32("twaiBusOffSnapshotAgeMs", (uint32_t)((busOffSnap.valid && canBRecordCurrent ? statsNow - busOffSnap.capturedMs : 999999UL)));
  jw.u32("twaiBusOffSnapshotRxGapMs", (uint32_t)(busOffSnap.rxGapMs));
  jw.u32("twaiBusOffSnapshotTxQueue", (uint32_t)(busOffSnap.msgsToTx));
  jw.u32("twaiBusOffSnapshotRxQueue", (uint32_t)(busOffSnap.msgsToRx));
  jw.u32("twaiBusOffSnapshotTxErr", (uint32_t)(busOffSnap.txErrorCounter));
  jw.u32("twaiBusOffSnapshotRxErr", (uint32_t)(busOffSnap.rxErrorCounter));
  jw.u32("twaiBusOffSnapshotTxFailed", (uint32_t)(busOffSnap.txFailedCount));
  jw.u32("twaiBusOffSnapshotRxMissed", (uint32_t)(busOffSnap.rxMissedCount));
  jw.u32("twaiBusOffSnapshotRxOverrun", (uint32_t)(busOffSnap.rxOverrunCount));
  jw.u32("twaiBusOffSnapshotArbLost", (uint32_t)(busOffSnap.arbLostCount));
  jw.u32("twaiBusOffSnapshotBusError", (uint32_t)(busOffSnap.busErrorCount));
  jw.u32("twaiBusOffSnapshotAlertSeenMask", busOffSnap.alertSeenMask);
  jw.u32("twaiBusOffSnapshotAlertBatchMask", busOffSnap.alertBatchMask);
  jw.u32("twaiBusOffSnapshotTxFailedAlertAgeMs",
         (busOffSnap.alertSeenMask & TWAI_ALERT_TX_FAILED)
             ? busOffSnap.txFailedAlertAgeMs : 999999UL);
  jw.u32("twaiBusOffSnapshotErrPassAlertAgeMs",
         (busOffSnap.alertSeenMask & TWAI_ALERT_ERR_PASS)
             ? busOffSnap.errPassAlertAgeMs : 999999UL);
  jw.u32("twaiBusOffSnapshotBusErrorAlertAgeMs",
         (busOffSnap.alertSeenMask & TWAI_ALERT_BUS_ERROR)
             ? busOffSnap.busErrorAlertAgeMs : 999999UL);
  uint8_t txTraceFrozenCount = 0;
  uint32_t txTraceFrozenMs = 0, txTraceBusOffOrdinal = 0;
  portENTER_CRITICAL(&canBTxTraceMux);
  txTraceFrozenCount = canBTxTraceFrozenCount;
  txTraceFrozenMs = canBTxTraceFrozenMs;
  txTraceBusOffOrdinal = canBTxTraceFrozenBusOffOrdinal;
  portEXIT_CRITICAL(&canBTxTraceMux);
  jw.u32("canBTxTraceCount", (uint32_t)(txTraceFrozenCount));
  jw.u32("canBTxTraceAgeMs", (uint32_t)((txTraceFrozenMs && canBRecordCurrent ? statsNow - txTraceFrozenMs : 999999UL)));
  jw.u32("canBTxTraceBusOffOrdinal", (uint32_t)(txTraceBusOffOrdinal));
  jw.beginObject("canBBusOffRecord");
  jw.string("busOffRecordBoot", canBusOffRecordBootName(CAN_BUS_OFF_BUS_B_PURE));
  jw.u32("busOffEventUptimeMs", txTraceFrozenMs);
  jw.string("busOffPersistState", canBusOffPersistStateName(CAN_BUS_OFF_BUS_B_PURE));
  jw.string("busOffPersistError", canBusOffPersistErrorName(CAN_BUS_OFF_BUS_B_PURE));
  jw.endObject();
  jw.u32("twaiTxQueueNow", (uint32_t)(twaiTxQueueNow));
  jw.u32("twaiTxQueueMax", (uint32_t)(twaiTxQueueMax));
  jw.u32("twaiRxQueueNow", (uint32_t)(twaiRxQueueNow));
  jw.u32("twaiRxQueueMax", (uint32_t)(twaiRxQueueMax));
  jw.u32("twaiNonSummonShed", (uint32_t)(twaiNonSummonShed));
  jw.boolean("otaInProgress", otaInProgress);
  jw.boolean("otaSuccess", otaSuccess);
  jw.boolean("otaError", otaError);
  jw.string("otaErrMsg", otaErrMsg);
  jw.string("otaStage", otaStage);
  jw.u32("otaUpdateError", otaUpdateError);
  jw.u32("otaAttempt", otaAttempt);
  jw.u32("otaBytes", otaBytes);
  jw.u32("otaTotal", otaTotal);
  jw.finish();
  return s;
}

// ─── Boot timing capture export ─────────────────────────────

static const char* bootCaptureHardReasonName(uint8_t reason) {
  switch (reason) {
    case CAN_SUP_HARD_ACQUIRE: return "ACQUIRE";
    case CAN_SUP_HARD_STALE:   return "STALE";
    case CAN_SUP_HARD_MANUAL:  return "MANUAL";
    default:                   return "UNKNOWN";
  }
}

static void bootCaptureAppendEvent(String &out, const char *event, uint32_t t, const String &detail = String()) {
  out += event;
  out += ",";
  if (t == BOOT_CAPTURE_UNSET) out += "-1";
  else out += String((unsigned long)t);
  out += ",\"";
  out += detail;
  out += "\"\n";
}

static String bootCaptureToCsv() {
  uint32_t canInitDone, canTasks, wifiReady, firstA, firstB;
  uint32_t first370, first370Torque, first399, first24A, first249;
  uint16_t first370Raw, first370TorqueRaw;
  uint8_t hardCount;
  uint32_t hardDropped;
  BootHardReinitEvent hard[BOOT_CAPTURE_HARD_MAX];

  portENTER_CRITICAL(&bootCaptureMux);
  canInitDone = bootCapCanInitDoneMs;
  canTasks = bootCapCanTasksStartedMs;
  wifiReady = bootCapWifiReadyMs;
  firstA = bootCapFirstCanAMs;
  firstB = bootCapFirstCanBMs;
  first370 = bootCapFirst370Ms;
  first370Torque = bootCapFirst370TorqueMs;
  first399 = bootCapFirst399Ms;
  first24A = bootCapFirstParty24AMs;
  first249 = bootCapFirstVh249Ms;
  first370Raw = bootCapFirst370Raw;
  first370TorqueRaw = bootCapFirst370TorqueRaw;
  hardCount = bootCapHardCount;
  hardDropped = bootCapHardDropped;
  for (uint8_t i = 0; i < hardCount && i < BOOT_CAPTURE_HARD_MAX; i++) hard[i] = bootCapHard[i];
  portEXIT_CRITICAL(&bootCaptureMux);

  String out;
  out.reserve(2200);
  out = "event,time_ms,detail\n";
  bootCaptureAppendEvent(out, "BOOT_SETUP_START", 0, String(FW_VERSION));
  bootCaptureAppendEvent(out, "CAN_INIT_DONE", canInitDone);
  bootCaptureAppendEvent(out, "CAN_RX_TASKS_STARTED", canTasks);
  bootCaptureAppendEvent(out, "WIFI_AP_READY", wifiReady);
  bootCaptureAppendEvent(out, "FIRST_CAN_A_ANY", firstA, "Party/MCP2515");
  bootCaptureAppendEvent(out, "FIRST_CAN_B_ANY", firstB, "VH/TWAI");

  String d370;
  if (first370Raw != 0xFFFF) {
    const int16_t centiNm = (int16_t)first370Raw - 2050;
    d370 = "raw=" + String((unsigned)first370Raw) + ";torque_nm=" + centiString((int32_t)centiNm);
  } else d370 = "not_seen";
  bootCaptureAppendEvent(out, "FIRST_PARTY_0x370", first370, d370);

  String dTorque;
  if (first370TorqueRaw != 0xFFFF) {
    const int16_t centiNm = (int16_t)first370TorqueRaw - 2050;
    dTorque = "abs_torque_ge_0.10Nm;raw=" + String((unsigned)first370TorqueRaw) + ";torque_nm=" + centiString((int32_t)centiNm);
  } else dTorque = "not_seen";
  bootCaptureAppendEvent(out, "FIRST_0x370_ABS_TORQUE_GE_0.10NM", first370Torque, dTorque);

  bootCaptureAppendEvent(out, "FIRST_PARTY_0x399", first399, "DAS/AP state");
  bootCaptureAppendEvent(out, "FIRST_PARTY_0x24A_DLC8", first24A, "DAS visual debug / turn intent");
  bootCaptureAppendEvent(out, "FIRST_VH_0x249_DLC4", first249, "SCCM stalk status");

  for (uint8_t i = 0; i < hardCount && i < BOOT_CAPTURE_HARD_MAX; i++) {
    String startName = "HARD_REINIT_" + String((unsigned)(i + 1)) + "_START";
    String endName = "HARD_REINIT_" + String((unsigned)(i + 1)) + "_END";
    String detail = "reason=" + String(bootCaptureHardReasonName(hard[i].reason));
    bootCaptureAppendEvent(out, startName.c_str(), hard[i].startMs, detail);
    String endDetail = detail + ";success=" + String(hard[i].success == 1 ? "1" : hard[i].success == 0 ? "0" : "in_progress");
    bootCaptureAppendEvent(out, endName.c_str(), hard[i].endMs, endDetail);
  }

  bootCaptureAppendEvent(out, "EXPORT", bootCaptureNowMs(),
    "hard_reinit_events=" + String((unsigned)hardCount) +
    ";hard_reinit_dropped=" + String((unsigned long)hardDropped) +
    ";mcp_rx_count=" + String((unsigned long)__atomic_load_n(&canARxCount, __ATOMIC_RELAXED)) +
    ";vh_rx_count=" + String((unsigned long)__atomic_load_n(&canBRxCount, __ATOMIC_RELAXED)));
  return out;
}

static void httpBootCaptureCsv() {
  server.sendHeader("Content-Disposition", "attachment; filename=T2CAN_boot_capture.csv");
  server.send(200, "text/csv", bootCaptureToCsv());
}

static const char *canTxTraceSourceName(uint8_t source) {
  (void)source;  // No surviving feature tags its TX; classify by CAN id.
  return nullptr;
}

static void canTxTraceRawHex(const uint8_t *data, uint8_t dlc,
                             char *out, size_t outLen) {
  formatHexBytesPure(data, dlc < 8u ? dlc : 8u, out, outLen);
}

static const char *canATxTraceSourceName(uint8_t source, uint16_t id) {
  const char *tagged = canTxTraceSourceName(source);
  if (tagged) return tagged;
  if (id == (uint16_t)(nagCfg.targetId & 0x7FFU)) return "NAG";
  switch (id) {
    case 0x3C2: return "NAG_SCROLL";
    default: return "OTHER";
  }
}

static const char *canATxGateReasonName(uint8_t reason) {
  return reason == MCP_TX_OK ? "OK" : nagTxBlockReasonName(reason);
}

static void httpCanATxTraceCsv() {
  CanATxTraceEntry entries[CAN_A_TX_TRACE_CAPACITY] = {};
  uint8_t count = 0;
  uint32_t frozenMs = 0;
  uint32_t busOffOrdinal = 0;
  CanABusOffSnapshot snap = {};
  portENTER_CRITICAL(&canATxTraceMux);
  count = canATxTraceFrozenCount;
  frozenMs = canATxTraceFrozenMs;
  busOffOrdinal = canATxTraceFrozenBusOffOrdinal;
  snap = canALastBusOffSnapshot;
  if (count > CAN_A_TX_TRACE_CAPACITY) count = CAN_A_TX_TRACE_CAPACITY;
  memcpy(entries, canATxTraceFrozen, sizeof(CanATxTraceEntry) * count);
  portEXIT_CRITICAL(&canATxTraceMux);

  server.sendHeader("Content-Disposition", "attachment; filename=T2CAN_CANA_TX_TRACE.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  char line[384];
  snprintf(line, sizeof(line),
           "#record_boot,%s\n#persist_state,%s\n#persist_error,%s\n#bus_off_ordinal,%lu\n#event_uptime_ms,%lu\n#entry_count,%u\n#snapshot_eflg,0x%02X\n#snapshot_tx_fail_seq,%u\n#snapshot_rx_age_ms,%lu\n",
           canBusOffRecordBootName(CAN_BUS_OFF_BUS_A_PURE),
           canBusOffPersistStateName(CAN_BUS_OFF_BUS_A_PURE),
           canBusOffPersistErrorName(CAN_BUS_OFF_BUS_A_PURE),
           (unsigned long)busOffOrdinal, (unsigned long)frozenMs, (unsigned)count,
           (unsigned)snap.eflg, (unsigned)snap.txFailConsecutive, (unsigned long)snap.rxAgeMs);
  server.sendContent(line);
  server.sendContent("seq,relative_ms,uptime_ms,id,source,dlc,mcp_result,result_name,gate_reason,raw\n");
  for (uint8_t i = 0; i < count; i++) {
    const CanATxTraceEntry &e = entries[i];
    char raw[32] = {};
    canTxTraceRawHex(e.data, e.dlc, raw, sizeof(raw));
    const int32_t rel = frozenMs ? (int32_t)(e.capturedMs - frozenMs) : 0;
    const char *resultName = e.result == (int32_t)MCP2515::ERROR_OK ? "OK" : "ERROR";
    snprintf(line, sizeof(line), "%lu,%ld,%lu,0x%03X,%s,%u,%ld,%s,%s,%s\n",
             (unsigned long)e.seq, (long)rel, (unsigned long)e.capturedMs,
             (unsigned)e.id, canATxTraceSourceName(e.source, e.id), (unsigned)e.dlc,
             (long)e.result, resultName, canATxGateReasonName(e.reason), raw);
    server.sendContent(line);
  }
  server.sendContent("");
}

static const char *canBTxTraceSourceName(uint8_t source, uint16_t id) {
  const char *tagged = canTxTraceSourceName(source);
  if (tagged) return tagged;
  switch (id) {
    case 0x3FD: return "DMS_VISION_DISPLAY";
    case 0x238: case 0x7FF: return "COUNTRY_OVERRIDE";
    default: return "OTHER";
  }
}

static void httpCanBTxTraceCsv() {
  CanBTxTraceEntry entries[CAN_B_TX_TRACE_CAPACITY] = {};
  uint8_t count = 0;
  uint32_t frozenMs = 0;
  uint32_t busOffOrdinal = 0;
  portENTER_CRITICAL(&canBTxTraceMux);
  count = canBTxTraceFrozenCount;
  frozenMs = canBTxTraceFrozenMs;
  busOffOrdinal = canBTxTraceFrozenBusOffOrdinal;
  if (count > CAN_B_TX_TRACE_CAPACITY) count = CAN_B_TX_TRACE_CAPACITY;
  memcpy(entries, canBTxTraceFrozen, sizeof(CanBTxTraceEntry) * count);
  portEXIT_CRITICAL(&canBTxTraceMux);

  server.sendHeader("Content-Disposition", "attachment; filename=T2CAN_CANB_TX_TRACE.csv");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  char line[320];
  snprintf(line, sizeof(line), "#record_boot,%s\n#persist_state,%s\n#persist_error,%s\n#bus_off_ordinal,%lu\n#event_uptime_ms,%lu\n#entry_count,%u\n",
           canBusOffRecordBootName(CAN_BUS_OFF_BUS_B_PURE),
           canBusOffPersistStateName(CAN_BUS_OFF_BUS_B_PURE),
           canBusOffPersistErrorName(CAN_BUS_OFF_BUS_B_PURE),
           (unsigned long)busOffOrdinal, (unsigned long)frozenMs, (unsigned)count);
  server.sendContent(line);
  server.sendContent("seq,relative_ms,uptime_ms,id,source,dlc,result,result_name,raw\n");
  for (uint8_t i = 0; i < count; i++) {
    const CanBTxTraceEntry &e = entries[i];
    char raw[32] = {};
    canTxTraceRawHex(e.data, e.dlc, raw, sizeof(raw));
    const int32_t rel = frozenMs ? (int32_t)(e.capturedMs - frozenMs) : 0;
    snprintf(line, sizeof(line), "%lu,%ld,%lu,0x%03X,%s,%u,%ld,%s,%s\n",
             (unsigned long)e.seq, (long)rel, (unsigned long)e.capturedMs,
             (unsigned)e.id, canBTxTraceSourceName(e.source, e.id), (unsigned)e.dlc,
             (long)e.result, esp_err_to_name((esp_err_t)e.result), raw);
    server.sendContent(line);
  }
  server.sendContent("");
}


// ─── Wi-Fi access-point configuration ────────────────────────
static String wifiApActiveSsid;
static String wifiApActivePassword;

static void wifiApBuildDefaultSsid(String &ssid) {
  uint8_t mac[6] = {0};
  WiFi.softAPmacAddress(mac);
  char buf[24];
  snprintf(buf, sizeof(buf), "T2CAN-%02X%02X", mac[4], mac[5]);
  ssid = buf;
}

static bool wifiApTextHasControl(const String &v) {
  for (size_t i = 0; i < v.length(); i++) {
    const uint8_t c = (uint8_t)v[i];
    if (c < 0x20 || c == 0x7F) return true;
  }
  return false;
}

static bool wifiApConfigValid(const String &ssid, const String &password, String *error = nullptr) {
  if (ssid.length() < 1 || ssid.length() > 32) {
    if (error) *error = "SSID must be 1-32 bytes";
    return false;
  }
  if (password.length() < 8 || password.length() > 63) {
    if (error) *error = "password must be 8-63 bytes";
    return false;
  }
  if (wifiApTextHasControl(ssid) || wifiApTextHasControl(password)) {
    if (error) *error = "SSID/password contain control characters";
    return false;
  }
  return true;
}

static void wifiApLoadConfig(String &ssid, String &password) {
  wifiApBuildDefaultSsid(ssid);
  password = "12345678";
  Preferences p;
  if (p.begin("wifiap", true)) {
    const String storedSsid = p.getString("ssid", "");
    const String storedPass = p.getString("pass", "");
    p.end();
    String ignored;
    if (wifiApConfigValid(storedSsid, storedPass, &ignored)) {
      ssid = storedSsid;
      password = storedPass;
    }
  }
}

static bool wifiApPersistConfig(const String &ssid, const String &password) {
  Preferences p;
  if (!p.begin("wifiap", false)) return false;
  const size_t a = p.putString("ssid", ssid);
  const size_t b = p.putString("pass", password);
  p.end();
  return a > 0 && b > 0;
}

static bool wifiApStartOnce(const String &ssid, const String &password) {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    if (WiFi.softAP(ssid.c_str(), password.c_str())) {
      wifiApActiveSsid = ssid;
      wifiApActivePassword = password;
      return true;
    }
    T2CAN_SERIAL_PRINTF("WiFi: AP start failed for SSID=%s attempt=%u/3\n",
                  ssid.c_str(), (unsigned)(attempt + 1));
    vTaskDelay(pdMS_TO_TICKS(500));
  }
  return false;
}

static bool wifiApActivate(const String &requestedSsid, const String &requestedPassword, bool allowFallback) {
  WiFi.softAPdisconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  delay(100);
  if (wifiApStartOnce(requestedSsid, requestedPassword)) return true;
  if (!allowFallback) return false;

  String fallbackSsid;
  wifiApBuildDefaultSsid(fallbackSsid);
  const String fallbackPassword = "12345678";
  T2CAN_SERIAL_PRINTLN("WiFi: custom AP failed; restoring fail-safe default AP");
  if (!wifiApStartOnce(fallbackSsid, fallbackPassword)) return false;
  wifiApPersistConfig(fallbackSsid, fallbackPassword);
  return true;
}

static String wifiApJsonEscape(const String &in) {
  return escapedTextArduino(in.c_str(), in.length(), JsonTextPolicy::Wifi);
}

static String wifiApStatusJson() {
  String ssid = wifiApActiveSsid;
  String password = wifiApActivePassword;
  if (!ssid.length() || !password.length()) wifiApLoadConfig(ssid, password);
  String j;
  j.reserve(ssid.length() + 120);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.string("ssid", wifiApJsonEscape(ssid));
  jw.boolean("passwordIsDefault", password == "12345678");
  jw.string("ip", WiFi.softAPIP().toString());
  // Stations currently associated with the dashboard AP, with DHCP lease IPs.
  wifi_sta_list_t staList = {};
  esp_netif_pair_mac_ip_t pairs[ESP_WIFI_MAX_CONN_NUM] = {};
  int staCount = 0;
  if (esp_wifi_ap_get_sta_list(&staList) == ESP_OK) {
    staCount = staList.num < ESP_WIFI_MAX_CONN_NUM ? staList.num : ESP_WIFI_MAX_CONN_NUM;
    for (int i = 0; i < staCount; ++i) memcpy(pairs[i].mac, staList.sta[i].mac, 6);
    esp_netif_t *apNetif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (!apNetif || staCount == 0 ||
        esp_netif_dhcps_get_clients_by_mac(apNetif, staCount, pairs) != ESP_OK) {
      for (int i = 0; i < staCount; ++i) pairs[i].ip.addr = 0;
    }
  }
  jw.beginArray("clients");
  for (int i = 0; i < staCount; ++i) {
    if (i) j += ',';
    char mac[18], ip[16] = "";
    const uint8_t *m = staList.sta[i].mac;
    snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    if (pairs[i].ip.addr) snprintf(ip, sizeof(ip), IPSTR, IP2STR(&pairs[i].ip));
    JsonWriterArduino cw(j);
    cw.string("mac", mac);
    cw.string("ip", ip);
    cw.i32("rssi", staList.sta[i].rssi);
    cw.finish();
  }
  jw.endArray();
  jw.finish();
  return j;
}

static void httpWifiStatus() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", wifiApStatusJson());
}

static void httpWifiApply() {
  if (!server.hasArg("ssid")) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"missing ssid\"}");
    return;
  }
  String ssid = server.arg("ssid");
  String password = server.hasArg("password") ? server.arg("password") : String();
  // A blank password field means preserve the currently configured password.
  // The saved password is never returned by /api/wifi/status.
  if (password.length() == 0) {
    password = wifiApActivePassword;
    if (!password.length()) {
      String currentSsid;
      wifiApLoadConfig(currentSsid, password);
    }
  }
  String err;
  if (!wifiApConfigValid(ssid, password, &err)) {
    server.send(400, "application/json",
                String("{\"ok\":false,\"error\":\"") + wifiApJsonEscape(err) + "\"}");
    return;
  }
  if (!wifiApPersistConfig(ssid, password)) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"NVS write failed\"}");
    return;
  }
  const bool changed = (ssid != wifiApActiveSsid) || (password != wifiApActivePassword);
  String resp = String("{\"ok\":true,\"reconnecting\":") + (changed ? "true" : "false") +
                ",\"ssid\":\"" + wifiApJsonEscape(ssid) + "\"}";
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", resp);
  if (!changed) return;

  // Only the SoftAP is recycled. CAN and the MCU remain running.
  delay(450);  // allow the HTTP response to leave before the client is dropped
  const bool ok = wifiApActivate(ssid, password, true);
  T2CAN_SERIAL_PRINTF("WiFi: AP config apply %s · SSID=%s IP=%s\n",
                ok ? "OK" : "FAILED", wifiApActiveSsid.c_str(), WiFi.softAPIP().toString().c_str());
}

// ─── OTA update ─────────────────────────────────────────────

// Diagnostics remain available after the multipart parser abandons a request.
// A new START clears the prior attempt; querying status never changes it.
static void otaRecordFailure(const char *stage, const char *message, uint8_t error) {
    if (otaError) return; // Preserve the first failure when ABORT follows it.
    otaError = true;
    otaSuccess = false;
    otaStage = stage;
    otaUpdateError = error;
    strncpy(otaErrMsg, message, sizeof(otaErrMsg) - 1);
    otaErrMsg[sizeof(otaErrMsg) - 1] = '\0';
}

static String otaStatusJson() {
    String resp;
    JsonWriterArduino jw(resp);
    jw.boolean("ok", otaSuccess && !otaError);
    jw.boolean("inProgress", otaInProgress);
    jw.string("error", otaErrMsg);
    jw.string("stage", otaStage);
    jw.u32("updateError", otaUpdateError);
    jw.u32("attempt", otaAttempt);
    jw.u32("receivedBytes", otaBytes);
    jw.u32("totalBytes", otaTotal);
    jw.finish();
    return resp;
}

static void httpOtaStatus() {
    server.send(200, "application/json", otaStatusJson());
}

static void httpOtaUpload() {
    HTTPUpload &up = server.upload();

    if (up.status == UPLOAD_FILE_START) {
        // WebServer resets this client to 5 s before parsing. Set the payload
        // read's idle timeout here, without changing other HTTP requests.
        server.client().setTimeout(30000);
        ++otaAttempt;
        otaUploadEnded = false;
        otaInProgress = true;
        otaSuccess    = false;
        otaError      = false;
        otaBytes      = 0;
        otaTotal      = 0;
        otaStage      = "begin";
        otaUpdateError = 0;
        otaErrMsg[0]  = '\0';
        T2CAN_SERIAL_PRINTF("[OTA] Start: %s\n", up.filename.c_str());

        if (!prepareCanForMaintenance()) {
            otaRecordFailure("maintenance", "CAN stop not confirmed; OTA refused. Reboot required.", 0);
            return;
        }
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
            otaRecordFailure("begin", Update.getError() ? Update.errorString() : "Update begin failed without an error code", Update.getError());
            T2CAN_SERIAL_PRINTF("[OTA] begin() failed: %s\n", otaErrMsg);
        }
    } else if (up.status == UPLOAD_FILE_WRITE) {
        otaBytes += up.currentSize; // Received payload, including failed writes.
        if (!otaError) {
            otaStage = "write";
            if (Update.write(up.buf, up.currentSize) != up.currentSize) {
                otaRecordFailure("write", Update.errorString(), Update.getError());
                Update.abort();
                T2CAN_SERIAL_PRINTF("[OTA] write() failed: %s\n", otaErrMsg);
            }
        }
    } else if (up.status == UPLOAD_FILE_END) {
        otaUploadEnded = true;
        if (!otaError && Update.end(true)) {
            otaSuccess = true;
            otaStage   = "complete";
            otaTotal   = otaBytes;
            T2CAN_SERIAL_PRINTF("[OTA] Success: %u bytes\n", up.totalSize);
        } else if (!otaError) {
            otaRecordFailure("end", Update.errorString(), Update.getError());
            Update.abort();
            T2CAN_SERIAL_PRINTF("[OTA] end() failed: %s\n", otaErrMsg);
        }
        otaInProgress = false;
    } else if (up.status == UPLOAD_FILE_ABORTED) {
        // totalSize counts dispatched chunks; currentSize may contain a final
        // undispatched partial chunk. Never count the same WRITE twice.
        const uint32_t received = up.totalSize + (otaUploadEnded ? 0 : up.currentSize);
        if (received > otaBytes) otaBytes = received;
        const uint8_t priorError = Update.getError();
        Update.abort();
        if (!otaError) {
            otaRecordFailure("abort", "Upload interrupted (connection closed or receive timeout)",
                             priorError ? priorError : Update.getError());
        }
        otaInProgress = false;
        T2CAN_SERIAL_PRINTLN("[OTA] Aborted");
    }
}

static void httpOtaFinish() {
    bool ok = otaSuccess && !otaError;
    server.sendHeader("Connection", "close");
    server.send(200, "application/json", otaStatusJson());
    if (ok) {
        delay(700);
        restartT2CanSafely();
    }
}

static uint8_t researchCaptureParseSlot(const String &raw) {
  String s = raw;
  s.trim();
  s.toUpperCase();
  if (s == "A" || s == "0") return RESEARCH_CAPTURE_LABEL_A;
  if (s == "B" || s == "1") return RESEARCH_CAPTURE_LABEL_B;
  if (s == "C" || s == "2") return RESEARCH_CAPTURE_LABEL_C;
  if (s == "D" || s == "3") return RESEARCH_CAPTURE_LABEL_D;
  return RESEARCH_CAPTURE_LABEL_NONE;
}

static String researchCaptureJsonEscape(const char *in) {
  return escapedTextArduino(in, in ? strlen(in) : 0, JsonTextPolicy::Research);
}

static const char *researchCapturePhysicalBusName(uint8_t bus) {
  return bus == RESEARCH_CAPTURE_BUS_PARTY ? "CAN A" :
         bus == RESEARCH_CAPTURE_BUS_VH ? "CAN B" : "UNKNOWN";
}

static const char *researchCaptureProfileBusName(uint8_t bus) {
  return bus == RESEARCH_CAPTURE_BUS_PARTY ? activeProfileCanAName() :
         bus == RESEARCH_CAPTURE_BUS_VH ? activeProfileCanBName() : "UNKNOWN";
}

static String researchCaptureStatsToJson() {
  const uint32_t now = (uint32_t)millis();
  uint8_t state, mode, currentSlot, lastSlot, preValid, nextPost, lastPre, lastPost, postCount;
  uint16_t segment, completed, knownIds, triggerRows;
  uint32_t count, start, requests, ignored, dropped, preWindowMs, postWindowMs, extendedPreIntervalMs;
  uint32_t rawPreStartIndex, rawPreFrameCount, rawArchiveCount, rawTriggerMs, rawPostDeadlineMs, rawEvicted, rawPreCoverageMs;
  uint32_t autoQualifiedTransitions, autoTriggerCount, autoRejectLane, autoRejectWarmup, autoRejectBusy, autoMergedEvents;
  uint32_t autoOpenCount, autoBlockedCount, autoLastTriggerMs;
  uint8_t autoLastEvent, autoLastFrom, autoLastTo;
  bool rawTriggered;
  bool exporting;
  bool psram;
  char labels[RESEARCH_CAPTURE_LABEL_SLOTS][RESEARCH_CAPTURE_LABEL_BYTES] = {};
  char currentLabel[RESEARCH_CAPTURE_LABEL_BYTES] = {};
  char lastLabel[RESEARCH_CAPTURE_LABEL_BYTES] = {};
  ResearchCaptureLatest lane239 = {};
  ResearchCaptureLatest alc399 = {};

  portENTER_CRITICAL(&researchCaptureMux);
  state = researchCaptureState;
  mode = researchCaptureMode;
  count = researchCaptureCount;
  segment = researchCaptureSegment;
  completed = researchCaptureCompletedSegments;
  knownIds = researchCaptureKnownIds;
  currentSlot = researchCaptureCurrentLabelSlot;
  lastSlot = researchCaptureLastLabelSlot;
  preValid = (uint8_t)(researchCapturePreValidCount + researchCapturePreExtValidCount);
  preWindowMs = researchCapturePreWindowMs;
  postWindowMs = researchCapturePostWindowMs;
  extendedPreIntervalMs = researchCaptureExtendedIntervalMs(preWindowMs);
  postCount = researchCapturePostCountForWindow(postWindowMs);
  nextPost = researchCaptureNextPostIndex;
  lastPre = researchCaptureLastPreSnapshotsCopied;
  lastPost = researchCaptureLastPostSnapshotsCopied;
  triggerRows = researchCaptureLastTriggerRows;
  start = researchCaptureStartMs;
  requests = researchCaptureRequests;
  ignored = researchCaptureIgnored;
  dropped = researchCaptureDropped;
  rawPreStartIndex = researchCaptureRawPreStartIndex;
  rawPreFrameCount = researchCaptureRawPreFrameCount;
  rawArchiveCount = researchCaptureRawArchiveCount;
  rawTriggerMs = researchCaptureRawTriggerMs;
  rawPostDeadlineMs = researchCaptureRawPostDeadlineMs;
  rawEvicted = researchCaptureRawEvicted;
  rawPreCoverageMs = researchCaptureRawPreCoverageMsLocked(now);
  rawTriggered = researchCaptureRawTriggered;
  exporting = researchCaptureExporting;
  autoQualifiedTransitions = researchCaptureAutoQualifiedTransitions;
  autoTriggerCount = researchCaptureAutoTriggerCount;
  autoRejectLane = researchCaptureAutoRejectLane;
  autoRejectWarmup = researchCaptureAutoRejectWarmup;
  autoRejectBusy = researchCaptureAutoRejectBusy;
  autoMergedEvents = researchCaptureAutoMergedEvents;
  autoOpenCount = researchCaptureAutoOpenCount;
  autoBlockedCount = researchCaptureAutoBlockedCount;
  autoLastTriggerMs = researchCaptureAutoLastTriggerMs;
  autoLastEvent = researchCaptureAutoLastEvent;
  autoLastFrom = researchCaptureAutoLastFrom;
  autoLastTo = researchCaptureAutoLastTo;
  psram = researchCaptureUsingPsram;
  memcpy(labels, researchCaptureLabels, sizeof(labels));
  if (researchCaptureLatest) {
    lane239 = researchCaptureLatest[researchCaptureStateIndex(RESEARCH_CAPTURE_BUS_PARTY, 0x239)];
    alc399 = researchCaptureLatest[researchCaptureStateIndex(RESEARCH_CAPTURE_BUS_PARTY, 0x399)];
  }
  if (segment > 0 && segment <= RESEARCH_CAPTURE_MAX_SEGMENTS) {
    const ResearchCaptureSegmentMeta &meta = researchCaptureSegments[segment - 1];
    strncpy(lastLabel, meta.label, sizeof(lastLabel) - 1);
    if (state == RESEARCH_CAPTURE_CAPTURING) strncpy(currentLabel, meta.label, sizeof(currentLabel) - 1);
  }
  portEXIT_CRITICAL(&researchCaptureMux);

  const bool laneValid = lane239.valid && lane239.dlc >= 7;
  const bool alcValid = alc399.valid && alc399.dlc >= 7;
  const DasLane239Decoded laneDecoded = dasLane239DecodePure(lane239.data, lane239.dlc);
  const uint8_t alcRaw = alcValid ? das399ReadAlcPure(alc399.data, alc399.dlc) : 0xFF;
  const uint8_t leftLaneExists = laneDecoded.valid ? (laneDecoded.leftLaneExists ? 1 : 0) : 0xFF;
  const uint8_t rightLaneExists = laneDecoded.valid ? (laneDecoded.rightLaneExists ? 1 : 0) : 0xFF;
  const uint8_t leftLineUsage = laneDecoded.valid ? laneDecoded.leftLineUsage : 0xFF;
  const uint8_t rightLineUsage = laneDecoded.valid ? laneDecoded.rightLineUsage : 0xFF;
  const uint8_t leftFork = laneDecoded.valid ? laneDecoded.leftFork : 0xFF;
  const uint8_t rightFork = laneDecoded.valid ? laneDecoded.rightFork : 0xFF;
  const uint32_t laneAge = lane239.valid ? (uint32_t)(now - lane239.lastSeenMs) : 999999UL;
  const uint32_t alcAge = alc399.valid ? (uint32_t)(now - alc399.lastSeenMs) : 999999UL;

  // Reference decode for legacy/public Tesla DAS_lanes geometry.
  const int32_t virtualLaneWidthX10000 = laneValid ? (20000 + 3125 * (int32_t)((lane239.data[0] >> 4) & 0x0FU)) : 0;
  const uint16_t laneViewRange = laneValid ? (uint16_t)lane239.data[1] : 0U;
  const int32_t virtualLaneC0X10000 = laneValid ? (-35000 + 350 * (int32_t)lane239.data[2]) : 0;
  const int32_t virtualLaneC1X100000 = laneValid ? (-20000 + 160 * (int32_t)lane239.data[3]) : 0;
  const int32_t virtualLaneC2X1000000 = laneValid ? (-2500 + 20 * (int32_t)lane239.data[4]) : 0;
  const bool rawMode = researchCaptureModeIsRaw(mode);
  const uint32_t rawRequiredPreMs = mode == RESEARCH_CAPTURE_MODE_RAW_AUTO_ALC
      ? RESEARCH_CAPTURE_RAW_AUTO_PRE_MS : researchCaptureRawManualPreMsForMode(mode);
  const uint32_t rawPostMs = researchCaptureRawPostMsForMode(mode);
  const bool rawPreReady = rawPreCoverageMs >= rawRequiredPreMs;
  const bool rawManualPreReady = rawPreCoverageMs >= researchCaptureRawManualPreMsForMode(mode);

  uint32_t remaining = 0;
  if (state == RESEARCH_CAPTURE_CAPTURING) {
    if (rawMode && rawPostDeadlineMs != 0) {
      remaining = (int32_t)(rawPostDeadlineMs - now) > 0 ? (uint32_t)(rawPostDeadlineMs - now) : 0U;
    } else if (!rawMode && start != 0) {
      const uint32_t elapsed = (uint32_t)(now - start);
      const uint32_t postEnd = postCount ? RESEARCH_CAPTURE_POST_TARGETS[postCount - 1U] : 0U;
      remaining = elapsed >= postEnd ? 0 : (postEnd - elapsed);
    }
  }
  const uint32_t rawRingUsagePermille = RESEARCH_CAPTURE_RAW_PRE_CAPACITY
      ? ((uint32_t)rawPreFrameCount * 1000u + RESEARCH_CAPTURE_RAW_PRE_CAPACITY / 2u) / RESEARCH_CAPTURE_RAW_PRE_CAPACITY : 0u;
  const uint32_t rawArchiveUsagePermille = RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY
      ? ((uint32_t)rawArchiveCount * 1000u + RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY / 2u) / RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY : 0u;
  size_t allocatedMainBytes, allocatedAuxBytes, allocatedCommonBytes;
  portENTER_CRITICAL(&researchCaptureMux);
  allocatedMainBytes = researchCaptureAllocatedMainBytes;
  allocatedAuxBytes = researchCaptureAllocatedAuxBytes;
  allocatedCommonBytes = (researchCaptureLatest ? RESEARCH_CAPTURE_LATEST_BYTES : 0U)
                       + (researchCaptureKnownIndices ? RESEARCH_CAPTURE_KNOWN_BYTES : 0U);
  portEXIT_CRITICAL(&researchCaptureMux);
  const size_t memoryBytes = allocatedMainBytes + allocatedAuxBytes + allocatedCommonBytes;
  const size_t psramTotalBytes = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
  const size_t psramFreeBytes = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  const uint32_t effectiveCapacity = rawMode ? RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY : RESEARCH_CAPTURE_CAPACITY;
  const uint8_t effectiveMaxSegments = rawMode ? RESEARCH_CAPTURE_RAW_MAX_SEGMENTS : RESEARCH_CAPTURE_MAX_SEGMENTS;
  const char *fullReason = "NONE";
  if (state == RESEARCH_CAPTURE_FULL) {
    if (rawMode && rawArchiveCount >= RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY) fullReason = "ARCHIVE";
    else if (segment >= effectiveMaxSegments) fullReason = "SEGMENTS";
    else fullReason = rawMode ? "ARCHIVE" : "SAMPLES";
  }

  // Fixed keys, scalar values and built-in descriptions fit in 3072 bytes.
  // User labels may double in size when escaped; reserve them separately.
  size_t jsonCapacity = 3072u + 2u * (strlen(currentLabel) + strlen(lastLabel));
  for (uint8_t i = 0; i < RESEARCH_CAPTURE_LABEL_SLOTS; ++i)
    jsonCapacity += 2u * strlen(labels[i]);
  String j; j.reserve(jsonCapacity);
  j = "{\"diagnosticOnly\":true,\"captureGeneratesTx\":false,\"recordsExisting3f8Tx\":true,\"recordsExisting399Tx\":true";
  JsonWriterArduino jw(j, true);
  jw.string("state", researchCaptureStateName(state));
  jw.string("fullReason", fullReason);
  jw.boolean("exporting", exporting);
  jw.string("captureMode", researchCaptureModeName(mode));
  jw.string("canAName", activeProfileCanAName());
  jw.string("canBName", activeProfileCanBName());
  jw.boolean("rawAutoAlcSupported", false);
  jw.boolean("capturing", state == RESEARCH_CAPTURE_CAPTURING);
  jw.u32("segment", (uint32_t)(segment));
  jw.u32("completedSegments", (uint32_t)(completed));
  jw.string("currentSlot", researchCaptureLabelSlotName(currentSlot));
  jw.string("lastSlot", researchCaptureLabelSlotName(lastSlot));
  jw.string("currentLabel", researchCaptureJsonEscape(currentLabel));
  jw.string("lastLabel", researchCaptureJsonEscape(lastLabel));
  jw.beginObject("labels");
  for (uint8_t i = 0; i < RESEARCH_CAPTURE_LABEL_SLOTS; i++) {
    jw.string(researchCaptureLabelSlotName(i), researchCaptureJsonEscape(labels[i]));
  }
  jw.endObject();
  jw.u32("samples", (uint32_t)(count));
  jw.u32("capacity", (uint32_t)(effectiveCapacity));
  jw.u32("maxSegments", (uint32_t)(effectiveMaxSegments));
  jw.u32("knownIds", (uint32_t)(knownIds));
  jw.u32("preSnapshotsReady", (uint32_t)(preValid));
  jw.u32("preSnapshotSlots", (uint32_t)(RESEARCH_CAPTURE_PRE_SLOT_COUNT));
  jw.u32("lastPreSnapshotsCopied", (uint32_t)(lastPre));
  jw.u32("lastTriggerRows", (uint32_t)(triggerRows));
  jw.u32("lastPostSnapshotsCopied", (uint32_t)(lastPost));
  jw.u32("nextPostIndex", (uint32_t)(nextPost));
  jw.u32("remainingMs", (uint32_t)(remaining));
  jw.u32("preMs", preWindowMs); // backward-compatible alias
  jw.u32("postMs", postWindowMs); // backward-compatible alias
  jw.u32("preWindowMs", (uint32_t)(preWindowMs));
  jw.u32("postWindowMs", (uint32_t)(postWindowMs));
  jw.u32("preDenseIntervalMs", (uint32_t)(RESEARCH_CAPTURE_PRE_DENSE_INTERVAL_MS));
  jw.u32("preExtendedIntervalMs", (uint32_t)(extendedPreIntervalMs));
  jw.u32("postSnapshotCount", (uint32_t)(postCount));
  jw.u32("requests", (uint32_t)(requests));
  jw.u32("ignored", (uint32_t)(ignored));
  jw.u32("dropped", (uint32_t)(dropped));
  jw.boolean("rawTriggered", rawTriggered);
  jw.u32("rawTriggerMs", (uint32_t)(rawTriggerMs));
  jw.u32("rawRingStartIndex", (uint32_t)(rawPreStartIndex));
  jw.u32("rawRingFrames", (uint32_t)(rawPreFrameCount));
  jw.u32("rawRingCapacity", (uint32_t)(RESEARCH_CAPTURE_RAW_PRE_CAPACITY));
  jw.fixed("rawRingUsagePct", (int32_t)rawRingUsagePermille, 1u);
  jw.u32("rawArchiveFrames", (uint32_t)(rawArchiveCount));
  jw.u32("rawArchiveCapacity", (uint32_t)(RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY));
  jw.fixed("rawArchiveUsagePct", (int32_t)rawArchiveUsagePermille, 1u);
  jw.u32("rawEvicted", (uint32_t)(rawEvicted));
  jw.u32("rawPreCoverageMs", (uint32_t)(rawPreCoverageMs));
  jw.boolean("rawPreReady", rawPreReady);
  jw.boolean("rawManualPreReady", rawManualPreReady);
  jw.u32("autoQualifiedTransitions", (uint32_t)(autoQualifiedTransitions));
  jw.u32("autoTriggerCount", (uint32_t)(autoTriggerCount));
  jw.u32("autoRejectLane", (uint32_t)(autoRejectLane));
  jw.u32("autoRejectWarmup", (uint32_t)(autoRejectWarmup));
  jw.u32("autoRejectBusy", (uint32_t)(autoRejectBusy));
  jw.u32("autoMergedEvents", (uint32_t)(autoMergedEvents));
  jw.u32("autoOpenCount", (uint32_t)(autoOpenCount));
  jw.u32("autoBlockedCount", (uint32_t)(autoBlockedCount));
  jw.u32("autoLastTriggerAgeMs", (uint32_t)((autoLastTriggerMs ? now - autoLastTriggerMs : 999999UL)));
  jw.string("autoLastEvent", researchCaptureAutoEventName(autoLastEvent));
  jw.u32("autoLastFrom", (uint32_t)(autoLastFrom));
  jw.u32("autoLastTo", (uint32_t)(autoLastTo));
  jw.string("autoLastFromName", autoLastFrom == 0xFF ? "NONE" : alcStateName(autoLastFrom));
  jw.string("autoLastToName", autoLastTo == 0xFF ? "NONE" : alcStateName(autoLastTo));
  jw.u32("rawPreMs", (uint32_t)(rawRequiredPreMs));
  jw.u32("rawPostMs", (uint32_t)(rawPostMs));
  jw.boolean("usingPsram", psram);
  jw.u32("memoryBytes", (uint32_t)(memoryBytes));
  jw.u32("psramTotalBytes", (uint32_t)(psramTotalBytes));
  jw.u32("psramFreeBytes", (uint32_t)(psramFreeBytes));
  jw.string("snapshotPlan", rawMode
      ? (mode == RESEARCH_CAPTURE_MODE_ULC_CONFIRM
          ? "ULC CONFIRM targeted RX · PRE 3s + trigger + POST 7s · 6 IDs · CAN A + CAN B"
          : mode == RESEARCH_CAPTURE_MODE_RAW_AUTO_ALC
            ? "RAW AUTO LEFT OPEN 6/8 ↔ BLOCKED other state · PRE 2s + POST 2s · manual C/D PRE 5s + POST 2s"
            : "RAW RX ring PRE 5s + trigger + POST 2s · auto re-arm")
      : "rolling snapshot PRE + trigger + selected POST");
  jw.boolean("alcValid", alcValid);
  jw.u32("alcRaw", (uint32_t)(alcRaw));
  jw.string("alcName", alcValid ? alcStateName(alcRaw) : "NO DATA");
  jw.u32("alcAgeMs", (uint32_t)(alcAge));
  jw.boolean("lane239Valid", laneValid);
  jw.u32("lane239AgeMs", (uint32_t)(laneAge));
  jw.u32("leftLaneExists", (uint32_t)(leftLaneExists));
  jw.u32("rightLaneExists", (uint32_t)(rightLaneExists));
  jw.u32("leftLineUsageRaw", (uint32_t)(leftLineUsage));
  jw.u32("rightLineUsageRaw", (uint32_t)(rightLineUsage));
  jw.u32("leftForkRaw", (uint32_t)(leftFork));
  jw.u32("rightForkRaw", (uint32_t)(rightFork));
  jw.fixed("virtualLaneWidth", virtualLaneWidthX10000, 4u);
  jw.u32("laneViewRange", (uint32_t)(laneViewRange));
  jw.fixed("virtualLaneC0", virtualLaneC0X10000, 4u);
  jw.fixed("virtualLaneC1", virtualLaneC1X100000, 5u);
  jw.fixed("virtualLaneC2", virtualLaneC2X1000000, 6u);
  jw.finish();
  return j;
}

static void httpResearchCaptureStats() {
  server.send(200, "application/json", researchCaptureStatsToJson());
}

static void httpResearchCaptureStart() {
  if (!httpRequireLab()) return;
  const uint8_t slot = server.hasArg("slot") ? researchCaptureParseSlot(server.arg("slot")) : RESEARCH_CAPTURE_LABEL_NONE;
  if (slot >= RESEARCH_CAPTURE_LABEL_SLOTS) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"slot must be A, B, C or D\"}");
    return;
  }
  const bool ok = researchCaptureRequest(slot);
  server.send(ok ? 202 : 409, "application/json", researchCaptureStatsToJson());
}

static void httpResearchCaptureLabels() {
  if (!httpRequireLab()) return;
  if (!server.hasArg("slot") || !server.hasArg("label")) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"slot and label are required\"}");
    return;
  }
  const uint8_t slot = researchCaptureParseSlot(server.arg("slot"));
  const String label = server.arg("label");
  if (slot >= RESEARCH_CAPTURE_LABEL_SLOTS || !researchCaptureSetLabel(slot, label)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"label must be 1-63 UTF-8 bytes\"}");
    return;
  }
  server.send(200, "application/json", researchCaptureStatsToJson());
}


static void httpResearchCaptureConfig() {
  if (!httpRequireLab()) return;
  if (!server.hasArg("preMs") || !server.hasArg("postMs")) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"preMs and postMs are required\"}");
    return;
  }
  const uint32_t preMs = (uint32_t)server.arg("preMs").toInt();
  const uint32_t postMs = (uint32_t)server.arg("postMs").toInt();
  if (!researchCapturePreWindowSupported(preMs) || !researchCapturePostWindowSupported(postMs)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"PRE must be 2000/5000/10000/15000 ms and POST 2000/5000/10000 ms\"}");
    return;
  }
  if (!researchCaptureSetConfig(preMs, postMs)) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"capture busy or NVS write failed\"}");
    return;
  }
  server.send(200, "application/json", researchCaptureStatsToJson());
}

static void httpResearchCaptureMode() {
  if (!httpRequireLab()) return;
  if (!server.hasArg("mode")) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"mode is required\"}");
    return;
  }
  String raw = server.arg("mode");
  raw.trim(); raw.toUpperCase();
  uint8_t mode = 0xFF;
  if (raw == "SNAPSHOT" || raw == "0") mode = RESEARCH_CAPTURE_MODE_SNAPSHOT;
  else if (raw == "RAW_TRANSITION" || raw == "RAW" || raw == "1") mode = RESEARCH_CAPTURE_MODE_RAW_TRANSITION;
  if (mode == 0xFF) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"mode must be SNAPSHOT or RAW_TRANSITION\"}");
    return;
  }
  if (!researchCaptureSetMode(mode)) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"capture busy or NVS write failed\"}");
    return;
  }
  server.send(200, "application/json", researchCaptureStatsToJson());
}

static void httpResearchCaptureReset() {
  if (!httpRequireLab()) return;
  portENTER_CRITICAL(&researchCaptureMux);
  const bool exporting = researchCaptureExporting;
  portEXIT_CRITICAL(&researchCaptureMux);
  if (exporting) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"CSV export active\"}");
    return;
  }
  researchCaptureReset();
  server.send(200, "application/json", researchCaptureStatsToJson());
}

static void researchCaptureCsvHex(const uint8_t *data, uint8_t dlc, char *out, size_t outLen) {
  // Preserve the existing CSV formatter's conservative small-buffer limit.
  const size_t fitting = outLen > 4u ? (outLen - 4u) / 3u + 1u : 0u;
  size_t count = dlc > 8u ? 8u : dlc;
  if (count > fitting) count = fitting;
  formatHexBytesPure(data, count, out, outLen);
}

static void researchCaptureCsvQuote(const char *in, char *out, size_t outLen) {
  if (!out || outLen < 3) return;
  size_t pos = 0;
  out[pos++] = '"';
  for (const char *p = in ? in : ""; *p && pos + 3 < outLen; ++p) {
    if (*p == '"') out[pos++] = '"';
    out[pos++] = *p;
  }
  out[pos++] = '"';
  out[pos] = '\0';
}

static constexpr size_t RESEARCH_CAPTURE_CSV_CHUNK_BYTES = 8192;

static inline void researchCaptureCsvFlush(String &chunk) {
  if (!chunk.length()) return;
  server.sendContent(chunk.c_str(), chunk.length());
  chunk.remove(0);
}

static inline void researchCaptureCsvAppend(String &chunk, const char *line) {
  if (!line || !line[0]) return;
  const size_t len = strlen(line);
  if (chunk.length() && chunk.length() + len > RESEARCH_CAPTURE_CSV_CHUNK_BYTES) {
    researchCaptureCsvFlush(chunk);
  }
  if (len >= RESEARCH_CAPTURE_CSV_CHUNK_BYTES) {
    server.sendContent(line, len);
    return;
  }
  chunk.concat(line, len);
}

static inline void researchCaptureCsvEndExport() {
  portENTER_CRITICAL(&researchCaptureMux);
  researchCaptureExporting = false;
  portEXIT_CRITICAL(&researchCaptureMux);
}

static uint32_t researchCaptureCsvExportRows(uint8_t mode, uint32_t count, uint16_t rawCompleted,
                                             const ResearchCaptureEntry *entries,
                                             const ResearchCaptureRawEntry *archive) {
  if (researchCaptureModeIsRaw(mode)) {
    if (!archive || rawCompleted == 0) return 0;
    const uint16_t exportSegments = rawCompleted > RESEARCH_CAPTURE_RAW_MAX_SEGMENTS
        ? RESEARCH_CAPTURE_RAW_MAX_SEGMENTS : rawCompleted;
    uint32_t rows = 0;
    for (uint16_t seg = 1; seg <= exportSegments; seg++) {
      const ResearchCaptureSegmentMeta meta = researchCaptureSegments[seg - 1U];
      if (meta.rawFrameCount == 0) continue;
      const uint32_t end = meta.rawStartIndex + meta.rawFrameCount;
      if (end > RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY) continue;
      rows += meta.rawFrameCount;
    }
    return rows;
  }

  if (!entries) return 0;
  uint32_t rows = 0;
  for (uint32_t i = 0; i < count; i++) {
    const uint16_t segment = entries[i].segment;
    if (segment != 0 && segment <= RESEARCH_CAPTURE_MAX_SEGMENTS) rows++;
  }
  return rows;
}

static void httpResearchCaptureCsv() {
  uint8_t state, mode;
  uint32_t count;
  uint16_t rawCompleted;
  ResearchCaptureEntry *entries;
  ResearchCaptureRawEntry *archive;

  // Freeze only archive-mutating operations while exporting. RX observation and
  // the independent RAW PRE ring continue running; completed archive rows are
  // immutable until this flag is cleared.
  portENTER_CRITICAL(&researchCaptureMux);
  state = researchCaptureState;
  if (state == RESEARCH_CAPTURE_CAPTURING || researchCaptureExporting) {
    portEXIT_CRITICAL(&researchCaptureMux);
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"capture or CSV export still active\"}");
    return;
  }
  researchCaptureExporting = true;
  mode = researchCaptureMode;
  count = researchCaptureCount;
  rawCompleted = researchCaptureCompletedSegments;
  entries = researchCaptureEntries;
  archive = researchCaptureRawArchiveBase();
  portEXIT_CRITICAL(&researchCaptureMux);

  const uint32_t exportRows = researchCaptureCsvExportRows(mode, count, rawCompleted, entries, archive);
  server.sendHeader("X-T2CAN-CSV-Rows", String((unsigned long)exportRows));
  server.sendHeader("Content-Disposition", "attachment; filename=CAN_Research_Capture.csv");
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("segment_id,label_slot,label,phase,relative_ms,trigger_uptime_ms,snapshot_uptime_ms,frame_age_ms,physical_bus,bus_role,source,tx_ok,id,dlc,raw\n");

  String chunk;
  chunk.reserve(RESEARCH_CAPTURE_CSV_CHUNK_BYTES);
  char line[640];

  if (researchCaptureModeIsRaw(mode)) {
    if (rawCompleted == 0 || !archive) {
      server.sendContent("# RAW capture has no completed segment yet\n");
      server.sendContent("", 0);
      researchCaptureCsvEndExport();
      return;
    }

    const uint16_t exportSegments = rawCompleted > RESEARCH_CAPTURE_RAW_MAX_SEGMENTS
        ? RESEARCH_CAPTURE_RAW_MAX_SEGMENTS : rawCompleted;
    for (uint16_t seg = 1; seg <= exportSegments; seg++) {
      // Completed segment metadata and archive rows cannot be mutated while
      // researchCaptureExporting is true, so no per-row critical section is needed.
      const ResearchCaptureSegmentMeta meta = researchCaptureSegments[seg - 1U];
      if (meta.rawFrameCount == 0) continue;

      char quotedLabel[(RESEARCH_CAPTURE_LABEL_BYTES * 2) + 4];
      researchCaptureCsvQuote(meta.label, quotedLabel, sizeof(quotedLabel));
      const uint32_t end = meta.rawStartIndex + meta.rawFrameCount;
      if (end > RESEARCH_CAPTURE_RAW_ARCHIVE_CAPACITY) continue;

      snprintf(line, sizeof(line),
               "#segment_summary,segment_id=%u,label_slot=%s,label=%s,trigger_alc_from=%d,trigger_alc_to=%d,left_lane_exists=%d,left_line_usage=%d,right_lane_exists=%d,das_state=%d,road_class=%d,gps_road_match=%d,nav_route_active=%d,controlled_access=%d,left_off_ramp=%d,right_off_ramp=%d,road_age_ms=%ld\n",
               (unsigned)seg, researchCaptureLabelSlotName(meta.labelSlot), quotedLabel,
               meta.triggerAlcFrom == 0xFF ? -1 : (int)meta.triggerAlcFrom,
               meta.triggerAlcTo == 0xFF ? -1 : (int)meta.triggerAlcTo,
               meta.triggerLeftLaneExists == 0xFF ? -1 : (int)meta.triggerLeftLaneExists,
               meta.triggerLeftLineUsage == 0xFF ? -1 : (int)meta.triggerLeftLineUsage,
               meta.triggerRightLaneExists == 0xFF ? -1 : (int)meta.triggerRightLaneExists,
               meta.triggerDasState == 0xFF ? -1 : (int)meta.triggerDasState,
               meta.triggerRoadClass == 0xFF ? -1 : (int)meta.triggerRoadClass,
               meta.triggerGpsRoadMatch == 0xFF ? -1 : (int)meta.triggerGpsRoadMatch,
               meta.triggerNavRouteActive == 0xFF ? -1 : (int)meta.triggerNavRouteActive,
               meta.triggerControlledAccess == 0xFF ? -1 : (int)meta.triggerControlledAccess,
               meta.triggerLeftOffRamp == 0xFF ? -1 : (int)meta.triggerLeftOffRamp,
               meta.triggerRightOffRamp == 0xFF ? -1 : (int)meta.triggerRightOffRamp,
               meta.triggerRoadAgeMs == 0xFFFFFFFFUL ? -1L : (long)meta.triggerRoadAgeMs);
      researchCaptureCsvAppend(chunk, line);

      for (uint32_t i = 0; i < meta.rawFrameCount; i++) {
        const ResearchCaptureRawEntry e = archive[meta.rawStartIndex + i];
        const int32_t rel = (int32_t)(e.timestampMs - meta.triggerMs);
        const char *phase = rel < 0 ? "RAW_PRE" : (rel == 0 ? "RAW_TRIGGER_MS" : "RAW_POST");
        const char *physicalBus = researchCapturePhysicalBusName(e.bus);
        const char *busRole = researchCaptureProfileBusName(e.bus);
        const char *source = "RX";
        const int txOk = -1;
        char raw[32]; researchCaptureCsvHex(e.data, e.dlc, raw, sizeof(raw));
        snprintf(line, sizeof(line), "%u,%s,%s,%s,%ld,%lu,%lu,0,%s,%s,%s,%d,0x%03X,%u,\"%s\"\n",
                 (unsigned)seg, researchCaptureLabelSlotName(meta.labelSlot), quotedLabel, phase, (long)rel,
                 (unsigned long)meta.triggerMs, (unsigned long)e.timestampMs, physicalBus, busRole, source, txOk,
                 (unsigned)e.id, (unsigned)e.dlc, raw);
        researchCaptureCsvAppend(chunk, line);
        if ((i & 0x3FFU) == 0x3FFU) vTaskDelay(1);
      }
    }
    researchCaptureCsvFlush(chunk);
    server.sendContent("", 0);
    researchCaptureCsvEndExport();
    return;
  }

  // SNAPSHOT CSV path. Export guard keeps entries and segment metadata stable.
  if (!entries) {
    server.sendContent("# Snapshot capture buffer unavailable\n");
    server.sendContent("", 0);
    researchCaptureCsvEndExport();
    return;
  }
  uint16_t lastSummarySegment = 0;
  for (uint32_t i = 0; i < count; i++) {
    const ResearchCaptureEntry e = entries[i];
    if (e.segment == 0 || e.segment > RESEARCH_CAPTURE_MAX_SEGMENTS) continue;

    const ResearchCaptureSegmentMeta meta = researchCaptureSegments[e.segment - 1U];
    if (lastSummarySegment != e.segment) {
      lastSummarySegment = e.segment;
      char summaryLabel[(RESEARCH_CAPTURE_LABEL_BYTES * 2) + 4];
      researchCaptureCsvQuote(meta.label, summaryLabel, sizeof(summaryLabel));
      snprintf(line, sizeof(line),
               "#segment_summary,segment_id=%u,label_slot=%s,label=%s,trigger_alc_from=%d,trigger_alc_to=%d,left_lane_exists=%d,left_line_usage=%d,right_lane_exists=%d,das_state=%d,road_class=%d,gps_road_match=%d,nav_route_active=%d,controlled_access=%d,left_off_ramp=%d,right_off_ramp=%d,road_age_ms=%ld\n",
               (unsigned)e.segment, researchCaptureLabelSlotName(meta.labelSlot), summaryLabel,
               meta.triggerAlcFrom == 0xFF ? -1 : (int)meta.triggerAlcFrom,
               meta.triggerAlcTo == 0xFF ? -1 : (int)meta.triggerAlcTo,
               meta.triggerLeftLaneExists == 0xFF ? -1 : (int)meta.triggerLeftLaneExists,
               meta.triggerLeftLineUsage == 0xFF ? -1 : (int)meta.triggerLeftLineUsage,
               meta.triggerRightLaneExists == 0xFF ? -1 : (int)meta.triggerRightLaneExists,
               meta.triggerDasState == 0xFF ? -1 : (int)meta.triggerDasState,
               meta.triggerRoadClass == 0xFF ? -1 : (int)meta.triggerRoadClass,
               meta.triggerGpsRoadMatch == 0xFF ? -1 : (int)meta.triggerGpsRoadMatch,
               meta.triggerNavRouteActive == 0xFF ? -1 : (int)meta.triggerNavRouteActive,
               meta.triggerControlledAccess == 0xFF ? -1 : (int)meta.triggerControlledAccess,
               meta.triggerLeftOffRamp == 0xFF ? -1 : (int)meta.triggerLeftOffRamp,
               meta.triggerRightOffRamp == 0xFF ? -1 : (int)meta.triggerRightOffRamp,
               meta.triggerRoadAgeMs == 0xFFFFFFFFUL ? -1L : (long)meta.triggerRoadAgeMs);
      researchCaptureCsvAppend(chunk, line);
    }
    const char *phase = e.relativeMs < 0 ? "PRE_STATE" : (e.relativeMs == 0 ? "TRIGGER_STATE" : "POST_STATE");
    const char *physicalBus = researchCapturePhysicalBusName(e.bus);
    const char *busRole = researchCaptureProfileBusName(e.bus);
    const bool isTx = (e.flags & RESEARCH_CAPTURE_FLAG_TX) != 0;
    const int txOk = isTx ? ((e.flags & RESEARCH_CAPTURE_FLAG_TX_OK) != 0 ? 1 : 0) : -1;
    const int64_t snapMs = (int64_t)meta.triggerMs + (int64_t)e.relativeMs;
    char raw[32]; researchCaptureCsvHex(e.data, e.dlc, raw, sizeof(raw));
    char quotedLabel[(RESEARCH_CAPTURE_LABEL_BYTES * 2) + 4];
    researchCaptureCsvQuote(meta.label, quotedLabel, sizeof(quotedLabel));
    snprintf(line, sizeof(line), "%u,%s,%s,%s,%d,%lu,%lld,%u,%s,%s,%s,%d,0x%03X,%u,\"%s\"\n",
             (unsigned)e.segment, researchCaptureLabelSlotName(meta.labelSlot), quotedLabel, phase, (int)e.relativeMs,
             (unsigned long)meta.triggerMs, (long long)snapMs, (unsigned)e.frameAgeMs,
             physicalBus, busRole, isTx ? "T2CAN_TX" : "RX", txOk, (unsigned)e.id, (unsigned)e.dlc, raw);
    researchCaptureCsvAppend(chunk, line);
    if ((i & 0x3FFU) == 0x3FFU) vTaskDelay(1);
  }
  researchCaptureCsvFlush(chunk);
  server.sendContent("", 0);
  researchCaptureCsvEndExport();
}


// ─── Universal Driver Monitoring Capture · read-only CAN A/B research ──────
static uint8_t driverMonitorParseSlot(const String &rawIn) {
  String raw = rawIn;
  raw.trim(); raw.toUpperCase();
  if (raw.length() != 1) return DRIVER_MONITOR_LABEL_NONE;
  const char c = raw[0];
  return (c >= 'A' && c <= 'F') ? (uint8_t)(c - 'A') : DRIVER_MONITOR_LABEL_NONE;
}

static void httpDriverMonitorStats() {
  server.send(200, "application/json", driverMonitorCaptureStatsToJson());
}

static void httpDriverMonitorStart() {
  if (!httpRequireLab()) return;
  const uint8_t slot = server.hasArg("slot") ? driverMonitorParseSlot(server.arg("slot")) : DRIVER_MONITOR_LABEL_NONE;
  if (slot >= DRIVER_MONITOR_LABEL_COUNT) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"slot must be A-F\"}");
    return;
  }
  const bool ok = driverMonitorCaptureRequest(slot);
  server.send(ok ? 202 : 409, "application/json", driverMonitorCaptureStatsToJson());
}

static void httpDriverMonitorReset() {
  if (!httpRequireLab()) return;
  driverMonitorCaptureReset();
  server.send(200, "application/json", driverMonitorCaptureStatsToJson());
}

static void httpDriverMonitorCsv() {
  if (!httpRequireLab()) return;

  uint16_t count = 0;
  if (!driverMonitorCaptureBeginExport(&count)) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"capture or CSV export still active\"}");
    return;
  }

  server.sendHeader("X-T2CAN-CSV-Rows", String((unsigned)count));
  server.sendHeader("Content-Disposition", "attachment; filename=Driver_Monitoring_Capture.csv");
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");
  server.sendContent("segment,label,label_name,phase,relative_ms,uptime_ms,physical_bus,bus_role,can_id,dlc,raw,driver_interaction_raw,driver_interaction_name,das_hands_on_raw,epas_hands_on_raw,epas_torque_nm\n");

  char line[520];
  char raw[32];
  char epasTorque[20];
  for (uint16_t i = 0; i < count; i++) {
    DriverMonitorRecord r = {};
    if (!driverMonitorCaptureCopyRecord(i, &r)) continue;
    researchCaptureCsvHex(r.sample.data, r.sample.dlc, raw, sizeof(raw));
    const char *phase = r.relativeMs < 0 ? "PRE" : (r.relativeMs == 0 ? "TRIGGER" : "POST");
    const uint8_t interaction = (r.sample.id == DRIVER_MONITOR_ID_STATUS2)
        ? driver_monitor_capture_pure::driverMonitorInteractionLevelPure(r.sample.data, r.sample.dlc) : 0xFF;
    const int interactionRaw = interaction == 0xFF ? -1 : (int)interaction;
    const char *interactionName = interaction == 0xFF ? "" : driverMonitorInteractionName(interaction);
    const uint8_t dasHands = (r.sample.id == DRIVER_MONITOR_ID_DAS_STATUS)
        ? driver_monitor_capture_pure::driverMonitorDasHandsOnPure(r.sample.data, r.sample.dlc) : 0xFF;
    const uint8_t epasHands = (r.sample.id == DRIVER_MONITOR_ID_EPAS_STATUS)
        ? driver_monitor_capture_pure::driverMonitorEpasHandsOnPure(r.sample.data, r.sample.dlc) : 0xFF;
    const int16_t epasCenti = (r.sample.id == DRIVER_MONITOR_ID_EPAS_STATUS)
        ? driver_monitor_capture_pure::driverMonitorEpasTorqueCentiNmPure(r.sample.data, r.sample.dlc) : INT16_MIN;
    epasTorque[0] = '\0';
    if (epasCenti != INT16_MIN) (void)formatCentiPure((int32_t)epasCenti, epasTorque, sizeof(epasTorque));
    snprintf(line, sizeof(line), "%u,%s,%s,%s,%ld,%lu,%s,%s,0x%03X,%u,\"%s\",%d,%s,%d,%d,%s\n",
             (unsigned)r.segment, driverMonitorLabelSlotName(r.label), driverMonitorLabelName(r.label), phase,
             (long)r.relativeMs, (unsigned long)r.sample.ms, driverMonitorPhysicalBusName(r.sample.bus),
             driverMonitorProfileBusName(r.sample.bus), (unsigned)r.sample.id, (unsigned)r.sample.dlc, raw,
             interactionRaw, interactionName, dasHands == 0xFF ? -1 : (int)dasHands,
             epasHands == 0xFF ? -1 : (int)epasHands, epasTorque);
    server.sendContent(line);
    if ((i & 0x7FU) == 0x7FU) vTaskDelay(1);
  }
  server.sendContent("", 0);
  driverMonitorCaptureEndExport();
}

static void httpSystemStats() { server.send(200, "application/json", systemStatsToJson()); }


// ─── Universal v3.3 profile / feature policy APIs ───────────────────
static void writeProfileCapabilityJson(JsonWriterArduino &jw) {
  jw.boolean("nagSupported", activeProfileNagSupported());
  jw.boolean("nagTorqueSupported", activeProfileNagTorqueSupported());
  jw.boolean("nagTsl9Supported", activeProfileNagTsl9Supported());
  jw.boolean("bodyControlsSupported", activeProfileBodyControlsSupported());
  jw.boolean("preheatSupported", activeProfilePreheatSupported());
}

static String vehicleProfileStatusJson() {
  String j;
  j.reserve(520);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.boolean("setupMode", vehicleProfileSetupMode);
  jw.boolean("nvsError", vehicleProfileNvsError);
  jw.boolean("migrationNotice", vehicleProfileMigrationNotice);
  jw.u32("profile", activeVehicleProfile);
  jw.string("profileName", vehicleProfileName(activeVehicleProfile));
  jw.u32("topology", activeVehicleTopology);
  jw.string("topologyName", vehicleProfileTopologyName(activeVehicleTopology));
  jw.string("canA", activeProfileCanAName());
  jw.string("canB", activeProfileCanBName());
  jw.u32("turn", activeTurnSignalVariant);
  jw.string("turnName", turnSignalVariantName(activeTurnSignalVariant));
  writeProfileCapabilityJson(jw);
  jw.finish();
  return j;
}

static String v3FeaturePolicyJson() {
  String j;
  j.reserve(560);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.boolean("lab", labMenuEnabled);
  jw.boolean("preheat", preheatMenuEnabled);
  writeProfileCapabilityJson(jw);
  jw.finish();
  return j;
}

static bool httpBoolArg(const char *name, bool &out) {
  if (!server.hasArg(name)) return false;
  const String value = server.arg(name);
  return parseHttpBoolPure(value.c_str(), value.length(), out, HttpBoolPolicy::StrictAliases);
}

static bool httpDecimalU16InRange(const String &raw, uint16_t minimum,
                                  uint16_t maximum, uint16_t &out) {
  if (raw.length() == 0u) return false;
  uint32_t value = 0u;
  for (size_t i = 0; i < raw.length(); ++i) {
    const char ch = raw.charAt(i);
    if (ch < '0' || ch > '9') return false;
    value = value * 10u + (uint32_t)(ch - '0');
    if (value > maximum) return false;
  }
  if (value < minimum) return false;
  out = (uint16_t)value;
  return true;
}

static bool httpDecimalTenthsInRange(const String &raw, int32_t minimum,
                                     int32_t maximum, int32_t &out) {
  if (raw.length() == 0u || raw.length() > 8u) return false;
  size_t i = 0;
  int32_t sign = 1;
  if (raw.charAt(0) == '-') {
    sign = -1;
    i = 1;
  } else if (raw.charAt(0) == '+') {
    i = 1;
  }
  int32_t whole = 0;
  bool sawWhole = false;
  for (; i < raw.length(); ++i) {
    const char ch = raw.charAt(i);
    if (ch == '.') break;
    if (ch < '0' || ch > '9') return false;
    whole = whole * 10 + (int32_t)(ch - '0');
    if (whole > 1000) return false;
    sawWhole = true;
  }
  if (!sawWhole) return false;
  int32_t frac = 0;
  if (i < raw.length()) {
    // raw.charAt(i) is '.', and exactly one digit must follow it.
    if (i + 2u != raw.length()) return false;
    const char ch = raw.charAt(i + 1u);
    if (ch < '0' || ch > '9') return false;
    frac = (int32_t)(ch - '0');
  }
  const int32_t value = sign * (whole * 10 + frac);
  if (value < minimum || value > maximum) return false;
  out = value;
  return true;
}

static void httpProfileStatus() {
  server.send(200, "application/json", vehicleProfileStatusJson());
}

static String driverMonitoringControlJson() {
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("enabled", driverMonitoringControlSnapshot());
  jw.boolean("supported", activeProfileDmsNagSupported());
  jw.boolean("active", dmsControlActive());
  jw.finish();
  return json;
}

static void httpDriverMonitoringControlConfig() {
  server.send(200, "application/json", driverMonitoringControlJson());
}

static void httpDriverMonitoringControlUpdate() {
  bool enabled;
  if (server.args() != 1 || !httpBoolArg("enabled", enabled)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid enabled\"}");
    return;
  }
  if (enabled && !activeProfileDmsNagSupported()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"driver monitoring control unavailable for current profile\"}");
    return;
  }
  if (!driverMonitoringControlApply(enabled)) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"save failed\"}");
    return;
  }
  server.send(200, "application/json", driverMonitoringControlJson());
}

static String isaSuppressionControlJson() {
  uint32_t modified, txOk, txFail;
  portENTER_CRITICAL(&isaSuppressionControlMux);
  modified = isaSuppressionModified;
  txOk = isaSuppressionTxOk;
  txFail = isaSuppressionTxFail;
  portEXIT_CRITICAL(&isaSuppressionControlMux);
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("enabled", isaSuppressionControlSnapshot());
  jw.boolean("supported", activeProfileIsaSuppressionSupported());
  jw.boolean("active", isaSuppressionControlActive());
  jw.string("route", "CHASSIS_0x399");
  jw.u32("modified", modified);
  jw.u32("txOk", txOk);
  jw.u32("txFail", txFail);
  jw.finish();
  return json;
}

static void httpIsaSuppressionControlConfig() {
  server.send(200, "application/json", isaSuppressionControlJson());
}

static void httpIsaSuppressionControlUpdate() {
  bool enabled;
  if (server.args() != 1 || !httpBoolArg("enabled", enabled)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid enabled\"}");
    return;
  }
  if (enabled && !activeProfileIsaSuppressionSupported()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"ISA suppression unavailable for current profile\"}");
    return;
  }
  if (!isaSuppressionControlApply(enabled)) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"save failed\"}");
    return;
  }
  server.send(200, "application/json", isaSuppressionControlJson());
}


static void httpFeatureStatus() {
  server.send(200, "application/json", v3FeaturePolicyJson());
}

static void httpProfileSelect() {
  if (vehicleProfileNvsError) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"nvs unavailable; factory reset required\"}");
    return;
  }
  if (!server.hasArg("profile")) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"missing profile\"}");
    return;
  }
  const int profile = server.arg("profile").toInt();
  if (!vehicleProfileValid((uint8_t)profile)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid profile\"}");
    return;
  }

  if (!server.hasArg("topology")) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"missing topology\"}");
    return;
  }
  const uint8_t topology = (uint8_t)server.arg("topology").toInt();
  if (!vehicleProfileTopologyValid((uint8_t)profile, topology)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid topology for profile\"}");
    return;
  }

  uint8_t turn = TURN_SIGNAL_UNSET;
  if (topology != VEHICLE_TOPOLOGY_STANDARD_PARTY_CHASSIS) {
    turn = (uint8_t)vehicleProfileDefaultTurn((uint8_t)profile);
    if ((uint8_t)profile == VEHICLE_MODEL_3_HIGHLAND) {
      if (!server.hasArg("turn")) {
        server.send(400, "application/json", "{\"ok\":false,\"error\":\"Highland Body+Chassis requires turn variant\"}");
        return;
      }
      turn = (uint8_t)server.arg("turn").toInt();
    }
  }
  if (!vehicleProfileTurnValid((uint8_t)profile, topology, turn)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid turn variant\"}");
    return;
  }

  // Runtime profile changes are boot-boundary only. Close the global TX gate
  // before persistence so no old-profile frame can race the reboot.
  if (!prepareCanForMaintenance()) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"CAN stop not confirmed; retry reboot\"}");
    return;
  }
  setCanTxAdministrativeHold(true);
  if (!vehicleProfileSetupMode) invalidateCanTxStateForFullRecovery();
  if (!vehicleProfileSave((uint8_t)profile, topology, turn)) {
    setCanTxAdministrativeHold(false);
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"profile NVS write failed\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true,\"rebooting\":true}");
  delay(300);
  restartT2CanSafely();
}


static void httpFeaturePreheat() {
  bool enabled;
  if (!httpBoolArg("enabled", enabled)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid enabled\"}");
    return;
  }
  if (enabled && !activeProfilePreheatSupported()) {
    server.send(409, "application/json",
                "{\"ok\":false,\"error\":\"preheat requires the Vehicle/Body CAN\"}");
    return;
  }
  if (!preheatMenuSetEnabled(enabled)) {
    server.send(500, "application/json",
                "{\"ok\":false,\"error\":\"Settings could not be saved\"}");
    return;
  }
  server.send(200, "application/json", v3FeaturePolicyJson());
}


static bool resetFirmwareSettingsPreserveProfile() {
  // Deliberately preserve v3profile and wifiap. t2meta is internal
  // schema metadata and is also preserved so a settings reset cannot replay
  // old migrations. Namespaces of removed features (summon, lab3f8, ulc,
  // alc293lab, r79lab, r79) stay listed so a reset also clears their leftovers.
  static const char *const clearNamespaces[] = {
    "nag", "summon", "lab3f8", "ulc", "alc293lab", "countrylab", "r79lab", "r79", "lanegraph",
    "researchcap", "features", "labv3fd", "preheat"
  };
  bool ok = true;
  for (const char *ns : clearNamespaces) {
    Preferences p;
    if (!p.begin(ns, false)) { ok = false; continue; }
    if (!p.clear()) ok = false;
    p.end();
  }
  return ok;
}

static bool factoryResetAllNvs() {
  const esp_err_t eraseErr = nvs_flash_erase();
  if (eraseErr != ESP_OK) return false;
  const esp_err_t initErr = nvs_flash_init();
  if (initErr != ESP_OK) return false;
  // Explicit Factory Reset is not an OTA migration, so do not show the
  // MAJOR FIRMWARE UPDATE notice on the resulting setup screen.
  return vehicleProfileWriteBootstrapMarker(false);
}

static void httpResetFirmwareSettings() {
  if (vehicleProfileSetupMode || vehicleProfileNvsError) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"not available in setup mode\"}");
    return;
  }
  if (!prepareCanForMaintenance()) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"CAN stop not confirmed; retry reboot\"}");
    return;
  }
  setCanTxAdministrativeHold(true);
  invalidateCanTxStateForFullRecovery();
  if (!resetFirmwareSettingsPreserveProfile()) {
    setCanTxAdministrativeHold(false);
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"settings reset failed\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true,\"rebooting\":true,\"profilePreserved\":true}");
  delay(300);
  restartT2CanSafely();
}

static void httpFactoryReset() {
  if (!prepareCanForMaintenance()) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"CAN stop not confirmed; retry reboot\"}");
    return;
  }

  setCanTxAdministrativeHold(true);
  if (!vehicleProfileSetupMode && !vehicleProfileNvsError) invalidateCanTxStateForFullRecovery();
  const bool ok = factoryResetAllNvs();
  server.send(ok ? 200 : 500, "application/json",
              ok ? "{\"ok\":true,\"rebooting\":true}"
                 : "{\"ok\":false,\"error\":\"factory reset failed; rebooting safe\"}");
  delay(300);
  restartT2CanSafely();
}

static void httpCanHardReinit() {
  if (canMaintenanceActive()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"CAN stopped for maintenance; reboot required\"}");
    return;
  }
  requestCanSubsystemRestart(CAN_SUP_HARD_MANUAL, CAN_REC_MANUAL);
  server.send(202, "application/json", "{\"ok\":true,\"action\":\"hard-can-reinit-requested\"}");
}

static void httpRebootT2Can() {
  if (!prepareCanForMaintenance()) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"CAN stop not confirmed; retry reboot\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true,\"action\":\"rebooting\"}");
  delay(250);
  restartT2CanSafely();
}

static void httpRoot() {
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", (const char*)INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
}
static void httpAppleTouchIcon() {
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "image/png", (const char*)APPLE_TOUCH_ICON, APPLE_TOUCH_ICON_LEN);
}
static void httpLabGeistFont() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "font/woff2", (const char*)LAB_GEIST_FONT, LAB_GEIST_FONT_LEN);
}
static void httpLabGeistMonoFont() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "font/woff2", (const char*)LAB_GEIST_MONO_FONT, LAB_GEIST_MONO_FONT_LEN);
}
static void httpNagConfig() { server.send(200, "application/json", nagCfgToJson()); }
static void httpNagStats()  { server.send(200, "application/json", nagStatsToJson()); }

static void httpNagSetMode() {
  if (!activeProfileNagTorqueSupported()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"Torque NAG unavailable for current topology\"}");
    return;
  }
  int m = server.arg("m").toInt();
  bool enabled, ignoreApState;
  bool pauseAtZero = false;
  uint8_t method = NAG_METHOD_DEFAULT_PURE;
  uint8_t tsl9Sequence = TSL9_SEQUENCE_DEFAULT_PURE;
  uint8_t tsl9Window = TSL9_DOWNGRADE_WINDOW_DEFAULT_PURE;
  uint8_t tsl9InputMode = TSL9_INPUT_MODE_DEFAULT_PURE;
  uint8_t tsl9LegacyRoute = TSL9_LEGACY_ROUTE_DEFAULT_PURE;
  portENTER_CRITICAL(&nagCfgMux);
  enabled = nagCfg.enabled;
  ignoreApState = nagCfg.ignoreApState;
  pauseAtZero = nagCfg.pauseAtZeroSpeed;
  method = nagMethodSanitizePure(nagCfg.method);
  tsl9Sequence = tsl9SequenceSanitizePure(nagCfg.tsl9Sequence);
  tsl9Window = tsl9DowngradeWindowSanitizePure(
      nagCfg.tsl9DowngradeWindow);
  tsl9InputMode = tsl9InputModeSanitizePure(nagCfg.tsl9InputMode);
  tsl9LegacyRoute = tsl9LegacyRouteSanitizePure(nagCfg.tsl9LegacyRoute);
  portEXIT_CRITICAL(&nagCfgMux);

  NagConfig nc;
  if      (m == MODE_B) nagCfgDefaultsModeB(nc);
  else if (m == MODE_C) nagCfgDefaultsModeC(nc);
  else if (m == MODE_H) nagCfgDefaultsModeH(nc);
  else                  nagCfgDefaultsModeA(nc);
  // Pause-at-zero is a common NAG policy, not a mode waveform parameter.
  // Preserve it when switching modes. Explicit NAG reset still restores OFF.
  nc.enabled = enabled;
  nc.ignoreApState = ignoreApState;
  nc.pauseAtZeroSpeed = pauseAtZero;
  nc.method = method;
  nc.tsl9Sequence = tsl9Sequence;
  nc.tsl9DowngradeWindow = tsl9Window;
  nc.tsl9InputMode = tsl9InputMode;
  nc.tsl9LegacyRoute = tsl9LegacyRoute;
  if (!nagCfgSaveCandidate(nc)) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"Settings could not be saved\"}"); return;
  }
  nagCfgCommit(nc);
  server.send(200, "application/json", nagCfgToJson());
}

static void httpNagSetHumanVariant() {
  server.send(410, "application/json", "{\"ok\":false,\"error\":\"Mode H profiles retired; Mode H uses one engine\"}");
}

static void httpNagUpdate() {
  NagConfig nc;
  portENTER_CRITICAL(&nagCfgMux); nc = nagCfg; portEXIT_CRITICAL(&nagCfgMux);
  const NagConfig previous = nc;
  bool torqueRightScrollEnabled, tsl9RightPeriodicEnabled;
  uint16_t torqueRightScrollInterval, tsl9RightPeriodicInterval;
  uint8_t torqueRightScrollPattern;
  portENTER_CRITICAL(&nagRightScrollMux);
  torqueRightScrollEnabled = nagTorqueRightScrollEnabled;
  torqueRightScrollInterval = nagTorqueRightScrollIntervalSeconds;
  torqueRightScrollPattern =
      nagRightScrollPatternSanitize(nagTorqueRightScrollPattern);
  tsl9RightPeriodicEnabled = nagTsl9RightPeriodicEnabled;
  tsl9RightPeriodicInterval = nagTsl9RightPeriodicIntervalSeconds;
  portEXIT_CRITICAL(&nagRightScrollMux);
  const bool previousTorqueRightScrollEnabled = torqueRightScrollEnabled;
  const uint16_t previousTorqueRightScrollInterval = torqueRightScrollInterval;
  const uint8_t previousTorqueRightScrollPattern = torqueRightScrollPattern;
  const bool previousTsl9RightPeriodicEnabled = tsl9RightPeriodicEnabled;
  const uint16_t previousTsl9RightPeriodicInterval = tsl9RightPeriodicInterval;
  nagCfgApplyActiveProfilePolicy(nc, false);
  if (server.hasArg("ignoreApState") && !httpBoolArg("ignoreApState", nc.ignoreApState)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid ignoreApState\"}");
    return;
  }
  if (server.hasArg("enabled"))
    nc.enabled = (server.arg("enabled") == "1");
  if (server.hasArg("method")) {
    const String raw = server.arg("method");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"method-must-be-0-or-1\"}");
      return;
    }
    const uint8_t requested = nagMethodSanitizePure((uint8_t)raw.toInt());
    if ((requested == NAG_METHOD_TORQUE_PURE && !activeProfileNagTorqueSupported()) ||
        (requested == NAG_METHOD_TSL9_PURE && !activeProfileNagTsl9Supported())) {
      server.send(409, "application/json", "{\"ok\":false,\"error\":\"NAG method unavailable for current topology\"}");
      return;
    }
    nc.method = requested;
  }
  if (server.hasArg("tsl9Sequence")) {
    const String raw = server.arg("tsl9Sequence");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"tsl9Sequence-must-be-0-or-1\"}");
      return;
    }
    nc.tsl9Sequence = tsl9SequenceSanitizePure((uint8_t)raw.toInt());
  }
  if (server.hasArg("tsl9Window")) {
    const String raw = server.arg("tsl9Window");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"tsl9Window-must-be-0-or-1\"}");
      return;
    }
    nc.tsl9DowngradeWindow =
        tsl9DowngradeWindowSanitizePure((uint8_t)raw.toInt());
  }
  if (server.hasArg("tsl9InputMode")) {
    const String raw = server.arg("tsl9InputMode");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"tsl9InputMode-must-be-0-or-1\"}");
      return;
    }
    nc.tsl9InputMode = tsl9InputModeSanitizePure((uint8_t)raw.toInt());
  }
  if (server.hasArg("torqueRightScrollEnabled")) {
    const String raw = server.arg("torqueRightScrollEnabled");
    if (raw != "0" && raw != "1" && raw != "false" && raw != "true") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid torqueRightScrollEnabled\"}");
      return;
    }
    torqueRightScrollEnabled = httpBoolValue(raw, HttpBoolPolicy::LegacyOneTrue);
  }
  if (server.hasArg("torqueRightScrollIntervalSeconds")) {
    uint16_t value;
    if (!httpDecimalU16InRange(
            server.arg("torqueRightScrollIntervalSeconds"), 1u, 600u,
            value)) {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"torqueRightScrollIntervalSeconds must be 1..600\"}");
      return;
    }
    torqueRightScrollInterval = value;
  }
  if (server.hasArg("torqueRightScrollPattern")) {
    const String raw = server.arg("torqueRightScrollPattern");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"torqueRightScrollPattern must be 0 or 1\"}");
      return;
    }
    torqueRightScrollPattern =
        nagRightScrollPatternSanitize((uint8_t)raw.toInt());
  }
  if (server.hasArg("tsl9RightPeriodicEnabled")) {
    const String raw = server.arg("tsl9RightPeriodicEnabled");
    if (raw != "0" && raw != "1" && raw != "false" && raw != "true") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid tsl9RightPeriodicEnabled\"}");
      return;
    }
    tsl9RightPeriodicEnabled = httpBoolValue(raw, HttpBoolPolicy::LegacyOneTrue);
  }
  if (server.hasArg("tsl9RightPeriodicIntervalSeconds")) {
    uint16_t value;
    if (!httpDecimalU16InRange(
            server.arg("tsl9RightPeriodicIntervalSeconds"), 1u, 600u,
            value)) {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"tsl9RightPeriodicIntervalSeconds must be 1..600\"}");
      return;
    }
    tsl9RightPeriodicInterval = value;
  }
  if (server.hasArg("tsl9LegacyRoute")) {
    const String raw = server.arg("tsl9LegacyRoute");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"tsl9LegacyRoute-must-be-0-or-1\"}");
      return;
    }
    if (!vehicleProfileLegacyTsl9RouteSelectable(
            activeVehicleProfile, activeVehicleTopology)) {
      server.send(409, "application/json", "{\"ok\":false,\"error\":\"Legacy TSL9 route selector unavailable for current profile\"}");
      return;
    }
    nc.tsl9LegacyRoute = tsl9LegacyRouteSanitizePure(
        (uint8_t)raw.toInt());
  }
  if (server.hasArg("pauseAtZeroSpeed"))
    nc.pauseAtZeroSpeed = (server.arg("pauseAtZeroSpeed") == "1" || server.arg("pauseAtZeroSpeed") == "true");
  if (server.hasArg("modeHStopBehavior")) {
    int val = server.arg("modeHStopBehavior").toInt();
    if (val < 0 || val > 255 || !nagModeHStopBehaviorValidPure((uint8_t)val)) {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid Mode H stop behavior\"}");
      return;
    }
    nc.modeHStopBehavior = (uint8_t)val;
  }
  if (server.hasArg("targetId")) {
    char* endptr;
    long val = strtol(server.arg("targetId").c_str(), &endptr, 0);
    if (*endptr == '\0' && val > 0 && val <= 0x7FF)
      nc.targetId = (uint16_t)val;
  }
  if (server.hasArg("hoRatePct")) {
    int val = server.arg("hoRatePct").toInt();
    if (val >= 0 && val <= 100) nc.hoRatePct = (uint8_t)val;
  }
  if (server.hasArg("burstMs")) {
    int val = server.arg("burstMs").toInt();
    if (val >= 50 && val <= 10000) nc.burstMs = (uint16_t)val;
  }
  if (server.hasArg("pauseMs")) {
    int val = server.arg("pauseMs").toInt();
    if (val >= 0 && val <= 10000) nc.pauseMs = (uint16_t)val;
  }
  if (server.hasArg("apStateId")) {
    char* endptr;
    long val = strtol(server.arg("apStateId").c_str(), &endptr, 0);
    if (*endptr == '\0' && val > 0 && val <= 0x7FF)
      nc.apStateId = (uint16_t)val;
  }
  if (server.hasArg("steeringId")) {
    char* endptr;
    long val = strtol(server.arg("steeringId").c_str(), &endptr, 0);
    if (*endptr == '\0' && val > 0 && val <= 0x7FF)
      nc.steeringId = (uint16_t)val;
  }
  if (server.hasArg("count")) {
    uint8_t n = (uint8_t)server.arg("count").toInt();
    if (n > NAG_MAX_TORQUE_ENTRIES) n = NAG_MAX_TORQUE_ENTRIES;
    if (n < 1) n = 1;
    for (uint8_t i = 0; i < n; i++) {
      String k2 = "b2_" + String(i);
      String k3 = "b3_" + String(i);
      if (server.hasArg(k2)) {
        char* endptr;
        long val = strtol(server.arg(k2).c_str(), &endptr, 0);
        if (*endptr == '\0' && val >= 0 && val <= 255)
          nc.torqueB2[i] = (uint8_t)val;
      }
      if (server.hasArg(k3)) {
        char* endptr;
        long val = strtol(server.arg(k3).c_str(), &endptr, 0);
        if (*endptr == '\0' && val >= 0 && val <= 255)
          nc.torqueB3[i] = (uint8_t)val;
      }
    }
    nc.torqueCount = n;
  }
  nagCfgClampAll(nc);
  const bool tsl9TransportChanged =
      previous.enabled != nc.enabled ||
      nagMethodSanitizePure(previous.method) !=
          nagMethodSanitizePure(nc.method) ||
      tsl9InputModeSanitizePure(previous.tsl9InputMode) !=
          tsl9InputModeSanitizePure(nc.tsl9InputMode) ||
      tsl9LegacyRouteSanitizePure(previous.tsl9LegacyRoute) !=
          tsl9LegacyRouteSanitizePure(nc.tsl9LegacyRoute);
  const bool rightScrollChanged =
      previousTorqueRightScrollEnabled != torqueRightScrollEnabled ||
      previousTorqueRightScrollInterval != torqueRightScrollInterval ||
      previousTorqueRightScrollPattern != torqueRightScrollPattern ||
      previousTsl9RightPeriodicEnabled != tsl9RightPeriodicEnabled ||
      previousTsl9RightPeriodicInterval != tsl9RightPeriodicInterval ||
      nagMethodSanitizePure(previous.method) != nagMethodSanitizePure(nc.method) ||
      tsl9InputModeSanitizePure(previous.tsl9InputMode) !=
          tsl9InputModeSanitizePure(nc.tsl9InputMode);
  const bool inputTransportChanged =
      tsl9TransportChanged || rightScrollChanged;
  if (inputTransportChanged && !tsl9InputQuiesceForConfig()) {
    server.send(503, "application/json",
                "{\"ok\":false,\"error\":\"TSL9 input cleanup pending; retry after a fresh MUX1 frame\"}");
    return;
  }
  if (inputTransportChanged) setCanTxAdministrativeHold(true);
  const NagScrollStoredSnapshot nextScroll = {torqueRightScrollEnabled,
      torqueRightScrollInterval, torqueRightScrollPattern,
      tsl9RightPeriodicEnabled, tsl9RightPeriodicInterval};
  if (!nagCfgSaveCandidateWithScroll(nc, nextScroll)) {
    if (inputTransportChanged) setCanTxAdministrativeHold(false);
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"Settings could not be saved\"}"); return;
  }
  nagScrollRuntimeRestore(nextScroll);
  if (tsl9TransportChanged) nagTsl9RuntimeReset();
  nagCfgCommit(nc);
  if (previous.ignoreApState != nc.ignoreApState) {
    nagExactEchoReset();
    nagHumanRuntimeReset(false);
  }
  if (inputTransportChanged) {
    tsl9InputHardResetAfterQuiesce(false);
    setCanTxAdministrativeHold(false);
  }
  server.send(200, "application/json", nagCfgToJson());
}

static void httpNagReset() {
  if (!tsl9InputQuiesceForConfig()) {
    server.send(503, "application/json",
                "{\"ok\":false,\"error\":\"TSL9 input cleanup pending; retry after a fresh MUX1 frame\"}");
    return;
  }
  setCanTxAdministrativeHold(true);
  NagConfig nc;
  nagCfgDefaultsModeH(nc);
  nagCfgApplyActiveProfilePolicy(nc, true);
  const NagScrollStoredSnapshot defaultScroll = {false,
      AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE, NAG_RIGHT_SCROLL_PATTERN_DEFAULT,
      false, AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE};
  if (!nagCfgPersistSnapshot(nc, modeHDefaultConfigPure(),
          nagModeHDefaultVariantPure(), defaultScroll)) {
    setCanTxAdministrativeHold(false);
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"Settings could not be saved\"}"); return;
  }
  nagHumanRuntimeLoadDefaults();
  nagScrollRuntimeRestore(defaultScroll);
  nagCfgCommit(nc);
  nagRxFrames = nagEchoCount = mcpTxOk = mcpTxFail = 0;
  portENTER_CRITICAL(&nagDiagMux);
  nagTxOk=nagTxFail=0; nagSkipDisabled=nagSkipBootDelay=nagSkipWarmup=nagSkipSelfFrame=0;
  nagSkipHandsOn=nagSkipApInvalid=nagSkipApInactive=nagSkipDecision=nagSkipStopped=nagSkipSpeedStale=nagStopCarrierTxOk=0;
  nagBlockMutex=nagBlockMcpNotReady=nagBlockEpoch=nagBlockFreshMask=nagBlockInvalidMsg=nagSendError=0;
  nagLastTxOkMs=nagMaxTxGapMs=nagSessionTxOk=0; nagSessionStartMs=0;
  nagLastSkipReason=NAG_SKIP_NONE; nagLastSkipMs=0; nagLastTxBlockReason=MCP_TX_OK; nagLastTxBlockMs=0;
  portEXIT_CRITICAL(&nagDiagMux);
  portENTER_CRITICAL(&nagExactEchoMux);
  nagExactEchoLastTxValid=false; nagExactEchoLastTxMs=0; memset(nagExactEchoLastTxRaw,0,sizeof(nagExactEchoLastTxRaw));
  portEXIT_CRITICAL(&nagExactEchoMux);
  portENTER_CRITICAL(&nagTsl9Mux);
  nagTsl9State = {};
  nagTsl9Rx = nagTsl9Modified = nagTsl9HandsOnModified =
      nagTsl9TxOk = nagTsl9TxFail = 0;
  portEXIT_CRITICAL(&nagTsl9Mux);
  portENTER_CRITICAL(&nagRightScrollMux);
  nagTorqueRightScrollEnabled = false;
  nagTorqueRightScrollIntervalSeconds =
      AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE;
  nagTorqueRightScrollPattern = NAG_RIGHT_SCROLL_PATTERN_DEFAULT;
  nagTsl9RightPeriodicEnabled = false;
  nagTsl9RightPeriodicIntervalSeconds =
      AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE;
  portEXIT_CRITICAL(&nagRightScrollMux);
  tsl9InputHardResetAfterQuiesce(true);
  setCanTxAdministrativeHold(false);
  server.send(200, "application/json", nagCfgToJson());
}

static void httpSummonStats()  { server.send(200, "application/json", summonStatsToJson()); }


static void httpDasTelemetryStats() {
  server.send(200, "application/json", dasTelemetryStatsToJson());
}


static bool httpRequireLab() {
  return true; // Compatibility wrapper; the LAB master gate has been retired.
}


// Physical BODY route: Standard BODY+CHASSIS = A.
static void httpFeatureLab() {
  bool enabled;
  if (!httpBoolArg("enabled", enabled)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid enabled\"}");
    return;
  }
  if (enabled && !researchCaptureEntries && !researchCaptureInit()) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"Research Capture allocation failed\"}");
    return;
  }
  if (!countryOverrideSetLabEnabledWithBarrier(enabled, true)) {
    server.send(500, "application/json", "{\"ok\":false,\"error\":\"Settings could not be saved\"}");
    return;
  }
  if (enabled && !driverMonitorPreRing) {
    // Capture allocation is diagnostic-only; failure is shown in its panel.
    driverMonitorCaptureInit();
  } else if (!enabled) {
    portENTER_CRITICAL(&researchCaptureMux);
    if (!researchCaptureExporting && researchCaptureState == RESEARCH_CAPTURE_CAPTURING)
      researchCaptureState = RESEARCH_CAPTURE_PAUSED;
    portEXIT_CRITICAL(&researchCaptureMux);
    driverMonitorCaptureSuspend();
  }
  server.send(200, "application/json", v3FeaturePolicyJson());
}


// ===========================================================================
// Battery preheat (Actions tab).
//
// The field names below are the contract the tab reads; see
// docs/actions_tab/README.md. Adding fields is safe,
// renaming any of them breaks the tab silently.
// ===========================================================================
static String preheatStatsToJson() {
  PreheatRuntimeSnapshot s = {};
  preheatRuntimeSnapshot((uint32_t)millis(), s);

  String j;
  j.reserve(1400);
  JsonWriterArduino jw(j);
  jw.boolean("ok", true);
  jw.boolean("supported", s.supported);
  jw.boolean("enabled", s.enabled);
  // Auto-off target, in tenths of a degree Celsius rendered with one decimal.
  // The tab posts it back as targetC, and reads targetReached from the same
  // predicate the engine switches itself off with - the pack average reaching
  // the target - so the two cannot disagree.
  jw.fixed("targetC", (int32_t)s.targetCx10, 1);
  jw.boolean("targetReached", s.targetReached);
  // The payload is a fixed constant, so there is no mode to report: the tab reads
  // lastTxRaw to see what actually went out.
  jw.boolean("active", s.active);
  // The live gate, not the history: lastSkipReason still reads BOOT_DELAY
  // minutes after boot, so a tab that used it could not tell a stalled engine
  // from a transmitting one. blocked is true exactly when the engine is armed
  // and a gate is holding it back - the state the strip must never paint as
  // "Heating" - and blockedReason names that gate. evalAgeMs grows only when the
  // CAN service stage itself stops running, which the skip counters cannot show
  // because they freeze along with it.
  jw.boolean("blocked", s.blocked);
  jw.string("blockedReason", preheatSkipReasonName(s.evalReason));
  jw.u32("evalAgeMs", s.evalAgeMs);
  // The spec declares this field but never defines its threshold, and the car's
  // own gate (0x212 bit 5) never rises on this firmware - all 268 captured
  // frames were byte-identical while the pack heated at 8 kW. Reporting false
  // keeps row 1 on the real state instead of guessing "Battery warm"; the pack
  // temperature itself is row 2 and the heating state is row 5.
  jw.boolean("batteryWarm", false);
  jw.u32("txOk", s.txOk);
  jw.u32("txFail", s.txFail);
  jw.u32("lastReason", s.lastReason);
  jw.boolean("sourceSeen", s.sourceSeen);
  jw.u32("skipNoSource", s.sourceSkipped);
  // Witness fields, for a field report that has no CAN log. tripId is the ID the
  // car's own trip planning was seen on - "0x082", "0x347" on HW4, or "unknown"
  // until the car has sent one (blockedReason NO_TRIP_ID). srcRaw is the last frame
  // the car itself sent on it, lastTxRaw the frame this engine sent - a constant
  // per ID, "AB 50 C8 13 FF 03 8E 14" on 0x082 and "AF 24 9D 1D FF 03 F2 07" on
  // 0x347, every 100 ms - so the src* booleans describe the car's own claim rather
  // than a decision this feature made on it.
  jw.string("tripId", preheatTripIdName(s.tripId));
  jw.string("srcRaw", s.sourceSeen ? canFrameHexArduino(s.srcRaw, PREHEAT_DLC) : String());
  jw.u32("srcAgeMs", s.sourceAgeMs);
  jw.boolean("srcEnergiesValid", s.srcEnergiesValid);
  jw.boolean("srcRouteBits", s.srcRouteBits);
  jw.boolean("energyCacheValid", s.energyCacheValid);
  jw.string("lastTxRaw", s.lastTxValid ? canFrameHexArduino(s.lastTxRaw, PREHEAT_DLC) : String());
  jw.boolean("packSeen", s.packSeen);
  jw.fixed("packTempMinC", s.packTempMinCx10, 1);
  jw.fixed("packTempMaxC", s.packTempMaxCx10, 1);
  // The car's own average, BMS_thermistorTAvg (0x332 mux 0). It is the number the
  // auto-off compares AND the one the PACK TEMP cell prints, and the cell
  // alternates it with the range above. It is read from the car rather than
  // computed from min/max: across 180 mux-0 frames of the eight captures the
  // derived pair disagrees with what the car sends in 111 of them, by up to
  // 0.5 C. The tab does no arithmetic on sensor readings, so it could not be
  // derived in the browser anyway.
  jw.fixed("packTempAvgC", s.packAvgCx10, 1);
  jw.boolean("bmsSeen", s.bmsSeen);
  jw.boolean("bmsPreconditionAllowed", s.bmsAllowed);
  jw.boolean("bmsHeatingWorthwhile", s.bmsWorthwhile);
  jw.boolean("bmsKeepWarmRequest", s.bmsKeepWarm);
  // 0x252 BMS_maxStationaryHeatPower: what the BMS will ALLOW the pack to be
  // heated with, not what is flowing. It is a raw telemetry row now rather than
  // the HEAT POWER cell, because the two are not the same number: a PASSIVE log
  // read 0.00 kW here in all 1213 of its frames while the drive units held 3.60 kW
  // each for 34 seconds, and a research capture read 5.00 kW in the
  // home-route segment where nothing was heating at all. The value is served as
  // ptHeatLimitKw with the age of the frame it came from.
  jw.boolean("coolantSeen", s.coolantSeen);
  jw.fixed("coolantFlowLpm", (int32_t)s.coolantLpmX10, 1);
  jw.boolean("heatingSeen", s.heatingSeen);
  // Stator heating, from the drive units' own 10 Hz power frames (0x2E5 front,
  // 0x266 rear) - the only kW reading of pack heating that decodes on this bus.
  // The strip prints the two sides as a pair and the HEAT POWER cell as their
  // sum; statorHeatKw is that sum, computed here so the tab does no arithmetic on
  // sensor readings.
  jw.boolean("statorFrontSeen", s.statorFrontSeen);
  jw.u32("statorFrontAgeMs", s.statorFrontAgeMs);
  jw.fixed("statorHeatFrontKw", (int32_t)s.statorFrontKwx100, 2);
  jw.boolean("statorRearSeen", s.statorRearSeen);
  jw.u32("statorRearAgeMs", s.statorRearAgeMs);
  jw.fixed("statorHeatRearKw", (int32_t)s.statorRearKwx100, 2);
  jw.fixed("statorHeatKw",
           (int32_t)(s.statorFrontKwx100 + s.statorRearKwx100), 2);
  jw.boolean("heatingActive", s.heatingActive);
  // Why the engine last switched itself off. The payload is a constant, so a
  // stator stall is the one failure a field report cannot see in lastTxRaw: the
  // frame looks correct on the way out and nothing heats. autoOffReason reads
  // "STATOR_STALL" for exactly that case. This is the ONLY surface of it: the tab
  // shows the reason in the status chip and paints nothing else -
  // no red row and no count of the silence - so a stall is read here.
  jw.string("autoOffReason", preheatAutoOffReasonName(s.autoOffReason));
  // Per-signal telemetry, each value next to the age of the frame it came from.
  // The seven signals live in four different IDs, so a single freshness figure
  // for the card would hide a stale row behind a fresh one.
  jw.boolean("ptAvgSeen", s.avgSeen);
  jw.u32("ptAvgAgeMs", s.avgAgeMs);
  jw.fixed("ptPackAvgC", (int32_t)s.packAvgCx10, 1);
  jw.boolean("ptMaxPackSeen", s.maxPackSeen);
  jw.u32("ptMaxPackAgeMs", s.maxPackAgeMs);
  jw.fixed("ptMaxPackC", (int32_t)s.maxPackCx10, 1);
  jw.boolean("ptFlowReqSeen", s.flowReqSeen);
  jw.u32("ptFlowReqAgeMs", s.flowReqAgeMs);
  jw.fixed("ptFlowReqLpm", (int32_t)s.flowReqLpmX4 * 25, 2);
  jw.boolean("ptCellTargetSeen", s.cellTargetSeen);
  jw.u32("ptCellTargetAgeMs", s.cellTargetAgeMs);
  jw.fixed("ptCellTargetC", (int32_t)s.cellTargetCx4 * 25, 2);
  jw.boolean("ptHpPowerSeen", s.hpPowerSeen);
  jw.u32("ptHpPowerAgeMs", s.hpPowerAgeMs);
  jw.u32("ptHpPowerW", s.hpPowerW);
  jw.boolean("ptPumpSeen", s.pumpSeen);
  jw.u32("ptPumpAgeMs", s.pumpAgeMs);
  jw.u32("ptPumpRpm", s.pumpRpm);
  // 0x321 byte3 VCFRONT_tempAmbient: the car's own outside-air reading. A witness
  // for the strip's AMBIENT cell, measured constant per session in the captures
  // (8.5 C in the reference capture, 11.5 C in a PASSIVE capture).
  jw.boolean("ptAmbientSeen", s.ambientSeen);
  jw.u32("ptAmbientAgeMs", s.ambientAgeMs);
  jw.fixed("ptAmbientC", (int32_t)s.ambientCx10, 1);
  // 0x252 BMS_maxStationaryHeatPower: a permission from the BMS, not a flow.
  jw.boolean("ptHeatLimitSeen", s.heatSeen);
  jw.u32("ptHeatLimitAgeMs", s.heatAgeMs);
  jw.fixed("ptHeatLimitKw", (int32_t)s.heatKwx100, 2);
  // Diagnostics past the contract, for the read-only support card.
  jw.u32("echoCount", s.echoCount);
  jw.u32("latUs", s.latUs);
  jw.u32("lastTxAgeMs", s.lastTxAgeMs);
  jw.u32("maxTxGapMs", s.maxTxGapMs);
  jw.u32("autoOffCount", s.autoOffCount);
  jw.string("lastSkipReason", preheatSkipReasonName(s.lastSkipReason));
  jw.u32("skipDisabled", preheatRuntimeSkipCount(PREHEAT_SKIP_DISABLED));
  jw.u32("skipUnsupported", preheatRuntimeSkipCount(PREHEAT_SKIP_UNSUPPORTED));
  jw.u32("skipBootDelay", preheatRuntimeSkipCount(PREHEAT_SKIP_BOOT_DELAY));
  jw.u32("skipWarmup", preheatRuntimeSkipCount(PREHEAT_SKIP_WARMUP));
  jw.u32("skipBusSilent", preheatRuntimeSkipCount(PREHEAT_SKIP_BUS_SILENT));
  jw.u32("skipNoTripId", preheatRuntimeSkipCount(PREHEAT_SKIP_NO_TRIP_ID));
  // Immediate reassertion, counted per armed session. carConflict is how many of
  // the car's own trip frames disagreed with ours, replyTx how many of them we
  // answered, replyLat* how long that took from the car's frame. heatDrops counts
  // hot->cold edges of the heat witness while transmitting, heatDropsNearCar those
  // within 3 s of a disagreeing car frame - the field verdict on this revision.
  jw.u32("carConflict", s.carConflict);
  jw.u32("replyTx", s.replyTx);
  jw.u32("replyFail", s.replyFail);
  jw.u32("replyLatLastMs", s.replyLatLastMs);
  jw.u32("replyLatMaxMs", s.replyLatMaxMs);
  jw.u32("heatDrops", s.heatDrops);
  jw.u32("heatDropsNearCar", s.heatDropsNearCar);
  // Thermal schematic: the tab's own drawing of the service "Thermal" screen. Each
  // value carries the age of its source frame (UINT32_MAX = never seen); the tab
  // prints a dash for anything older than its window (5 s for the 10 Hz frames,
  // 15 s for the slow ones). C and LPM are x10 fixed point.
  jw.u32("thVitalsAgeMs", s.thVitalsAgeMs);
  jw.u32("thPumpBatRpm", s.thPumpBatRpm);
  jw.u32("thPumpPtRpm", s.thPumpPtRpm);
  jw.u32("thFanRpm", s.thFanRpm);
  // Coolant valve, 0x201 index 1: where it is (0 SERIES, 1 PARALLEL, 2 BLEND,
  // 3 AMBIENT_SOURCE) and what the heat pump asks (2 SERIES_BYPASS, 4 AMBIENT...);
  // thHeatPump from 0x3A1 says Octovalve (true) or the legacy 4-way valve.
  jw.u32("thModeAgeMs", s.thModeAgeMs);
  jw.u32("thValveMode", s.thValveMode);
  jw.u32("thHpReq", s.thHpReq);
  jw.u32("thSysAgeMs", s.thSysAgeMs);
  jw.boolean("thHeatPump", s.thHeatPump);
  jw.u32("thInletsAgeMs", s.thInletsAgeMs);
  jw.fixed("thBatInletC", s.thBatInletCx10, 1);
  jw.fixed("thPtInletC", s.thPtInletCx10, 1);
  jw.u32("thFlowsAgeMs", s.thFlowsAgeMs);
  jw.fixed("thFlowBatLpm", (int32_t)s.thFlowBatLpmX10, 1);
  jw.fixed("thFlowPtLpm", (int32_t)s.thFlowPtLpmX10, 1);
  jw.u32("thPcsAgeMs", s.thPcsAgeMs);
  jw.fixed("thDcdcC", s.thDcdcCx10, 1);
  jw.fixed("thChargerC", s.thChargerCx10, 1);
  jw.u32("thInvFrontAgeMs", s.thInvFrontAgeMs);
  jw.i32("thInvFrontC", s.thInvFrontC);
  jw.u32("thInvRearAgeMs", s.thInvRearAgeMs);
  jw.i32("thInvRearC", s.thInvRearC);
  jw.u32("thApAgeMs", s.thApAgeMs);
  jw.i32("thApC", s.thApC);
  jw.u32("thInfoAgeMs", s.thInfoAgeMs);
  jw.i32("thInfoC", s.thInfoC);
  // True once more answers went out in a second than the car could ever ask for:
  // a loop, and the engine then runs on the 10 Hz frame alone for the session.
  jw.boolean("replyBreaker", s.replyBreaker);
  jw.finish();
  return j;
}

static void httpPreheatStats() {
  server.send(200, "application/json", preheatStatsToJson());
}

// Accepts enabled, targetC, or both. The two are applied in that order's
// reverse on purpose: a request that raises the target and enables in one call
// must not be undone by the auto-shutoff acting on the old target.
static void httpPreheatSet() {
  const bool hasEnabled = server.hasArg("enabled");
  const bool hasTarget = server.hasArg("targetC");
  if (!hasEnabled && !hasTarget) {
    server.send(400, "application/json",
                "{\"ok\":false,\"error\":\"enabled or targetC is required\"}");
    return;
  }
  bool enabled = false;
  if (hasEnabled && !httpBoolArg("enabled", enabled)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid enabled\"}");
    return;
  }
  int32_t targetCx10 = 0;
  if (hasTarget &&
      !httpDecimalTenthsInRange(server.arg("targetC"), PREHEAT_TARGET_MIN_CX10,
                                PREHEAT_TARGET_MAX_CX10, targetCx10)) {
    server.send(400, "application/json",
                "{\"ok\":false,\"error\":\"targetC must be 20.0..50.0\"}");
    return;
  }
  // Turning the engine off is always allowed, so an unsupported profile can
  // still be returned to a safe state.
  if (((hasEnabled && enabled) || hasTarget) &&
      !activeProfilePreheatSupported()) {
    server.send(409, "application/json",
                "{\"ok\":false,\"error\":\"preheat requires the Vehicle/Body CAN\"}");
    return;
  }
  if (hasTarget && !preheatSetTargetCx10(targetCx10)) {
    server.send(500, "application/json",
                "{\"ok\":false,\"error\":\"Settings could not be saved\"}");
    return;
  }
  if (hasEnabled && !preheatSetEnabled(enabled)) {
    server.send(500, "application/json",
                "{\"ok\":false,\"error\":\"Settings could not be saved\"}");
    return;
  }
  server.send(200, "application/json", preheatStatsToJson());
}


static void writeNagHumanV1ConfigJson(JsonWriterArduino &jw,
                                      const ModeHBaseConfigPure &config) {
  jw.raw("tuningEditable", "true");
  jw.fixed("peakMinNm", (int32_t)config.peakMinRaw, 2u);
  jw.fixed("peakMaxNm", (int32_t)config.peakMaxRaw, 2u);
  jw.u32("waitMinMs", (uint32_t)config.waitMinMs);
  jw.u32("waitMaxMs", (uint32_t)config.waitMaxMs);
  jw.u32("refractoryMinMs", (uint32_t)config.refractoryMinMs);
  jw.u32("refractoryMaxMs", (uint32_t)config.refractoryMaxMs);
}

static void writeNagHumanV1StateJson(JsonWriterArduino &jw,
                                     const ModeHBaseStatePure &state,
                                     uint16_t outputRaw,
                                     uint8_t stopBehavior) {
  jw.string("phase", modeHBasePhaseNamePure(state.phase));
  jw.string("motion", modeHBaseMotionNamePure(state.motion));
  jw.string("eventType", modeHBaseEventTypeNamePure(state.event.type));
  jw.fixed("activeEventPeakNm", (int32_t)state.event.peakRaw, 2u);
  jw.u32("eventCount", (uint32_t)state.eventCount);
  jw.fixed("outputNm", (int32_t)outputRaw - 2050, 2u);
  jw.boolean("carrier", state.carrier);
  jw.boolean("stopCarrierActive",
             state.phase == MH_PAUSED_STOPPED &&
                 stopBehavior == H_STOP_STOCK_CARRIER);
}

static String nagHumanProfileStatsToJson() {
  const uint8_t variant = nagHumanVariantSnapshot();
  uint8_t stopBehavior = nagModeHDefaultStopBehaviorPure();
  uint32_t stopCarrierTxOk = 0;
  portENTER_CRITICAL(&nagCfgMux);
  stopBehavior = nagModeHStopBehaviorValidPure(nagCfg.modeHStopBehavior)
      ? nagCfg.modeHStopBehavior : nagModeHDefaultStopBehaviorPure();
  portEXIT_CRITICAL(&nagCfgMux);
  portENTER_CRITICAL(&nagDiagMux);
  stopCarrierTxOk = nagStopCarrierTxOk;
  portEXIT_CRITICAL(&nagDiagMux);
  String j;
  j.reserve(1300);
  JsonWriterArduino jw(j);
  jw.u32("variant", (uint32_t)(variant));
  jw.string("variantCode", nagModeHVariantCodePure(variant));
  jw.string("variantLabel", nagModeHVariantLabelPure(variant));
  jw.u32("stopBehavior", (uint32_t)(stopBehavior));
  jw.string("stopBehaviorName", nagModeHStopBehaviorNamePure(stopBehavior));
  jw.u32("stopCarrierTxOk", stopCarrierTxOk);
{
    const ModeHConfigPure c = modeHRuntimeConfigSnapshot();
    const ModeHStatePure state = modeHRuntimeSnapshot();
    const uint16_t outputRaw = state.base.outputRaw != 0u ? state.base.outputRaw : MODE_H_BASE_TORQUE_CENTER_RAW;
    writeNagHumanV1ConfigJson(jw, c.base);
    jw.fixed("carrierMinNm", (int32_t)c.carrierMinRaw, 2u);
    jw.fixed("carrierMaxNm", (int32_t)c.carrierMaxRaw, 2u);
    jw.u32("hoPolicy", (uint32_t)c.hoPolicy);
    jw.string("hoPolicyName", modeHHandsOnHoPolicyNamePure(c.hoPolicy));
    jw.fixed("ho1ThresholdNm", (int32_t)c.ho1ThresholdRaw, 2u);
    jw.fixed("ho2ThresholdNm", (int32_t)c.ho2ThresholdRaw, 2u);
    jw.raw("negativeBiasPct", "80");
    jw.fixed("stockDeadbandNm", (int32_t)MODE_H_STOCK_DEADBAND_RAW, 2u);
    jw.string("carrierMode", "OPPOSITE_STOCK_PER_RX");
    jw.boolean("visualRescueEnabled", c.visualRescueEnabled);
    jw.u32("visualRescueDelayMs", (uint32_t)c.visualRescueDelayMs);
    jw.boolean("visualRescuePending", state.visualRescuePending);
    jw.u32("visualRescueCount", state.visualRescueCount);
    jw.fixed("carrierSampleNm", (int32_t)state.lastCarrierMagnitudeRaw, 2u);
    jw.boolean("carrierApplied", state.lastCarrierApplied);
    writeNagHumanV1StateJson(jw, state.base, outputRaw, stopBehavior);
  }
  jw.finish();
  return j;
}

static bool httpParseHumanNm(const String &arg, uint16_t &rawOut) {
  String text = arg;
  text.trim();
  return parseUnsignedCentiPure(text.c_str(), rawOut, 10000u);
}

static void httpNagHumanProfileStats() {
  if (!activeProfileNagTorqueSupported()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"NAG unavailable for current topology\"}");
    return;
  }
  server.send(200, "application/json", nagHumanProfileStatsToJson());
}

static void httpNagHumanProfileUpdate() {
  if (!activeProfileNagTorqueSupported()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"NAG unavailable for current topology\"}");
    return;
  }


  auto parse16=[&](const char* name,uint16_t& dst)->bool{
    if(!server.hasArg(name)) return true;
    String v=server.arg(name); char* e=nullptr; long n=strtol(v.c_str(),&e,10);
    if(!e||*e!='\0'||n<0||n>65535) return false;
    dst=(uint16_t)n; return true;
  };

{
    ModeHConfigPure c = modeHRuntimeConfigSnapshot();
    uint16_t peakMinRaw=c.base.peakMinRaw, peakMaxRaw=c.base.peakMaxRaw;
    uint16_t waitMinMs=c.base.waitMinMs, waitMaxMs=c.base.waitMaxMs;
    uint16_t refMinMs=c.base.refractoryMinMs, refMaxMs=c.base.refractoryMaxMs;
    uint16_t carrierMinRaw=c.carrierMinRaw, carrierMaxRaw=c.carrierMaxRaw;
    uint16_t ho1Raw=c.ho1ThresholdRaw, ho2Raw=c.ho2ThresholdRaw;
    uint16_t visualRescueDelayMs=c.visualRescueDelayMs;
    uint8_t hoPolicy=c.hoPolicy;
    bool visualRescueEnabled=c.visualRescueEnabled;
    if (server.hasArg("peakMinNm") && !httpParseHumanNm(server.arg("peakMinNm"), peakMinRaw)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid peakMinNm\"}"); return; }
    if (server.hasArg("peakMaxNm") && !httpParseHumanNm(server.arg("peakMaxNm"), peakMaxRaw)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid peakMaxNm\"}"); return; }
    if (server.hasArg("carrierMinNm") && !httpParseHumanNm(server.arg("carrierMinNm"), carrierMinRaw)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid carrierMinNm\"}"); return; }
    if (server.hasArg("carrierMaxNm") && !httpParseHumanNm(server.arg("carrierMaxNm"), carrierMaxRaw)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid carrierMaxNm\"}"); return; }
    if (server.hasArg("ho1ThresholdNm") && !httpParseHumanNm(server.arg("ho1ThresholdNm"), ho1Raw)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid ho1ThresholdNm\"}"); return; }
    if (server.hasArg("ho2ThresholdNm") && !httpParseHumanNm(server.arg("ho2ThresholdNm"), ho2Raw)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid ho2ThresholdNm\"}"); return; }
    if (!parse16("waitMinMs",waitMinMs)||!parse16("waitMaxMs",waitMaxMs)||!parse16("refractoryMinMs",refMinMs)||!parse16("refractoryMaxMs",refMaxMs)||!parse16("visualRescueDelayMs",visualRescueDelayMs)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid Mode H timing\"}"); return; }
    if (server.hasArg("hoPolicy")) { int v=server.arg("hoPolicy").toInt(); if(v<0||v>255||!modeHHandsOnHoPolicyValidPure((uint8_t)v)){server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid hoPolicy\"}");return;} hoPolicy=(uint8_t)v; }
    if (server.hasArg("visualRescueEnabled") && !httpBoolArg("visualRescueEnabled", visualRescueEnabled)) { server.send(400,"application/json","{\"ok\":false,\"error\":\"invalid visualRescueEnabled\"}"); return; }
    c.base.peakMinRaw=peakMinRaw; c.base.peakMaxRaw=peakMaxRaw;
    c.base.waitMinMs=waitMinMs; c.base.waitMaxMs=waitMaxMs;
    c.base.refractoryMinMs=refMinMs; c.base.refractoryMaxMs=refMaxMs;
    c.base.hoOverridePct=0u; c.carrierMinRaw=carrierMinRaw; c.carrierMaxRaw=carrierMaxRaw;
    c.hoPolicy=hoPolicy; c.ho1ThresholdRaw=ho1Raw; c.ho2ThresholdRaw=ho2Raw;
    c.visualRescueEnabled=visualRescueEnabled; c.visualRescueDelayMs=visualRescueDelayMs;
    if (!modeHConfigValidPure(c)) {
      server.send(400,"application/json","{\"ok\":false,\"error\":\"Rev.4 ranges invalid: peak 1.00..3.00 Nm, carrier 0.10..0.80 Nm, HO thresholds 0.10..3.00 Nm with HO1 <= HO2, wait 0.3..5.0 s, refractory 0.3..2.5 s, rescue delay 0..2.0 s\"}");
      return;
    }
    NagConfig config;
    portENTER_CRITICAL(&nagCfgMux); config = nagCfg; portEXIT_CRITICAL(&nagCfgMux);
    if (!nagCfgPersist(config, c, nagHumanVariant)) {
      server.send(500, "application/json", "{\"ok\":false,\"error\":\"Settings could not be saved\"}"); return;
    }
    (void)modeHRuntimeSetLabTuning(peakMinRaw,peakMaxRaw,waitMinMs,waitMaxMs,refMinMs,refMaxMs,
        carrierMinRaw,carrierMaxRaw,hoPolicy,ho1Raw,ho2Raw,visualRescueEnabled,visualRescueDelayMs);
  }
  server.send(200,"application/json",nagHumanProfileStatsToJson());
}

static void httpNagHumanProfileReset() {
  if (!activeProfileNagTorqueSupported()) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"NAG unavailable for current topology\"}");
    return;
  }
{
    const ModeHConfigPure d = modeHDefaultConfigPure();
    NagConfig config;
    portENTER_CRITICAL(&nagCfgMux); config = nagCfg; portEXIT_CRITICAL(&nagCfgMux);
    if (!nagCfgPersist(config, d, nagHumanVariant)) {
      server.send(500, "application/json", "{\"ok\":false,\"error\":\"Settings could not be saved\"}"); return;
    }
    (void)modeHRuntimeSetLabTuning(d.base.peakMinRaw,d.base.peakMaxRaw,
        d.base.waitMinMs,d.base.waitMaxMs,d.base.refractoryMinMs,d.base.refractoryMaxMs,
        d.carrierMinRaw,d.carrierMaxRaw,d.hoPolicy,d.ho1ThresholdRaw,d.ho2ThresholdRaw,
        d.visualRescueEnabled,d.visualRescueDelayMs);
  }
  server.send(200, "application/json", nagHumanProfileStatsToJson());
}


static void httpVisionControlStats() {
  server.send(200, "application/json", getVisionControlStatsJson());
}

static void httpVisionControlUpdate() {
  if (!visionControlSupported()) {
    server.send(409, "application/json", "{\"error\":\"unsupported-profile\"}"); return;
  }
  const bool hasDisabled = server.hasArg("disabled"), hasBus = server.hasArg("bus");
  if ((!hasDisabled && !hasBus) || server.args() != (int)hasDisabled + (int)hasBus) {
    server.send(400, "application/json", "{\"error\":\"disabled-or-bus-only\"}"); return;
  }
  bool disabled = visionControlRequestDisabled();
  uint8_t bus = visionControlBusSnapshot();
  if (hasDisabled) {
    const String raw = server.arg("disabled");
    if (raw != "0" && raw != "1" && raw != "false" && raw != "true") {
      server.send(400, "application/json", "{\"error\":\"invalid-disabled\"}"); return;
    }
    disabled = httpBoolValue(raw, HttpBoolPolicy::LegacyOneTrue);
  }
  if (hasBus) {
    const String raw = server.arg("bus");
    if (raw != "0" && raw != "1") {
      server.send(400, "application/json", "{\"error\":\"invalid-bus\"}"); return;
    }
    bus = raw == "1" ? 1u : 0u;
  }
  if (!visionControlBusSupported(bus)) {
    server.send(409, "application/json", "{\"error\":\"unsupported-bus\"}"); return;
  }
  if (!visionControlApplySettings(disabled, bus)) {
    server.send(503, "application/json", "{\"error\":\"save-failed\"}"); return;
  }
  server.send(200, "application/json", getVisionControlStatsJson());
}


static String countryOverrideStatsToJson() {
  const uint32_t now = (uint32_t)millis();
  uint8_t mode, mapMode, lastBus, lastPage, lastResult;
  uint16_t lastId;
  uint32_t rx238, rx7ffA, rx7ffB, blocked, txOk, txFail, lastMs;
  bool lastValid;
  uint8_t lastRaw[8];
  portENTER_CRITICAL(&countryOverrideMux);
  mode = countryOverrideMode;
  mapMode = countryOverrideMapMode;
  rx238 = countryOverrideRx238;
  rx7ffA = countryOverrideRx7ffA;
  rx7ffB = countryOverrideRx7ffB;
  blocked = countryOverrideBlocked;
  txOk = countryOverrideTxOk;
  txFail = countryOverrideTxFail;
  lastValid = countryOverrideLastValid;
  lastResult = countryOverrideLastResult;
  lastBus = countryOverrideLastBus;
  lastPage = countryOverrideLastPage;
  lastId = countryOverrideLastId;
  lastMs = countryOverrideLastMs;
  memcpy(lastRaw, countryOverrideLastRaw, sizeof(lastRaw));
  portEXIT_CRITICAL(&countryOverrideMux);

  String s;
  s.reserve(820);
  JsonWriterArduino jw(s);
  jw.boolean("countrySupported",
      vehicleProfileTopologyValid(activeVehicleProfile, activeVehicleTopology));
  jw.i32("countryMode", (int32_t)mode);
  jw.string("countryModeName", mode == COUNTRY_OVERRIDE_US_PURE ? "US" :
      mode == COUNTRY_OVERRIDE_KR_PURE ? "KOREA" :
      mode == COUNTRY_OVERRIDE_NZ_PURE ? "NEW ZEALAND" : "STOCK");
  const bool gate = countryOverrideGateOpen();
  jw.i32("mode", (int32_t)mode);
  jw.string("modeName", mode == 1u ? "US" : mode == 2u ? "KOREA" : mode == 3u ? "NEW ZEALAND" : "STOCK");
  jw.i32("mapMode", (int32_t)mapMode);
  jw.string("mapModeName", mapMode == 1u ? "US" : mapMode == 2u ? "KOREA" : "STOCK");
  jw.boolean("gateAllowed", gate);
  jw.boolean("countryActive", gate && mode != 0u);
  jw.boolean("mapActive", gate && mapMode != 0u);
  jw.string("countryCanAName", activeProfileCanAName());
  jw.string("countryCanBName", activeProfileCanBName());
  jw.boolean("countryGateOpen", countryOverrideGateOpen());
  jw.u32("countryRx238", rx238);
  jw.u32("countryRx7ffA", rx7ffA);
  jw.u32("countryRx7ffB", rx7ffB);
  jw.u32("countryBlocked", blocked);
  jw.u32("countryTxOk", txOk);
  jw.u32("countryTxFail", txFail);
  jw.boolean("countryLastValid", lastValid);
  jw.string("countryLastResult", lastResult == 1u ? "QUEUED" : lastResult == 2u ? "FAILED" : "NONE");
  jw.i32("countryLastBus", (int32_t)lastBus);
  jw.i32("countryLastId", (int32_t)lastId);
  jw.i32("countryLastPage", lastValid && lastPage != 0xFFu ? (int32_t)lastPage : -1);
  jw.u32("countryLastAgeMs", !lastValid || lastMs == 0 ? 999999UL : (uint32_t)(now - lastMs));
  jw.string("countryLastRaw", lastValid ? canFrameHexArduino(lastRaw, 8) : String());
  jw.finish();
  return s;
}

static void httpCountryOverrideStats() {
  server.send(200, "application/json", countryOverrideStatsToJson());
}

static void httpCountryOverrideUpdate() {
  if (!vehicleProfileTopologyValid(activeVehicleProfile, activeVehicleTopology)) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"Invalid vehicle topology\"}"); return;
  }
  const bool hasCountry = server.hasArg("countryMode"), hasLegacy = server.hasArg("mode");
  const bool hasMap = server.hasArg("mapMode");
  if ((!hasCountry && !hasLegacy && !hasMap) || (hasCountry && hasLegacy)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"countryMode or mapMode required\"}"); return;
  }
  uint8_t country = countryOverrideModeSnapshot(), map = countryOverrideMapModeSnapshot();
  if (hasCountry || hasLegacy) {
    const String arg = server.arg(hasCountry ? "countryMode" : "mode");
    if (arg != "0" && arg != "1" && arg != "2" && arg != "3") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid countryMode\"}"); return;
    }
    country = (uint8_t)arg.toInt();
  }
  if (hasMap) {
    const String arg = server.arg("mapMode");
    if (arg != "0" && arg != "1" && arg != "2") {
      server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid mapMode\"}"); return;
    }
    map = (uint8_t)arg.toInt();
  }
  if (!countryOverrideApplySelection(country, map)) {
    server.send(503, "application/json", "{\"ok\":false,\"error\":\"settings save failed\"}"); return;
  }
  server.send(200, "application/json", countryOverrideStatsToJson());
}


// Adaptive dashboard snapshots. These serializers are display-only consumers:
// they never change CAN state, injection decisions, BLE behavior, or recovery state.
// HOME uses one request at the selected 250/500/1000 ms rate and conditionally
// includes slow/on-demand groups so HTTP requests never overlap just to refresh UI.
static String homeFastSnapshotToJson() {
  const uint32_t now = (uint32_t)millis();

  bool apActive, noaRaw, dasValid;
  uint8_t dasState4;
  ApDisplayHoldPure apDisplayHoldLocal;
  portENTER_CRITICAL(&stateMux);
  apActive = gateAPActive;
  noaRaw = gateNOAActive;
  dasValid = dasAutopilotStateValid;
  dasState4 = dasAutopilotState4;
  apDisplayHoldLocal = apDisplayHold;
  portEXIT_CRITICAL(&stateMux);
  const bool canReinitializing = canSubsystemBusy;
  const ApDisplayValuePure apDisplay = apDisplayResolvePure(
      apDisplayHoldLocal, dasValid, dasState4, canReinitializing, now);

  NagContext nagHomeCtx;
  portENTER_CRITICAL(&nagCtxMux); nagHomeCtx = nagCtx; portEXIT_CRITICAL(&nagCtxMux);
  bool nagPauseZero;
  uint8_t nagModeHome;
  uint8_t nagStopBehaviorHome;
  portENTER_CRITICAL(&nagCfgMux);
  nagPauseZero = nagCfg.pauseAtZeroSpeed;
  nagModeHome = nagCfg.mode;
  nagStopBehaviorHome = nagModeHStopBehaviorValidPure(nagCfg.modeHStopBehavior)
      ? nagCfg.modeHStopBehavior : nagModeHDefaultStopBehaviorPure();
  portEXIT_CRITICAL(&nagCfgMux);
  const uint32_t nagSpeedAge = nagHomeCtx.lastVehicleSpeedMs ? (uint32_t)(now - nagHomeCtx.lastVehicleSpeedMs) : 999999UL;
  const bool nagSpeedFresh = nagHomeCtx.vehicleSpeedValid && nagHomeCtx.lastVehicleSpeedMs != 0 && nagSpeedAge <= NAG_SPEED_FRESH_MS;
  bool nagHumanPaused = false;
  if (nagModeHome == MODE_H) {
    nagHumanPaused = modeHRuntimeSnapshot().base.phase == MH_PAUSED_STOPPED;
  }
  const bool nagStoppedGate = nagPauseAtZeroBlocksPure(nagPauseZero, nagHomeCtx.vehicleSpeedValid, nagSpeedFresh, nagHomeCtx.vehicleSpeedRaw) || nagHumanPaused;
  const bool nagStopCarrierActive = nagModeHome == MODE_H && nagHumanPaused && nagStopBehaviorHome == H_STOP_STOCK_CARRIER;

  const CanTrafficUiSnapshot traffic = canTrafficUiSnapshot();
  twai_status_info_t twaiHome = {};
  const bool twaiHomeOk = twai_get_status_info(&twaiHome) == ESP_OK;

  String j; j.reserve(820);
  JsonWriterArduino jw(j);
  jw.beginObject("nag");
  jw.fixed("torque", (int32_t)nagRealTorqueCenti, 2u);
  jw.u32("handsOnState", nagHomeCtx.handsOnState);
  jw.boolean("stoppedGate", nagStoppedGate);
  jw.boolean("stopCarrierActive", nagStopCarrierActive);
  jw.boolean("apActive", dasValid && apActive);
  jw.i32("canAState", (int32_t)mcpState);
  jw.endObject();
  jw.beginObject("ap");
  jw.boolean("noaActive", dasValid && noaRaw);
  jw.boolean("dasStateValid", dasValid);
  jw.u32("dasState", dasState4);
  jw.boolean("displayStateValid", apDisplay.valid);
  jw.u32("displayState", apDisplay.state);
  jw.boolean("canReinitializing", canReinitializing);
  jw.endObject();
  jw.beginObject("summon");
  jw.i32("canState", twaiHomeOk ? (int32_t)twaiHome.state : -1);
  jw.string("canStateName", twaiHomeOk ? twaiStateName(twaiHome.state) : "UNAVAILABLE");
  jw.endObject();
  jw.beginObject("cantraffic");
  jw.boolean("mcpTrafficSeen", traffic.mcpSeen);
  jw.boolean("mcpTrafficOnline", traffic.mcpOnline);
  jw.u32("mcpTrafficAgeMs", traffic.mcpAgeMs);
  jw.boolean("twaiTrafficSeen", traffic.twaiSeen);
  jw.boolean("twaiTrafficOnline", traffic.twaiOnline);
  jw.u32("twaiTrafficAgeMs", traffic.twaiAgeMs);
  jw.endObject();
  jw.finish();
  return j;
}

static String settingsLiteSnapshotToJson() {
  String j; j.reserve(80);
  JsonWriterArduino jw(j);
  jw.beginObject("system");
  jw.string("fwVersion", FW_VERSION);
  jw.endObject();
  jw.finish();
  return j;
}

static const char *gearRawName(uint8_t raw) {
  switch (raw) {
    case TESLA_GEAR_P: return "P";
    case TESLA_GEAR_R: return "R";
    case TESLA_GEAR_N: return "N";
    case TESLA_GEAR_D: return "D";
    default: return "UNKNOWN";
  }
}

static String labLiteSnapshotToJson() {
  const uint32_t now = (uint32_t)millis();
  uint8_t dasState4;
  bool dasStateValid;
  uint32_t dasLast;
  portENTER_CRITICAL(&stateMux);
  dasState4 = dasAutopilotState4;
  dasStateValid = dasAutopilotStateValid;
  dasLast = lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);
  uint8_t gearRaw = TESLA_GEAR_INVALID;
  portENTER_CRITICAL(&stateMux);
  const bool gearValid = summonFreshGearRawLocked(now, gearRaw);
  portEXIT_CRITICAL(&stateMux);
  bool dmsNagEnabled, dmsStockValidLocal, dmsTxValid;
  uint8_t dmsStockBit43Local;
  dmsNagEnabled = driverMonitoringControlSnapshot();
  portENTER_CRITICAL(&dmsMux);
  dmsStockValidLocal = dmsStockValid;
  dmsTxValid = dmsLastTxValid;
  dmsStockBit43Local = dmsStockBit43;
  portEXIT_CRITICAL(&dmsMux);

  ResearchCaptureLatest lane239 = {};
  ResearchCaptureLatest alc399 = {};
  portENTER_CRITICAL(&researchCaptureMux);
  if (researchCaptureLatest) {
    lane239 = researchCaptureLatest[researchCaptureStateIndex(RESEARCH_CAPTURE_BUS_PARTY, 0x239)];
    alc399 = researchCaptureLatest[researchCaptureStateIndex(RESEARCH_CAPTURE_BUS_PARTY, 0x399)];
  }
  portEXIT_CRITICAL(&researchCaptureMux);

  const bool alcValid = alc399.valid && alc399.dlc >= 7;
  const DasLane239Decoded laneDecoded = dasLane239DecodePure(lane239.data, lane239.dlc);
  const uint8_t alcRaw = alcValid ? das399ReadAlcPure(alc399.data, alc399.dlc) : 0xFF;
  const uint32_t laneAge = lane239.valid ? (uint32_t)(now - lane239.lastSeenMs) : 999999UL;
  const uint32_t alcAge = alc399.valid ? (uint32_t)(now - alc399.lastSeenMs) : 999999UL;

  String j; j.reserve(680);
  JsonWriterArduino jw(j);
  jw.beginObject("dmsNag");
  jw.boolean("supported", activeProfileDmsNagSupported());
  jw.boolean("enabled", dmsNagEnabled);
  jw.boolean("active", dmsControlActive());
  jw.boolean("stockValid", dmsStockValidLocal);
  jw.u32("stockBit43", dmsStockBit43Local);
  // A successful DMS clone always carries bit43 = 0.
  jw.boolean("txValid", dmsTxValid);
  jw.u32("txBit43", 0u);
  jw.endObject();
  jw.beginObject("alc");
  jw.u32("dasState", dasState4);
  jw.boolean("dasStateValid", dasStateValid);
  jw.u32("dasAgeMs", dasLast ? now - dasLast : 999999UL);
  jw.string("gearName", gearValid ? gearRawName(gearRaw) : "UNKNOWN");
  jw.boolean("alcValid", alcValid);
  jw.u32("alcRaw", alcRaw);
  jw.u32("alcAgeMs", alcAge);
  jw.boolean("lane239Valid", laneDecoded.valid);
  jw.u32("lane239AgeMs", laneAge);
  jw.u32("leftLaneExists", laneDecoded.valid ? (laneDecoded.leftLaneExists ? 1u : 0u) : 255u);
  jw.u32("rightLaneExists", laneDecoded.valid ? (laneDecoded.rightLaneExists ? 1u : 0u) : 255u);
  jw.u32("leftLineUsageRaw", laneDecoded.valid ? laneDecoded.leftLineUsage : 255u);
  jw.u32("rightLineUsageRaw", laneDecoded.valid ? laneDecoded.rightLineUsage : 255u);
  jw.u32("leftForkRaw", laneDecoded.valid ? laneDecoded.leftFork : 255u);
  jw.u32("rightForkRaw", laneDecoded.valid ? laneDecoded.rightFork : 255u);
  jw.endObject();
  jw.finish();
  return j;
}

static bool snapshotGroupRequested(const String &groups, const char *name) {
  if (!name || !name[0]) return false;
  if (groups == "all") return true;
  const int len = (int)groups.length();
  const int nameLen = (int)strlen(name);
  int pos = 0;
  while ((pos = groups.indexOf(name, pos)) >= 0) {
    const int end = pos + nameLen;
    const bool leftOk = (pos == 0) || groups.charAt(pos - 1) == ',';
    const bool rightOk = (end == len) || groups.charAt(end) == ',';
    if (leftOk && rightOk) return true;
    pos = end;
  }
  return false;
}

static void snapshotSendGroup(bool &first, const char *name, const String &payload) {
  if (!first) server.sendContent(",");
  server.sendContent("\"");
  server.sendContent(name);
  server.sendContent("\":");
  server.sendContent(payload);
  first = false;
}

using SnapshotJsonBuilder = String (*)();
struct SnapshotGroupSpec {
  const char *name;
  SnapshotJsonBuilder build;
};

static const SnapshotGroupSpec SNAPSHOT_GROUP_SPECS[] = {
  {"nag", nagStatsToJson},
  {"das", dasTelemetryStatsToJson},
  {"summon", summonStatsToJson},
  {"system", systemStatsToJson},
  {"cantraffic", canTrafficStatsToJson},
  {"researchcapture", researchCaptureStatsToJson},
};
static constexpr size_t SNAPSHOT_GROUP_SPEC_COUNT = sizeof(SNAPSHOT_GROUP_SPECS) / sizeof(SNAPSHOT_GROUP_SPECS[0]);

static void httpSnapshot() {
  String groups;
  groups.reserve(80);
  groups = server.hasArg("groups") ? server.arg("groups") : "home";
  if (groups == "home-fast") {
    server.sendHeader("Cache-Control", "no-store");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "application/json", "");
    server.sendContent("{\"fast\":");
    server.sendContent(homeFastSnapshotToJson());
    server.sendContent("}");
    server.sendContent("");
    return;
  }
  if (groups == "lab-lite") {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", labLiteSnapshotToJson());
    return;
  }
  if (groups == "settings-lite") {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", settingsLiteSnapshotToJson());
    return;
  }
  if (groups == "heartbeat") {
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", "{\"ok\":true}");
    return;
  }
  if (groups == "home") groups = "nag,summon,cantraffic";
  else if (groups == "lab") groups = "researchcapture";
  else if (groups == "settings") groups = "system";

  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");
  server.sendContent("{");
  bool first = true;
  for (size_t i = 0; i < SNAPSHOT_GROUP_SPEC_COUNT; ++i) {
    const SnapshotGroupSpec &spec = SNAPSHOT_GROUP_SPECS[i];
    if (snapshotGroupRequested(groups, spec.name)) snapshotSendGroup(first, spec.name, spec.build());
  }
  server.sendContent("}");
  server.sendContent("");
}

// Reset only diagnostic/session counters. No NVS/configuration, live feature state,
// CAN liveness timestamps, or mcpRxCount warmup state is modified.
static bool resetRuntimeStats() {
  const bool durableCleared = canBusOffPersistenceClear();
  if (!durableCleared) return false;
  nagRxFrames = 0;
  nagEchoCount = 0;
  mcpTxOk = 0;
  mcpTxFail = 0;
  mcpRxOverflowReset();
  nagEchoLatUs = 0;
  portENTER_CRITICAL(&nagDiagMux);
  nagTxOk=nagTxFail=0; nagSkipDisabled=nagSkipBootDelay=nagSkipWarmup=nagSkipSelfFrame=0;
  nagSkipHandsOn=nagSkipApInvalid=nagSkipApInactive=nagSkipDecision=nagSkipStopped=nagSkipSpeedStale=nagStopCarrierTxOk=0;
  nagBlockMutex=nagBlockMcpNotReady=nagBlockEpoch=nagBlockFreshMask=nagBlockInvalidMsg=nagSendError=0;
  nagLastTxOkMs=nagMaxTxGapMs=nagSessionTxOk=0; nagSessionStartMs=0;
  nagLastSkipReason=NAG_SKIP_NONE; nagLastSkipMs=0; nagLastTxBlockReason=MCP_TX_OK; nagLastTxBlockMs=0;
  portEXIT_CRITICAL(&nagDiagMux);

  portENTER_CRITICAL(&stateMux);
  sumTxOk = 0;
  sumTxFail = 0;
  sumRx280 = 0;
  sumRx390 = 0;
  sumRx921 = 0;
  sumRx1016 = 0;
  summonConfirmedGearTransitions = 0;
  portEXIT_CRITICAL(&stateMux);

  portENTER_CRITICAL(&dmsMux);
  dmsTxOk = dmsTxFail = 0;
  portEXIT_CRITICAL(&dmsMux);
  tsl9InputResetCounters();
  portENTER_CRITICAL(&turnIntentMux);
  visualDebugRxCount = 0;
  portEXIT_CRITICAL(&turnIntentMux);

  portENTER_CRITICAL(&countryOverrideMux);
  countryOverrideRx238 = 0;
  countryOverrideRx7ffA = countryOverrideRx7ffB = 0;
  countryOverrideBlocked = 0;
  countryOverrideTxOk = countryOverrideTxFail = 0;
  countryOverrideLastValid = false;
  countryOverrideLastResult = 0;
  countryOverrideLastMs = 0;
  portEXIT_CRITICAL(&countryOverrideMux);


  twaiReadQueueStatus();
  twaiTxQueueMax = twaiTxQueueNow;
  twaiRxQueueMax = twaiRxQueueNow;
  twaiNonSummonShed = 0;
  twaiParkSoftShed = 0;
  twaiReadyShed = 0;
  twaiActiveShed = 0;

  portENTER_CRITICAL(&canRecoveryMux);
  canHardReinitCount = 0;
  canHardReinitFailCount = 0;
  canRecoverySleepCount = 0;
  canRecoveryWakeCount = 0;
  canLastHardReinitReason = CAN_SUP_NONE;
  canPendingHardDiagReason = CAN_REC_NONE;
  canLastHardDiagReason = CAN_REC_NONE;
  canTaskHeartbeatLastCause = CAN_TASK_HEARTBEAT_NONE;
  canTaskHeartbeatLastAgeAms = 0;
  canTaskHeartbeatLastAgeBms = 0;
  canTaskHeartbeatTimeoutCountA = 0;
  canTaskHeartbeatTimeoutCountB = 0;
  canTaskHeartbeatTimeoutCountBoth = 0;
  canTaskHeartbeatLastSnapshotA = {};
  canTaskHeartbeatLastSnapshotB = {};
  canTwaiBusOffCount = 0;
  canTwaiStoppedCount = 0;
  canTwaiLocalRecoveryStartCount = 0;
  canTwaiRecoveryStartFailCount = 0;
  canTwaiRestartOkCount = 0;
  canTwaiRestartFailCount = 0;
  canTwaiLastEventReason = CAN_REC_NONE;
  canTwaiLastEventMs = 0;
  canBLastRxGapMs = 0;
  canBMaxRxGapMs = 0;
  canTwaiLastBusOffSnapshot = {};
  canTwaiErrorAlertWindow = {};
  canTwaiBusOffAlertEvidence = {};
  portEXIT_CRITICAL(&canRecoveryMux);
  canTaskDiagnosticsResetPure(canTaskMcpDiagnostics);
  canTaskDiagnosticsResetPure(canTaskTwaiDiagnostics);
  canARxDiagnosticsResetPure(canARxDiagnostics);
  canATraceReset();
  canBTraceReset();

  runtimeStatsResetCount++;
  runtimeStatsLastResetMs = (uint32_t)millis();
  return true;
}

static void httpResetRuntimeStats() {
  if (!resetRuntimeStats()) {
    server.send(500, "application/json",
                "{\"ok\":false,\"error\":\"bus-off-persistence-clear-failed\"}");
    return;
  }
  server.send(200, "application/json", "{\"ok\":true,\"action\":\"runtime-stats-reset\"}");
}

static void webTask(void *arg) {
  T2CAN_SERIAL_PRINTLN("WiFi: Starting AP...");
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  delay(100);
  String ssid, password;
  wifiApLoadConfig(ssid, password);
  while (!wifiApActivate(ssid, password, true)) {
    T2CAN_SERIAL_PRINTLN("WiFi: Failed to start AP, retrying...");
    vTaskDelay(pdMS_TO_TICKS(3000));
  }
#if T2CAN_SERIAL_DIAGNOSTICS
  IPAddress ip = WiFi.softAPIP();
#endif
  bootCaptureMarkOnce(&bootCapWifiReadyMs);
#if T2CAN_SERIAL_DIAGNOSTICS
  T2CAN_SERIAL_PRINTF("AP: SSID=%s IP=%s\n", wifiApActiveSsid.c_str(), ip.toString().c_str());
#endif

  server.on("/", HTTP_GET, httpRoot);
  server.on("/apple-touch-icon.png", HTTP_GET, httpAppleTouchIcon);
  server.on("/fonts/geist-lab.woff2", HTTP_GET, httpLabGeistFont);
  server.on("/fonts/geist-mono-lab.woff2", HTTP_GET, httpLabGeistMonoFont);
  server.on("/api/profile/status", HTTP_GET, httpProfileStatus);
  server.on("/api/profile/select", HTTP_POST, httpProfileSelect);
  server.on("/api/system/factory-reset", HTTP_POST, httpFactoryReset);
  server.on("/api/system/reboot", HTTP_POST, httpRebootT2Can);
  server.on("/api/wifi/status", HTTP_GET, httpWifiStatus);
  server.on("/api/wifi/apply", HTTP_POST, httpWifiApply);
  server.on("/api/ota/status", HTTP_GET, httpOtaStatus);
  server.on("/update", HTTP_POST, httpOtaFinish, httpOtaUpload);

  if (!vehicleProfileSetupMode && !vehicleProfileNvsError) {
    server.on("/api/snapshot", HTTP_GET, httpSnapshot);
    if (activeProfileNagSupported()) {
      server.on("/api/nag/config", HTTP_GET, httpNagConfig);
      server.on("/api/nag/stats", HTTP_GET, httpNagStats);
      server.on("/api/nag/mode", HTTP_POST, httpNagSetMode);
    server.on("/api/nag/h-variant", HTTP_POST, httpNagSetHumanVariant);
      server.on("/api/nag/update", HTTP_POST, httpNagUpdate);
      server.on("/api/nag/reset", HTTP_POST, httpNagReset);
    }
    server.on("/api/driver-monitoring/config", HTTP_GET,
              httpDriverMonitoringControlConfig);
    server.on("/api/driver-monitoring/config", HTTP_POST,
              httpDriverMonitoringControlUpdate);
    server.on("/api/isa-suppression/config", HTTP_GET,
              httpIsaSuppressionControlConfig);
    server.on("/api/isa-suppression/config", HTTP_POST,
              httpIsaSuppressionControlUpdate);
    server.on("/api/summon/stats", HTTP_GET, httpSummonStats);
    server.on("/api/features/lab", HTTP_POST, httpFeatureLab);
    server.on("/api/features/status", HTTP_GET, httpFeatureStatus);
    server.on("/api/features/preheat", HTTP_POST, httpFeaturePreheat);
    server.on("/api/preheat/stats", HTTP_GET, httpPreheatStats);
    server.on("/api/preheat/set", HTTP_POST, httpPreheatSet);
    server.on("/api/das/stats", HTTP_GET, httpDasTelemetryStats);
    server.on("/api/turn/stats", HTTP_GET, httpTurnStats);
    server.on("/api/nag/h-profile/stats", HTTP_GET, httpNagHumanProfileStats);
    server.on("/api/nag/h-profile/update", HTTP_POST, httpNagHumanProfileUpdate);
    server.on("/api/nag/h-profile/reset", HTTP_POST, httpNagHumanProfileReset);
    server.on("/api/vision-control/stats", HTTP_GET, httpVisionControlStats);
    server.on("/api/vision-control/update", HTTP_POST, httpVisionControlUpdate);
    server.on("/api/lab/vision-control/stats", HTTP_GET, httpVisionControlStats);
    server.on("/api/lab/vision-control/update", HTTP_POST, httpVisionControlUpdate);
    server.on("/api/country/stats", HTTP_GET, httpCountryOverrideStats);
    server.on("/api/country/update", HTTP_POST, httpCountryOverrideUpdate);
    server.on("/api/lab/country/stats", HTTP_GET, httpCountryOverrideStats);
    server.on("/api/lab/country/update", HTTP_POST, httpCountryOverrideUpdate);
    server.on("/api/researchcapture/stats", HTTP_GET, httpResearchCaptureStats);
    server.on("/api/researchcapture/start", HTTP_POST, httpResearchCaptureStart);
    server.on("/api/researchcapture/labels", HTTP_POST, httpResearchCaptureLabels);
    server.on("/api/researchcapture/config", HTTP_POST, httpResearchCaptureConfig);
    server.on("/api/researchcapture/mode", HTTP_POST, httpResearchCaptureMode);
    server.on("/api/researchcapture/reset", HTTP_POST, httpResearchCaptureReset);
    server.on("/api/researchcapture/log.csv", HTTP_GET, httpResearchCaptureCsv);
    server.on("/api/drivermonitor/stats", HTTP_GET, httpDriverMonitorStats);
    server.on("/api/drivermonitor/start", HTTP_POST, httpDriverMonitorStart);
    server.on("/api/drivermonitor/reset", HTTP_POST, httpDriverMonitorReset);
    server.on("/api/drivermonitor/log.csv", HTTP_GET, httpDriverMonitorCsv);
    server.on("/api/system/stats", HTTP_GET, httpSystemStats);
    server.on("/api/system/boot-capture.csv", HTTP_GET, httpBootCaptureCsv);
    server.on("/api/system/cana-tx.csv", HTTP_GET, httpCanATxTraceCsv);
    server.on("/api/system/canb-tx.csv", HTTP_GET, httpCanBTxTraceCsv);
    server.on("/api/system/reset-stats", HTTP_POST, httpResetRuntimeStats);
    server.on("/api/system/reinit-can", HTTP_POST, httpCanHardReinit);
    server.on("/api/system/reset-settings", HTTP_POST, httpResetFirmwareSettings);
  }
  server.begin();

  for (;;) {
    server.handleClient();
    webBeat++;
    vTaskDelay(1);
  }
}
