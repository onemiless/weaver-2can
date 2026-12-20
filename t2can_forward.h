#pragma once

// Explicit prototypes for functions implemented in included module headers.
// This removes dependence on Arduino's .ino auto-prototype generator.
struct NagConfig;
struct NagContext;

static inline uint16_t nagModeCNextRawPure(uint16_t previousRaw, uint16_t &seed);
static inline void canTxBarrierMarkFreshPure(CanTxBarrierState &state, uint8_t busBit);
static inline bool canTxBarrierAllowsPure(const CanTxBarrierState &state, uint32_t expectedEpoch);
static inline void canRxObserve(uint8_t bus, uint32_t frameNow);
static inline uint32_t canRxTotal();
static inline uint32_t bootCaptureNowMs();
static void bootCaptureMarkOnce(volatile uint32_t *slot);
static void bootCaptureObservePartyFrame(uint16_t id, uint8_t dlc, const uint8_t *data);
static void bootCaptureObserveVhFrame(uint32_t id, uint8_t dlc);
static int8_t bootCaptureHardStart(uint8_t reason);
static void bootCaptureHardFinish(int8_t idx, bool success);
static const char* resetReasonName(esp_reset_reason_t r);
static uint32_t canTxEpochSnapshot();
static void canTxMarkFresh(uint8_t busBit);
static esp_err_t canTxTwaiTransmitTagged(const twai_message_t *msg,
                                         uint32_t expectedEpoch,
                                         uint8_t traceSource);
static esp_err_t canTxTwaiTransmitWithMaskTagged(
    const twai_message_t *msg, uint32_t expectedEpoch,
    uint8_t requiredFreshMask, uint8_t traceSource);
static uint32_t canTxCancellationGenerationSnapshot(
    const volatile uint32_t *generation);
static void canTxCancellationGenerationAdvance(
    volatile uint32_t *generation);
static esp_err_t canTxTwaiTransmitWithMaskTaggedGuarded(
    const twai_message_t *msg, uint32_t expectedEpoch,
    uint8_t requiredFreshMask, uint8_t traceSource,
    const volatile uint32_t *generation, uint32_t expectedGeneration);
static esp_err_t canTxTwaiTransmit(const twai_message_t *msg, uint32_t expectedEpoch);
static esp_err_t canTxTwaiTransmitValidated(
    twai_message_t *msg, uint32_t expectedEpoch, uint8_t requiredFreshMask,
    bool (*validate)(twai_message_t *, void *), void *context);
static bool canTxMcpSendTagged(const struct can_frame *msg,
                               uint32_t expectedEpoch, uint8_t traceSource,
                               MCP2515::ERROR &errOut,
                               McpTxResultReason *reasonOut = nullptr);
static bool canTxMcpSendTaggedGuarded(
    const struct can_frame *msg, uint32_t expectedEpoch, uint8_t traceSource,
    const volatile uint32_t *generation, uint32_t expectedGeneration,
    MCP2515::ERROR &errOut, McpTxResultReason *reasonOut = nullptr);
static bool canTxMcpSend(const struct can_frame *msg, uint32_t expectedEpoch, MCP2515::ERROR &errOut,
                         McpTxResultReason *reasonOut = nullptr);
static void nagClampTorque(uint8_t& b2, uint8_t& b3);
static void nagCfgSetCommonDefaults(NagConfig& c);
static void nagCfgDefaultsModeA(NagConfig& c);
static void nagCfgDefaultsModeB(NagConfig& c);
static void nagCfgDefaultsModeC(NagConfig& c);
static void nagCfgDefaultsModeH(NagConfig& c);
static void nagCfgClampAll(NagConfig& c);
static bool nagCfgApplyActiveProfilePolicy(NagConfig& c, bool disableIfFallback);
static void nagCfgLoad();
static bool nagCfgSave();
static bool nagDecideInjection(uint8_t dlc, uint8_t& out_b2, uint8_t& out_b3, bool& out_setHo);
static void nagExactEchoReset();
static void nagHumanRuntimeReset(bool reseed);
static uint8_t nagHumanVariantSnapshot();
static void nagHumanRuntimeSetVariant(uint8_t variant);
static ModeHBaseStepResultPure nagHumanRuntimeStep(uint32_t nowMs, uint16_t sourceRaw,
                                                    bool runAllowed, bool speedValid,
                                                    bool speedFresh, uint16_t speedRaw);
static void nagHumanRuntimeApTransition(bool apActive, bool wasApActive);
static void nagUpdateSteering(const uint8_t* data, uint8_t dlc);
static void nagProcessMcpFrame(const struct can_frame& rxf);
static inline uint8_t readMuxID(const uint8_t *data);

enum T2CanBusId : uint8_t {
  T2CAN_BUS_PARTY = 0,
  T2CAN_BUS_VH = 1
};
static inline bool getBit(const uint8_t *data, int bit);
static inline void setBit(uint8_t *data, int bit, bool val);
static inline uint8_t readVehicleGear(const uint8_t *data);
static inline int gearState(uint8_t gear);
static inline uint8_t readDASState4(const uint8_t *data);
static inline uint8_t readDASAutoLaneChangeState(const uint8_t *data);
static bool researchCaptureInit();
static const char *researchCaptureLabelSlotName(uint8_t slot);
static bool researchCaptureRequest(uint8_t labelSlot);
static bool researchCaptureSetMode(uint8_t mode);
static void researchCaptureObserveParty(uint16_t id, uint8_t dlc, const uint8_t *data);
static void researchCaptureObserveVh(uint16_t id, uint8_t dlc, const uint8_t *data);
static void researchCaptureObserveTxVh(uint16_t id, uint8_t dlc, const uint8_t *data, bool txOk);
static void researchCaptureTick(uint32_t now);
static void researchCaptureReset();
static String researchCaptureStatsToJson();
static bool httpRequireLab();
static void httpResearchCaptureStats();
static void httpResearchCaptureStart();
static void httpResearchCaptureLabels();
static void httpResearchCaptureReset();
static void httpResearchCaptureCsv();
static const char *alcStateName(uint8_t v);
static const char* twaiStateName(int state);
static SummonRoutePure activeSummonRoute();
static void refreshSummonState();
static bool twaiReadQueueStatus(twai_status_info_t *out);
static bool twaiNonSummonAdmissionOpen();
static uint8_t canPhysicalFreshMaskNow(uint32_t now);
static esp_err_t canTxTwaiTransmitWithMask(const twai_message_t *msg, uint32_t expectedEpoch, uint8_t requiredFreshMask);
static inline uint32_t readBitsLE(const uint8_t *data, int startBit, int len);
static inline void writeBitsLE(uint8_t *data, int startBit, int len, uint32_t value);
static void tsl9InputObserveCanA(const struct can_frame &incoming);
static void tsl9InputObserveCanB(const twai_message_t &incoming);
static void tsl9InputServiceCanA();
static void tsl9InputServiceCanB();
static void tsl9InputRequestCancel(Tsl9InputFailurePure reason,
                                   bool invalidateTemplates = false);
static void tsl9InputHardResetAfterQuiesce(bool resetCounters = false);
static void tsl9InputResetCounters();
static bool tsl9InputQuiesceForConfig();
static bool nagApInjectionGateOpen();
static void nagApGateSnapshot(bool &validOut, bool &activeOut);
static void handle280(const uint8_t *data);
static void handle390(const uint8_t *data);
static void handle921(const uint8_t *data, uint8_t dlc);
static void handle1016(const uint8_t *data, uint8_t dlc);
static void featureCfgLoad();
static bool featureCfgSave();
static bool featureCfgPersistLab(bool enabled);
static bool countryOverrideSetLabEnabledWithBarrier(bool enabled, bool persist = false);
static bool isaSuppressionControlSnapshot();
static void isaSuppressionControlSnapshot(bool &enabledOut,
                                          uint32_t &generationOut);
static void countryOverrideCfgLoad();
static String nagCfgToJson();
static String nagStatsToJson();
static String summonStatsToJson();
static String dasTelemetryStatsToJson();
static String systemStatsToJson();
static const char* bootCaptureHardReasonName(uint8_t reason);
static void bootCaptureAppendEvent(String &out, const char *event, uint32_t t, const String &detail);
static String bootCaptureToCsv();
static void httpBootCaptureCsv();
static void httpOtaUpload();
static void httpOtaFinish();
static void httpSystemStats();
static void httpCanHardReinit();
static void httpRebootT2Can();
static void httpRoot();
static void httpNagConfig();
static void httpNagStats();
static void httpNagSetMode();
static void httpNagUpdate();
static void httpNagReset();
static void httpSummonStats();
static void httpDasTelemetryStats();
static bool resetRuntimeStats();
static void httpResetRuntimeStats();
static void webTask(void *arg);
static void invalidateCanTxStateForCanARecovery();
static void invalidateCanTxStateForCanBRecovery();
static void invalidateCanTxStateForFullRecovery();
static bool mcpInitChecked();
static bool mcpReinit();
static void canTaskMcp(void* arg);
static void canTaskTwai(void* arg);
static inline bool recoveryFresh(uint32_t now, uint32_t ts, uint32_t timeoutMs);
static void requestCanSubsystemRestart(uint8_t reason, uint8_t diagReason);
static bool recoveryMcpColdInit();
static bool recoveryTwaiInstallFresh();
static bool recoveryTwaiFullReinit();
static void recoveryStopCanTasks();
static bool recoveryStartCanTasks();
static bool recoveryHardReinitialize(uint8_t reason, uint8_t diagReason);
static void canSupervisorTask(void* arg);

static bool prepareCanForMaintenance();
static void restartT2CanSafely();

