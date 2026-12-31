from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CORE = (ROOT / "can_core.h").read_text(encoding="utf-8")
RUNTIME = (ROOT / "can_runtime.h").read_text(encoding="utf-8")
API = (ROOT / "web_api.h").read_text(encoding="utf-8")
PERSISTENCE = (ROOT / "can_busoff_persistence.h").read_text(encoding="utf-8")
PURE = (ROOT / "can_busoff_persistence_pure.h").read_text(encoding="utf-8")


assert "struct CanTwaiErrorAlertWindow" in CORE
assert "struct CanTwaiBusOffAlertEvidence" in CORE

handler_start = RUNTIME.index("static void canTwaiHandleAlerts()")
handler_end = RUNTIME.index("static void canTaskMcp(", handler_start)
handler = RUNTIME[handler_start:handler_end]
for alert in (
    "TWAI_ALERT_TX_FAILED",
    "TWAI_ALERT_ERR_PASS",
    "TWAI_ALERT_BUS_ERROR",
    "TWAI_ALERT_BUS_OFF",
):
    assert alert in handler
assert "canTwaiObserveErrorAlerts(" in handler
assert handler.count("twai_get_status_info(") == 1
assert "TWAI_ALERT_TX_SUCCESS" not in handler
assert "CAN_BUS_OFF_RECORD_VERSION_PURE = 2u" in PURE
assert "CAN_BUS_OFF_RECORD_VERSION_V1_PURE = 1u" in PURE
for field in (
    "alertSeenMask",
    "alertBatchMask",
    "txFailedAlertAgeMs",
    "errPassAlertAgeMs",
    "busErrorAlertAgeMs",
):
    assert f"record.snapshot.{field}" in PERSISTENCE
    assert f"canTwaiLastBusOffSnapshot.{field}" in PERSISTENCE

assert "canTwaiResetErrorAlertWindow();" in RUNTIME
assert "canTwaiObserveErrorAlerts(0u, true" in RUNTIME

poll_start = RUNTIME.index("if (st.state == TWAI_STATE_RUNNING)")
poll_end = RUNTIME.index("} else if (st.state == TWAI_STATE_STOPPED)", poll_start)
poll_bus_off = RUNTIME[poll_start:poll_end]
assert "snapshotCapturedMs" in poll_bus_off
assert "snapshotMatchesFrozen" in poll_bus_off
assert "if (!snapshotMatchesFrozen)" in poll_bus_off

for key in (
    "twaiBusOffSnapshotAlertSeenMask",
    "twaiBusOffSnapshotAlertBatchMask",
    "twaiBusOffSnapshotTxFailedAlertAgeMs",
    "twaiBusOffSnapshotErrPassAlertAgeMs",
    "twaiBusOffSnapshotBusErrorAlertAgeMs",
):
    assert f'"{key}"' in API, key
for alert in (
    "TWAI_ALERT_TX_FAILED",
    "TWAI_ALERT_ERR_PASS",
    "TWAI_ALERT_BUS_ERROR",
):
    assert f"busOffSnap.alertSeenMask & {alert}" in API

reset_start = API.index("static bool resetRuntimeStats()")
reset_end = API.index("static void httpResetRuntimeStats()", reset_start)
reset = API[reset_start:reset_end]
for symbol in (
    "canTwaiErrorAlertWindow = {}",
    "canTwaiBusOffAlertEvidence = {}",
):
    assert symbol in reset

# CAN-B 0x3FD DMS clone diagnostics are serialized in /api/system/stats and
# cleared with the other runtime counters.
LOGIC = (ROOT / "vehicle_logic.h").read_text(encoding="utf-8")
stats_start = API.index("static String systemStatsToJson()")
stats = API[stats_start:API.index("\n}\n", stats_start)]
DMS_KEYS = (
    "dmsTxOk", "dmsTxFail", "dmsTxFailBackoffCount", "dmsTxFailTimeoutCount",
    "dmsTxFailOtherCount", "dmsClearedMaxGapMs", "mux1BackoffBusErrorCount",
    "mux1BackoffErrPassCount", "mux1BackoffBusOffCount", "mux1RetryExhaustedCount",
    "mux1KeepaliveDeferredCount", "mux1KeepaliveCollisionCount", "mux1IsolatedShotCount",
)
for key in DMS_KEYS:
    assert f'jw.u32("{key}", {key});' in stats, key
    assert f"static volatile uint32_t {key} = 0" in LOGIC or f" {key} = 0" in LOGIC, key
    if key not in ("dmsTxOk", "dmsTxFail"):
        assert key in reset, key

# ERR_PASS/BUS_OFF keep the strict 1000 ms stop; only a lone BUS_ERROR may arm the shot.
observe = RUNTIME[RUNTIME.index("static void canTwaiObserveErrorAlerts("):handler_start]
assert "const bool longBackoff = busOff || (errorMask & TWAI_ALERT_ERR_PASS);" in observe
assert "(longBackoff ? MUX1_LONG_BACKOFF_US : MUX1_BUS_ERROR_BACKOFF_US)" in observe
assert 'static_assert(MUX1_LONG_BACKOFF_US == 1000000,' in LOGIC  # Compile-time lock.
assert 'static_assert(MUX1_BUS_ERROR_BACKOFF_US == 250000,' in LOGIC
assert "nowUs - mux1LastBusFaultUs >= MUX1_ISOLATED_SHOT_GAP_US" in observe
assert "nowUs - mux1IsolatedShotLastTryUs >= MUX1_ISOLATED_SHOT_GAP_US" in observe
# The shot rate limit is live safety state: diagnostic resets and restarts never clear it.
restart = RUNTIME[RUNTIME.index("static void canTwaiResetErrorAlertWindow()"):RUNTIME.index("static void canTwaiObserveErrorAlerts(")]
for live in ("mux1LastBusFaultUs", "mux1IsolatedShotLastTryUs"):
    assert live not in reset and live not in restart, live
assert "const bool isolatedBusError = pause && !longBackoff && nowUs >= mux1BackoffUntilUs &&" in observe
assert "mux1IsolatedShotArmed = isolatedBusError;" in observe
assert "mux1IsolatedShotArmed = false;" in RUNTIME[RUNTIME.index("static void canTwaiResetErrorAlertWindow()"):]
transmit = LOGIC[LOGIC.index("static esp_err_t mux1DisplayTransmit("):LOGIC.index("static void mux1ObserveAny3fd(")]
assert "const bool isolatedShot = !admissionOpen && !managed && requireDms &&" in transmit
assert "st.tx_error_counter < MUX1_ISOLATED_SHOT_TEC_LIMIT" in transmit
assert "st.rx_error_counter < TWAI_ERROR_PASSIVE_COUNTER" in transmit
# Final gate: alerts, status, alerts, then no further status read before enqueue.
gate = transmit.index("const bool fromKeepalive")
first = transmit.index("canTwaiHandleAlerts();", gate)
status = transmit.index("twai_get_status_info(&st)", first)
second = transmit.index("canTwaiHandleAlerts();", status)
send = transmit.index("autopilotControlTransmitLocked(&out, 0)", second)
assert "twai_get_status_info(" not in transmit[second:send]
assert transmit.index("} else if (isolatedShot) {", second) < transmit.index("mux1IsolatedShotLastTryUs = esp_timer_get_time();", second) < send
assert "} else if (!running || !autopilotControlAdmissionOpen()) {" in transmit[second:send]
assert "(fromKeepalive && !mux1KeepaliveSafeWindow(gateMs))" in transmit[second:send]
assert "const uint32_t gateMs = (uint32_t)millis();" in transmit[second:send]
assert "if (err == ESP_OK) mux1IsolatedShotCount++; // Never arms a retry." in transmit

# Every generic CAN-B TWAI wrapper obeys the shared pause before twai_transmit().
for wrapper in ("canTxTwaiTransmitWithMaskTagged(", "canTxTwaiTransmitWithMaskTaggedGuarded(",
                "canTxTwaiTransmitWithMaskValidated("):
    body = CORE[CORE.index("static esp_err_t " + wrapper):]
    body = body[:body.index("\n}\n")]
    assert body.index("!canBTxBackoffActive()") < body.index("twai_transmit(msg, 0)"), wrapper
assert CORE.count("twai_transmit(") == 3
assert "return !canBTxBackoffActive() && twaiNonSummonAdmissionOpen();" in LOGIC

print("v3.28.3 TWAI error-alert diagnostics contract: PASS")
