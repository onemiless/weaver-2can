// T2CAN Universal v3.30.2 - Waveshare preserved

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <nvs_flash.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <freertos/semphr.h>
#include <Update.h>
#include "driver/twai.h"
#include "pin_config.h"
#include <mcp2515.h>
#include <SPI.h>

#ifndef T2CAN_SERIAL_DIAGNOSTICS
#define T2CAN_SERIAL_DIAGNOSTICS 0
#endif
#include "serial_diag.h"
#include "index_html.h"
#include "lab_fonts.h"
#include "dashboard_icon.h"
#include "vehicle_profile.h"
#include "summon_state_pure.h"
#include "preheat_pure.h"
#include "runtime_gate_pure.h"
#include "can_task_diagnostics_pure.h"
#include "can_research_capture_pure.h"
#include "das_status_pure.h"
#include "ap_display_hold_pure.h"
#include "mode_h_pure.h"
#include "can_busoff_persistence_pure.h"
#include "country_override_pure.h"
#include "tesla_can_fields_pure.h"
#include "isa_suppression_pure.h"
#include "speed_orchestration_pure.h"
#include "driver_monitor_capture_pure.h"
#include "driver_monitoring_pure.h"
#include "turn_intent_pure.h"
#include "fixed_point_pure.h"
#include "text_format_arduino.h"
#include "json_writer_arduino.h"

#define FW_VERSION "v3.30.2-BLE331Z-C3-M2-S51-MAP5"

#include "t2can_core_state.h"
#include "t2can_forward.h"
#include "can_research_capture.h"
#include "driver_monitor_capture.h"
#include "can_core.h"
#include "can_busoff_persistence.h"
#include "vehicle_logic.h"
#include "preheat_runtime.h"
#include "web_api.h"
#include "can_runtime.h"

void setup() {
  bootTime = millis();
  Serial.begin(115200);
  setCanTxAdministrativeHold(false);
  delay(100); // Boot settle retained for behavior compatibility; CAN startup is not held here

  rtcBootCount++;
#if T2CAN_SERIAL_DIAGNOSTICS
  esp_reset_reason_t reset_reason = esp_reset_reason();
  Serial.printf("\n=== T2CAN Unified BOOT ===\n");
  Serial.printf("Reset reason: %d (%s)\n", reset_reason, resetReasonName(reset_reason));
  Serial.printf("RTC boot count: %lu\n", (unsigned long)rtcBootCount);
  if (reset_reason == ESP_RST_BROWNOUT) {
    Serial.println("WARNING: Brownout detected!");
  }
  Serial.printf("IDF version: %s\n", esp_get_idf_version());
#endif

  // NVS init. Universal v3.x never auto-erases because of an initialization
  // error. An explicit first-Universal migration or Factory Reset is the only
  // path that erases the full NVS partition. There is no vehicle setup gate:
  // CAN A/B roles are detected passively and every TX path stays blocked
  // until its bus role is confirmed.
  esp_err_t err = nvs_flash_init();
  if (err != ESP_OK) {
    vehicleProfileNvsError = true;
    T2CAN_SERIAL_PRINTF("NVS: Init failed %d (%s) -> SAFE MODE, no CAN\n",
                  (int)err, esp_err_to_name(err));
  } else {
    CheckedPreferences profileProbe;
    bool universalInitialized = false;
    uint8_t storedProfile = VEHICLE_PROFILE_NONE;
    const bool profileProbeOpened =
        profileProbe.begin(VEHICLE_PROFILE_NAMESPACE, true);
    if (profileProbeOpened) {
      universalInitialized = profileProbe.getBool(VEHICLE_UNIVERSAL_INIT_KEY, false);
      storedProfile = profileProbe.getUChar(VEHICLE_PROFILE_KEY, VEHICLE_PROFILE_NONE);
    }
    const bool profileProbeReadOk = profileProbeOpened && profileProbe.ok();
    profileProbe.end();

    if (profileProbeReadOk && vehicleProfileValid(storedProfile)) {
      activeVehicleProfile = storedProfile;
    } else if (profileProbeReadOk && !universalInitialized) {
      T2CAN_SERIAL_PRINTLN("Universal first boot: erasing previous NVS configuration...");
      if (!(nvs_flash_erase() == ESP_OK && nvs_flash_init() == ESP_OK &&
            vehicleProfileWriteBootstrapMarker(true))) {
        T2CAN_SERIAL_PRINTLN("Universal migration erase/re-init failed; using defaults");
      }
    }
    // Unset, retired or unreadable profile: keep the Standard 3/Y default.
    activeTurnSignalVariant = vehicleProfileDefaultTurn(activeVehicleProfile);
  }

  canTxBarrierMutex = xSemaphoreCreateMutex();
  if (!canTxBarrierMutex) {
    T2CAN_SERIAL_PRINTLN("CAN TX recovery barrier allocation failed! Rebooting...");
    restartT2CanSafely();
  }

  // Only a failed NVS partition keeps CAN down (Wi-Fi/Web/OTA/Factory Reset).
  if (vehicleProfileNvsError) {
    BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, &webTaskHandle, 0);
    if (retWeb != pdPASS) {
      T2CAN_SERIAL_PRINTF("Web task creation failed in safe mode: %d\n", retWeb);
      restartT2CanSafely();
    }
    T2CAN_SERIAL_PRINTLN("BOOT SAFE MODE (NVS error)");
    return;
  }

  T2CAN_SERIAL_PRINTF("Vehicle Profile=%s, CAN A/B roles: passive auto-detect\n",
                vehicleProfileName(activeVehicleProfile));

  // Load configs. Universal v3.x starts from a full fresh NVS on first Universal boot,
  // so only the Universal schema/default interpretation is required here.
  nvsSchemaRead();
  featureCfgLoad();
  nagCfgLoad();
  retiredLabSpeedSettingsCleanup();
  visionControlCfgLoad();
  countryOverrideCfgLoad();
  speedOrchCfgLoad();
  preheatMenuLoad();
  nvsSchemaFinalize();
  canBusOffPersistenceLoad();
  if (labMenuEnabled) {
    researchCaptureInit();
    driverMonitorCaptureInit();
  } else {
    T2CAN_SERIAL_PRINTLN("CAN Research Capture: LAB OFF · resources not allocated");
    T2CAN_SERIAL_PRINTLN("Driver Monitoring Capture: LAB OFF · resources not allocated");
  }

  T2CAN_SERIAL_PRINTF("Nag mode=%u id=0x%03X torqueCount=%u enabled=%u\n",
    nagCfg.mode, nagCfg.targetId, nagCfg.torqueCount, nagCfg.enabled);
  T2CAN_SERIAL_PRINTLN("Summon Monitor=ALWAYS_ON (state/capture/priority only)");
  T2CAN_SERIAL_PRINTF("LAB enabled=%s\n", labMenuEnabled ? "ON" : "OFF");

  // Board power-on is treated as the wake signal for RX.
  // Existing per-feature validity gates still control every injection/TX path.
  T2CAN_SERIAL_PRINTLN("Driver-wake power detected. Starting CAN init immediately...");

  // ══ Init CAN A (MCP2515) ══
  T2CAN_SERIAL_PRINTLN("[CAN A] Initializing MCP2515...");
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

  if (!mcpInitChecked()) {
    T2CAN_SERIAL_PRINTLN("[CAN A] MCP2515 init failed! Rebooting...");
    restartT2CanSafely();
  }
  T2CAN_SERIAL_PRINTF("[CAN A] MCP2515 ready (500 kbps, clk=%s)\n",
                (MCP_CLOCK == MCP_16MHZ) ? "16MHz" :
                (MCP_CLOCK == MCP_8MHZ)  ? "8MHz" : "20MHz");

  // ══ Init CAN B (TWAI) ══
  T2CAN_SERIAL_PRINTLN("[CAN B] Initializing TWAI...");
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX, (gpio_num_t)CAN_RX,
      TWAI_MODE_NORMAL);
  g.rx_queue_len = 256;
  g.tx_queue_len = TWAI_TX_QUEUE_LEN;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err1 = twai_driver_install(&g, &t, &f);
  esp_err_t err2 = twai_start();
  T2CAN_SERIAL_PRINTF("[CAN B] TWAI: %s / %s\n", esp_err_to_name(err1), esp_err_to_name(err2));

  if (err1 != ESP_OK || err2 != ESP_OK) {
    T2CAN_SERIAL_PRINTLN("[CAN B] TWAI init failed! Rebooting...");
    restartT2CanSafely();
  }

  uint32_t alerts_to_enable = TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS |
                              TWAI_ALERT_BUS_ERROR | TWAI_ALERT_BUS_OFF |
                              TWAI_ALERT_RX_DATA | TWAI_ALERT_RX_QUEUE_FULL;
  if (twai_reconfigure_alerts(alerts_to_enable, NULL) == ESP_OK) {
    T2CAN_SERIAL_PRINTLN("[CAN B] TWAI alerts configured");
  }

  canTwaiResetErrorAlertWindow();
  canInitTime = millis();
  twaiReady = true;
  bootCaptureMarkOnce(&bootCapCanInitDoneMs);

  // Start CAN tasks immediately after both controllers are ready/running.
  BaseType_t retMcp = xTaskCreatePinnedToCore(canTaskMcp, "canA", 8192, nullptr, 5, &canTaskMcpHandle, 1);
  if (retMcp != pdPASS) {
    T2CAN_SERIAL_PRINTF("CAN A task creation failed: %d\n", retMcp);
    restartT2CanSafely();
  }

  BaseType_t retTwai = xTaskCreatePinnedToCore(canTaskTwai, "canB", 8192, nullptr, 4, &canTaskTwaiHandle, 1);
  if (retTwai != pdPASS) {
    T2CAN_SERIAL_PRINTF("CAN B task creation failed: %d\n", retTwai);
    restartT2CanSafely();
  }
  bootCaptureMarkOnce(&bootCapCanTasksStartedMs);

  BaseType_t retSup = xTaskCreatePinnedToCore(canSupervisorTask, "canSup", 6144, nullptr, 3, &canSupervisorHandle, 0);
  if (retSup != pdPASS) {
    T2CAN_SERIAL_PRINTF("CAN supervisor task creation failed: %d\n", retSup);
    restartT2CanSafely();
  }

  T2CAN_SERIAL_PRINTF("[BOOT] CAN RX tasks started at %lu ms\n", (unsigned long)(millis() - bootTime));

  // Start Wi-Fi/web after the CAN receive path is live.
  BaseType_t retWeb = xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, &webTaskHandle, 0);
  if (retWeb != pdPASS) {
    T2CAN_SERIAL_PRINTF("Web task creation failed: %d\n", retWeb);
    restartT2CanSafely();
  }

  T2CAN_SERIAL_PRINTLN("BOOT OK");
}

void loop() {
#if ARDUINO_USB_CDC_ON_BOOT
  if (Serial) {
    const CanTrafficUiSnapshot traffic = canTrafficUiSnapshot();
    portENTER_CRITICAL(&epas370Mux);
    const uint32_t valid = canADetect.epas370Valid;
    const uint32_t bad = canADetect.epas370BadChecksum;
    const uint32_t badDlc = canADetect.epas370BadDlc;
    const uint32_t lastValid = canADetect.lastValid370Ms;
    portEXIT_CRITICAL(&epas370Mux);
    portENTER_CRITICAL(&nagCfgMux);
    const bool enabled = nagCfg.mode == MODE_H && nagCfg.enabled;
    portEXIT_CRITICAL(&nagCfgMux);
    portENTER_CRITICAL(&nagDiagMux);
    const uint32_t ok = nagTxOk, fail = nagTxFail;
    const uint8_t skip = nagLastSkipReason, block = nagLastTxBlockReason;
    portEXIT_CRITICAL(&nagDiagMux);
    bool spdEn = false;
    uint8_t spdGate = 0, spdBlk = 0, spdTgt = 0;
    uint32_t spdOk = 0, spdFail = 0, spdMatch = 0;
    portENTER_CRITICAL(&speedOrchMux);
    spdEn = speedOrchCfg.enabled;
    spdGate = speedOrchRuntime.wheel.gateReason;
    spdBlk = speedOrchRuntime.wheel.blockReason;
    spdTgt = speedOrchRuntime.wheel.target;
    spdOk = speedOrchRuntime.wheel.txOk;
    spdFail = speedOrchRuntime.wheel.txFail;
    spdMatch = speedOrchRuntime.wheel.feedbackMatched;
    portEXIT_CRITICAL(&speedOrchMux);

    char line[256];
    const int n = snprintf(line, sizeof(line),
        "[CAN] A=%s online=%u rx=%lu B=%s online=%u rx=%lu\n"
        "[A:0x370] rx=%lu ok=%lu bad=%lu dlcErr=%lu ageMs=%lld\n"
        "[H] en=%u busReady=%u tx=%lu/%lu last=%s/%s\n",
        activeProfileCanAName(), (unsigned)traffic.mcpOnline,
        (unsigned long)__atomic_load_n(&canARxCount, __ATOMIC_RELAXED),
        activeProfileCanBName(), (unsigned)traffic.twaiOnline,
        (unsigned long)__atomic_load_n(&canBRxCount, __ATOMIC_RELAXED),
        (unsigned long)(valid + bad + badDlc), (unsigned long)valid,
        (unsigned long)bad, (unsigned long)badDlc,
        valid ? (long long)((uint32_t)millis() - lastValid) : -1LL,
        (unsigned)enabled, (unsigned)canBusModeHReadyPure(canAControlRole, canBDetectedRole),
        (unsigned long)ok, (unsigned long)fail, nagSkipReasonName(skip), nagTxBlockReasonName(block));
    if (n > 0 && n < (int)sizeof(line) && Serial.availableForWrite() >= n)
      Serial.write((const uint8_t *)line, n);

    vTaskDelay(pdMS_TO_TICKS(20)); // let USB drain so both lines fit its TX buffer
    const int spdN = snprintf(line, sizeof(line),
        "[SPD] en=%u tgt=%u gate=%s blk=%s tx=%lu/%lu match=%lu\n",
        (unsigned)spdEn, (unsigned)spdTgt, speedOrchGateReasonNamePure(spdGate),
        speedOrchBlockReasonNamePure(spdBlk), (unsigned long)spdOk, (unsigned long)spdFail,
        (unsigned long)spdMatch);
    if (spdN > 0 && spdN < (int)sizeof(line) && Serial.availableForWrite() >= spdN)
      Serial.write((const uint8_t *)line, spdN);
  }
#endif
#if T2CAN_SERIAL_DIAGNOSTICS
  static unsigned long lastBeatLog = 0;
  static uint32_t loopBeat = 0;
  loopBeat++;
  const unsigned long now = millis();

  if (now - lastBeatLog >= 5000) {
    lastBeatLog = now;
    const unsigned long canAgeMs = (lastCanFrameMs == 0) ? 999999 : (now - lastCanFrameMs);
    Serial.printf(
      "[BEAT] uptime=%lu loop=%lu canBeat=%lu canRxTotal=%lu webBeat=%lu canFrames=%lu canAgeMs=%lu mcpTxOk=%lu mcpTxFail=%lu sumTxOk=%lu sumTxFail=%lu heap=%u\n",
      now / 1000,
      (unsigned long)loopBeat,
      (unsigned long)canBeat,
      (unsigned long)canRxTotal(),
      (unsigned long)webBeat,
      (unsigned long)canRxTotal(),
      canAgeMs,
      (unsigned long)mcpTxOk,
      (unsigned long)mcpTxFail,
      (unsigned long)sumTxOk,
      (unsigned long)sumTxFail,
      ESP.getFreeHeap()
    );
  }
#endif
  vTaskDelay(pdMS_TO_TICKS(1000));
}
