"""Execute production RX handlers and guarded transport with fake hardware.

The mutex/critical-section hooks inject an update after the handler reads mode.
Only hardware I/O and RTOS primitives are substituted; transforms, handlers,
generation checks and recovery-epoch validation come from production sources.
"""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
logic = (ROOT / "vehicle_logic.h").read_text()
core = (ROOT / "can_core.h").read_text()
state = (ROOT / "t2can_core_state.h").read_text()


def function(source, name):
    # Locate the signature itself, not a preceding helper or declaration.
    name_pos = source.index(name + "(")
    start = source.rfind("static ", 0, name_pos)
    brace = source.index("{", name_pos)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end] + "\n"


code = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include "country_override_pure.h"
#include "runtime_gate_pure.h"
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
void (*exitHook)() = nullptr;
void portENTER_CRITICAL(int*) {}
void portEXIT_CRITICAL(int*) {
  if (exitHook) { auto hook = exitHook; exitHook = nullptr; hook(); }
}
constexpr int pdTRUE = 1;
constexpr int portMAX_DELAY = 1000;
int canTxBarrierMutex = 1;
bool mutexBusy = false;
void (*takeHook)() = nullptr;
int xSemaphoreTake(int, int) {
  if (takeHook) { auto hook=takeHook; takeHook=nullptr; hook(); }
  return mutexBusy ? 0 : 1;
}
void xSemaphoreGive(int) {}
using esp_err_t = int;
constexpr int ESP_OK=0, ESP_ERR_INVALID_ARG=1, ESP_ERR_INVALID_STATE=2, ESP_ERR_TIMEOUT=3;
constexpr uint8_t CAN_TX_TRACE_SOURCE_DEFAULT = 0;
struct can_frame { uint32_t can_id; uint8_t can_dlc; uint8_t data[8]; };
struct twai_message_t {
  uint32_t identifier; bool extd; bool rtr; uint8_t data_length_code; uint8_t data[8];
};
int sendsA=0, sendsB=0;
can_frame sentA{};
twai_message_t sentB{};
struct MCP2515 {
  enum ERROR { ERROR_OK, ERROR_FAIL };
  ERROR sendMessage(const can_frame* f) { ++sendsA; sentA=*f; return ERROR_OK; }
} Can_A;
esp_err_t twai_transmit(const twai_message_t* f, int) { ++sendsB; sentB=*f; return ESP_OK; }
esp_err_t can3fdTimingTransmit(const twai_message_t* f, int wait, uint8_t) { return twai_transmit(f, wait); }
void canATraceRecordTx(const can_frame*, McpTxResultReason, MCP2515::ERROR, uint8_t) {}
void canBTraceRecordTx(const twai_message_t*, esp_err_t, uint8_t) {}
void researchCaptureObserveTxVh(uint16_t, uint8_t, const uint8_t*, bool) {}
bool canTxAdministrativeHold=false, mcpReady=true, twaiReady=true;
bool labMenuEnabled=true, admission=true;
uint32_t mux1Cancels=0;
uint8_t activeVehicleProfile=2, activeVehicleTopologyValue=3; uint8_t activeVehicleTopology(){return activeVehicleTopologyValue;}
uint32_t mcpTxOk=0, mcpTxFail=0;
uint8_t mcpTxFailConsecutive=0;
uint32_t millis() { return 100; }
bool twaiNonSummonAdmissionOpen() { return admission; }
void mux1CancelPendingLocked() { ++mux1Cancels; }
'''
code += state[state.index("static constexpr uint8_t CAN_TX_FRESH_PARTY"):
              state.index("// BEGIN HOST-TESTABLE LOGIC")]
for name in ("canTxBarrierAllowsMaskedPure", "canTxBarrierInvalidatePreservePure"):
    code += function(state, name)
code += "\nCanTxBarrierState canTxBarrierState{1, 3};\n"
code += "\nint canRecoveryMux=0; int64_t mux1BackoffUntilUs=0, fakeUs=0;\nint64_t esp_timer_get_time(){return fakeUs;}\nbool pendingErrPass=false; // Undrained ERR_PASS alert: draining starts the 1000 ms pause.\nvoid canTwaiHandleAlerts(){if(pendingErrPass){pendingErrPass=false;mux1BackoffUntilUs=fakeUs+1000000;}}\n"
code += function(core[core.index("static bool canBTxBackoffActive()"):], "canBTxBackoffActive")
for name in ("canTxCancellationGenerationSnapshot", "canTxTwaiTransmitWithMaskTagged",
             "canTxTwaiTransmitWithMaskTaggedGuarded", "canTxTwaiTransmitWithMaskValidated",
             "canTxMcpSendTaggedGuarded"):
    code += function(core, name)
code += logic[logic.index("static portMUX_TYPE countryOverrideMux"):
              logic.index("static bool countryOverrideSetModeWithBarrier")]
code += "bool featureCfgPersistLab(bool){return true;}\nstatic bool countryOverrideSetLabEnabledWithBarrier(bool,bool persist=false);\n"
for name in ("countryOverrideSetModeWithBarrier", "countryOverrideSetLabEnabledWithBarrier",
             "countryOverrideModeSnapshot", "countryOverrideMapModeSnapshot", "countryOverrideGateOpen", "countryOverrideRecordResult",
             "countryOverrideObserve238CanA", "countryOverrideObserve238CanB",
             "countryOverrideObserve7ffCanA", "countryOverrideObserve7ffCanB"):
    code += function(logic, name)
code += r'''
void reset() {
  sendsA=sendsB=0; countryOverrideMapMode=1; countryOverrideMode=1; countryOverrideCancelGeneration=1;
  mux1Cancels=0;
  canTxBarrierState={1,3}; labMenuEnabled=true; admission=true;
  canTxAdministrativeHold=false; mcpReady=twaiReady=true; mutexBusy=false; mux1BackoffUntilUs=fakeUs=0; pendingErrPass=false;
  exitHook=nullptr; takeHook=nullptr;
}
void switchKorea() { assert(countryOverrideSetModeWithBarrier(2)); }
void recoverB() { canTxBarrierInvalidatePreservePure(canTxBarrierState, 1); }
void disableLab() {
  const uint32_t generation = countryOverrideCancelGeneration;
  assert(countryOverrideSetLabEnabledWithBarrier(false));
  assert(mux1Cancels == 1u);  // LAB off cancels pending mux1 display work
  assert(countryOverrideCancelGeneration == generation);
}
void canBOffline() { twaiReady=false; }

bool prepared=false;
bool prepare(twai_message_t*, void*) { prepared=true; return true; }

int main() {
  // Every generic CAN-B wrapper refuses during the shared pause, like !twaiReady, and
  // the validated wrapper does not even run its prepare step (no speed-orch state change).
  for (int active=0; active<2; ++active) {
    reset(); fakeUs=5000; mux1BackoffUntilUs=active ? 5001 : 5000;
    twai_message_t f{0x3C2,false,false,8,{}};
    const esp_err_t want=active ? ESP_ERR_INVALID_STATE : ESP_OK;
    assert(canTxTwaiTransmitWithMaskTagged(&f,1,CAN_TX_FRESH_VH,CAN_TX_TRACE_SOURCE_DEFAULT)==want);
    uint32_t generation=1;
    assert(canTxTwaiTransmitWithMaskTaggedGuarded(&f,1,CAN_TX_FRESH_VH,CAN_TX_TRACE_SOURCE_DEFAULT,&generation,1)==want);
    bool attempted=true; prepared=false;
    assert(canTxTwaiTransmitWithMaskValidated(&f,1,CAN_TX_FRESH_VH,CAN_TX_TRACE_SOURCE_DEFAULT,prepare,nullptr,&attempted)==want);
    assert(attempted==!active && prepared==!active && sendsB==(active ? 0 : 3));
  }
  // A pending ERR_PASS is drained inside each wrapper before its gate; the validated
  // wrapper rejects before prepareUnderBarrier(), so speed-orch state is not armed.
  for (int wrapper=0; wrapper<3; ++wrapper) {
    reset(); fakeUs=5000; pendingErrPass=true;
    twai_message_t f{0x3C2,false,false,8,{}};
    uint32_t generation=1; bool attempted=true; prepared=false;
    const esp_err_t err = wrapper==0 ? canTxTwaiTransmitWithMaskTagged(&f,1,CAN_TX_FRESH_VH,CAN_TX_TRACE_SOURCE_DEFAULT)
        : wrapper==1 ? canTxTwaiTransmitWithMaskTaggedGuarded(&f,1,CAN_TX_FRESH_VH,CAN_TX_TRACE_SOURCE_DEFAULT,&generation,1)
        : canTxTwaiTransmitWithMaskValidated(&f,1,CAN_TX_FRESH_VH,CAN_TX_TRACE_SOURCE_DEFAULT,prepare,nullptr,&attempted);
    assert(err==ESP_ERR_INVALID_STATE && !sendsB && !pendingErrPass && mux1BackoffUntilUs==1005000);
    if (wrapper==2) assert(!attempted && !prepared);
  }
  // Actual 0x238 country 250 (France), checksum 0x34; untouched high bits,
  // road flags and low counter nibble make payload preservation observable.
  const uint8_t mapData[8]={0x01,0x02,0xFA,0x80,0x04,0x05,0x74,0x34};
  const uint8_t carConfig[8]={1,0xAA,'R','F',4,5,6,7};
  for (uint8_t profile=1; profile<=5; ++profile) {
    for (uint8_t topology=1; topology<=3; ++topology) {
      // Profile 1 and topology 1 belonged to the retired Model Y L.
      bool valid=profile!=1 && topology!=1;
      for (int message=0; message<2; ++message) {
        for (int bus=0; bus<2; ++bus) {
          const uint32_t id=message ? 0x7FF : 0x238;
          const bool route=valid && (message || bus==1 || topology==2);
          auto onA=message ? countryOverrideObserve7ffCanA : countryOverrideObserve238CanA;
          auto onB=message ? countryOverrideObserve7ffCanB : countryOverrideObserve238CanB;
          can_frame a{id,8,{}};
          twai_message_t b{id,false,false,8,{}};
          memcpy(a.data,message ? carConfig : mapData,8);
          memcpy(b.data,a.data,8);
          activeVehicleProfile=profile; activeVehicleTopologyValue=topology;
          for (int scenario=0; scenario<17; ++scenario) {
            reset();
            if(scenario==1) exitHook=switchKorea;
            if(scenario==2) exitHook=recoverB;
            if(scenario==3) exitHook=disableLab;
            if(scenario==4) {countryOverrideMode=0;countryOverrideMapMode=0;}
            if(scenario==5) {} // former R79-closed case: Country/Map no longer gated on R79
            if(scenario==6) canTxAdministrativeHold=true;
            if(scenario==7) mutexBusy=true;
            if(scenario==8) canTxBarrierState.epoch=2; // received before recovery
            if(scenario==9) labMenuEnabled=false;
            if(scenario==10) {countryOverrideMode=2;countryOverrideMapMode=2;}
            if(scenario==11) takeHook=canBOffline; // B goes offline after gate check
            if(scenario==12) {countryOverrideMode=3;countryOverrideMapMode=0;}
            if(scenario==13) countryOverrideMode=4;
            if(scenario==14) {fakeUs=1000; mux1BackoffUntilUs=1001;} // Last us of a CAN-B pause.
            if(scenario==15) {fakeUs=1001; mux1BackoffUntilUs=1001;} // Pause just ended.
            if(scenario==16) pendingErrPass=true; // Alert raised but not yet drained by the task loop.
            if(bus==0) onA(a,1); else onB(b,1);
            // The CAN-B pause never gates the CAN A (MCP2515) route.
            const bool expected=route && (scenario==0 || scenario==3 || scenario==5 || scenario==9 || scenario==10 || scenario==12 ||
                                          scenario==15 || ((scenario==14 || scenario==16) && bus==0));
            assert(sendsA==(expected && bus==0 ? 1:0));
            assert(sendsB==(expected && bus==1 ? 1:0));
            if(expected) {
              const uint8_t* payload=bus==0 ? sentA.data : sentB.data;
              if(message) {
                assert(payload[2]==(scenario==12 ? 'Z':scenario==10 ? 'R':'S'));
                assert(payload[3]==(scenario==12 ? 'N':scenario==10 ? 'K':'U'));
                assert(payload[1]==0xAA && payload[4]==4);
              } else {
                assert(payload[2]==(scenario==12 ? 0x2A:scenario==10 ? 0x9A:0x48));
                assert(payload[3]==(scenario==12 ? 0x82:scenario==10 ? 0x81:0x83));
                assert(payload[6]==0x84);
                assert(payload[7]==(scenario==12 ? 0x76:scenario==10 ? 0xE5:0x95));
              }
            }
          }
          // NZ has no confirmed map-region target: never emit a MUX3 override.
          if (message) {
            reset(); countryOverrideMode=3;countryOverrideMapMode=0;
            a.data[0]=3; b.data[0]=3;
            if(bus==0) onA(a,1); else onB(b,1);
            assert(sendsA+sendsB==0);
            a.data[0]=1; b.data[0]=1;
          }
          reset(); a.can_dlc=7; b.data_length_code=7;
          if(bus==0) onA(a,1); else onB(b,1);
          assert(sendsA+sendsB==0);
          reset(); a.can_dlc=8; b.data_length_code=8;
          a.can_id|=0x80000000; b.extd=true;
          if(bus==0) onA(a,1); else onB(b,1);
          assert(sendsA+sendsB==0);
          reset(); a.can_id=id|0x40000000; b.extd=false; b.rtr=true;
          if(bus==0) onA(a,1); else onB(b,1);
          assert(sendsA+sendsB==0);
        }
      }
    }
  }
}
'''
with tempfile.TemporaryDirectory() as td:
    source = Path(td) / "country_runtime.cpp"
    exe = Path(td) / "country_runtime"
    source.write_text(code)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    "-I", str(ROOT), str(source), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print("PASS production country handlers/guarded transport: 1020 mode/race/route/backoff cases + 180 malformed cases")
