"""Exercise actual MUX1 final transmit composition with platform doubles."""
from pathlib import Path
import os, re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT.parent/'T2CAN-Universal-v3.18.0-LP_YL' if os.environ.get('VISION3FD_BASELINE') == '1' else ROOT
logic=(SOURCE/'vehicle_logic.h').read_text()
core=(SOURCE/'can_core.h').read_text()
runtime=(SOURCE/'can_runtime.h').read_text()
def function(name):
 match=re.search(r'^static\s+[^;{}]*?\b'+name+r'\([^;{}]*?\)\s*\{',logic,re.M)
 assert match,name
 end=logic.index('{',match.start())+1;depth=1
 while depth:
  depth+=(logic[end]=='{')-(logic[end]=='}');end+=1
 return logic[match.start():end].replace('static ', '[[maybe_unused]] static ', 1)+'\n'

code=r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include "vision_speed_control_pure.h"
#include "driver_monitoring_pure.h"
bool dmsOn=false;
#include "runtime_gate_pure.h"
using esp_err_t=int;
[[maybe_unused]] constexpr int ESP_FAIL=7;
constexpr int ESP_OK=0,ESP_ERR_INVALID_ARG=1,ESP_ERR_INVALID_STATE=2,pdTRUE=1;
#define pdMS_TO_TICKS(x) (x)
constexpr uint32_t TWAI_MSG_FLAG_SS=4, TWAI_ALERT_TX_FAILED=1, TWAI_ALERT_ERR_PASS=2, TWAI_ALERT_BUS_ERROR=4;
int canRecoveryMux=0;
struct twai_message_t{uint32_t identifier=0x3FD,flags=0;uint8_t data_length_code=8;bool extd=false,rtr=false;uint8_t data[8]={1,0,0x0C,0,0,0x80,0,0};};
int canTxBarrierMutex=1,stateMux=0,visionControlMux=0,dmsMux=0;bool held=false,busy=false;
void(*takeHook)()=nullptr;
int xSemaphoreTake(int,int){if(takeHook){auto h=takeHook;takeHook=nullptr;h();}if(busy)return 0;assert(!held);held=true;return 1;}
void xSemaphoreGive(int){assert(held);held=false;}
void portENTER_CRITICAL(int*){}void portEXIT_CRITICAL(int*){}
uint64_t fakeNow=100;
uint32_t lastDASStatusMillis=100;
int64_t esp_timer_get_time(){return fakeNow*1000;}
uint32_t millis(){return fakeNow;}
bool dasAutopilotStateValid=true;uint8_t dasAutopilotState4=3;
// Mirrors production: DMS needs setting + profile + valid latched AP state (no AP age timeout).
bool dmsControlActive(){return driverMonitoringDisablePolicyActivePure(dmsOn,true,dasAutopilotStateValid,dasAutopilotState4>=3&&dasAutopilotState4<=6);}
bool labMenuEnabled=true,twaiReady=true,mcpReady=true,canTxAdministrativeHold=false;
uint8_t activeVehicleProfile=3,activeVehicleTopologyValue=2; uint8_t activeVehicleTopology(){return activeVehicleTopologyValue;} bool activeCanBIsChassis(){return vehicleProfileCanBIsChassis(activeVehicleProfile,activeVehicleTopologyValue);}
uint8_t readMuxID(const uint8_t*d){return d[0]&7;}
volatile uint32_t mux1DisplayGeneration=1;
volatile uint32_t &generation=mux1DisplayGeneration;bool admission=true;
uint16_t activeAutopilotControlId(){return 0x3FDu;}
volatile uint32_t dmsTxOk=0,dmsTxFail=0;volatile bool dmsLastTxValid=false;
bool twaiNonSummonAdmissionOpen(){return admission;}
uint32_t canTxCancellationGenerationSnapshot(const volatile uint32_t *p){return *p;}
struct Barrier{uint32_t epoch;uint8_t freshMask;}canTxBarrierState{1,3};
constexpr uint8_t CAN_TX_FRESH_VH=2;[[maybe_unused]] constexpr uint8_t CAN_TX_FRESH_PARTY=1;
[[maybe_unused]] constexpr uint8_t CAN_TX_TRACE_SOURCE_DEFAULT=0;
uint32_t canTxEpochSnapshot(){return canTxBarrierState.epoch;}
bool canTxBarrierAllowsMaskedPure(Barrier b,uint32_t epoch,uint8_t mask){return b.epoch==epoch&&(b.freshMask&mask)==mask;}
struct can_frame{uint32_t can_id=0x3FD;uint8_t can_dlc=8;uint8_t data[8]={1,0,0x0C,0,0,0x80,0xA2,0};};
can_frame sentA{},tracedA{};int sendsA=0,tracesA=0;bool mcpFail=false;
struct MCP2515{enum ERROR{ERROR_OK,ERROR_FAIL};ERROR sendMessage(const can_frame*f){assert(held);sentA=*f;++sendsA;return mcpFail?ERROR_FAIL:ERROR_OK;}}Can_A;
void canATraceRecordTx(const can_frame*f,McpTxResultReason,MCP2515::ERROR,uint8_t){tracedA=*f;++tracesA;}
twai_message_t sent{},traced{};int sends=0,traces=0;esp_err_t result=0;
esp_err_t twai_transmit(const twai_message_t*f,int wait){assert(held&&wait==0&&f->flags==TWAI_MSG_FLAG_SS);sent=*f;++sends;return result;}
esp_err_t can3fdTimingTransmit(const twai_message_t*f,int wait,uint8_t){return twai_transmit(f,wait);}
void canBTraceRecordTx(const twai_message_t*f,esp_err_t){traced=*f;++traces;}
#if __has_include("vision_speed_control_pure.h")
#include "vision_speed_control_pure.h"
#endif
bool visionControlRequestDisabledState=true;uint8_t visionControlBus=0;
VisionControlStockPure visionControlStock[2]{};
uint32_t visionControlTxOk=0,visionControlTxFail=0;
uint32_t visionControlGeneration=1;
'''
code+=logic[logic.index('static constexpr uint8_t MUX1_RETRY_MAX'):logic.index('// Profile autopilot-control clones on CAN B.')]
code+=core[core.index('struct CanTwaiErrorAlertWindow'):core.index('static portMUX_TYPE canRecoveryMux')]
code+=core[core.index('static CanTwaiErrorAlertWindow canTwaiErrorAlertWindow'):core.index('static bool mcpSpiStarted')]
code+=runtime[runtime.index('static void canTwaiResetErrorAlertWindow'):runtime.index('static void canBTraceFreezeBusOff')]
for name in ('visionControlSupported','visionControlBusSupported','visionControlBusSnapshot','visionControlRequestDisabled','visionControlGateOpen','visionControlApplyFinal','visionControlRecordTx','visionControlCacheStock'):
 if re.search(r'^static\s+[^;{}]*?\b'+name+r'\(',logic,re.M): code+=function(name)
for name in ('getBit','dmsApplyFinal','autopilotControlTransportReady','autopilotControlAdmissionOpen',
             'autopilotControlTransmitLocked','mux1DisplayTransmit','dmsTransmit',
             'visionControlObserveStock','visionControlObserveBody'):
 code+=function(name)
code+=function('mux1CancelPendingLocked')+function('mux1RetryService')
code+=r'''
void reset(){fakeNow=lastDASStatusMillis=100;canTxBarrierState={1,3};
 canTwaiResetErrorAlertWindow();mux1Retry={};
 activeVehicleProfile=3;activeVehicleTopologyValue=2;dasAutopilotStateValid=true;dasAutopilotState4=3;
 labMenuEnabled=twaiReady=mcpReady=admission=true;canTxAdministrativeHold=busy=mcpFail=false;takeHook=nullptr;
 generation=1;dmsOn=false;dmsTxOk=dmsTxFail=0;dmsLastTxValid=false;sends=sendsA=traces=tracesA=0;result=0;
 visionControlRequestDisabledState=true;visionControlBus=0;visionControlTxOk=visionControlTxFail=0;
 visionControlStock[0]={};visionControlStock[1]={};}
void releaseAp(){dasAutopilotState4=2;}
void expireRx(){fakeNow=3101;lastDASStatusMillis=3101;}
void recover(){++canTxBarrierState.epoch;}
void settingOff(){visionControlRequestDisabledState=false;++generation;}
void labOff(){labMenuEnabled=false;}
void selectBody(){visionControlBus=1;++generation;}
void apOffOn(){mux1CancelPendingLocked();}
void lose(){canTwaiObserveErrorAlerts(TWAI_ALERT_TX_FAILED,false,millis());}
int main(){
 twai_message_t stock;stock.data[6]=0xA2;
 // The DMS mux1 clone composes bit43 clearing with the independent Vision policy.
 reset();dmsOn=true;visionControlCacheStock(0,stock.data,1,100);
 auto dmsStock=stock;dmsStock.data[5]|=0x08;
 assert(dmsTransmit(dmsStock));
 assert(sends==1&&sent.data[6]==0xA0&&sent.data[5]==0x80&&visionControlTxOk==1&&dmsTxOk==1&&dmsLastTxValid);
 assert(dmsStock.data[6]==0xA2&&dmsStock.data[5]==0x88);
 // DMS inactive, bit43 already clear, or a non-mux1 page: frame not claimed, nothing sent.
 reset();visionControlRequestDisabledState=false;assert(!dmsTransmit(dmsStock));assert(!sends);
 reset();dmsOn=true;assert(!dmsTransmit(stock));assert(!sends);
 reset();dmsOn=true;{auto mux2=dmsStock;mux2.data[0]=2;assert(!dmsTransmit(mux2));assert(!sends);}
 // With Vision deselected the DMS clone changes bit43 only.
 reset();dmsOn=true;visionControlRequestDisabledState=false;assert(dmsTransmit(dmsStock));
 assert(sends==1&&sent.data[5]==0x80&&sent.data[6]==0xA2);
 for(int i=0;i<8;++i)if(i!=5)assert(sent.data[i]==dmsStock.data[i]);
 // A failed DMS enqueue still claims the frame and is counted.
 reset();dmsOn=true;result=ESP_FAIL;assert(dmsTransmit(dmsStock));assert(dmsTxFail==1&&dmsTxOk==0);
 can_frame body;
 // Only passive/bus errors pause both CAN-B clone paths. A later error restarts the full window.
 for(auto alert:{TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_ERROR}){
  reset();fakeNow=lastDASStatusMillis=UINT32_MAX-500;
  visionControlCacheStock(0,stock.data,1,millis());
  canTwaiObserveErrorAlerts(alert,false,millis());
  dmsOn=true;assert(dmsTransmit(dmsStock));assert(!sends&&!traces&&!held);
  dmsOn=false;fakeNow+=999;visionControlObserveStock(stock,1,false);assert(!sends);
  canTwaiObserveErrorAlerts(alert,false,millis());
  fakeNow+=500;
  canTwaiErrorAlertWindow = {}; // resetRuntimeStats clears diagnostics mid-backoff.
  fakeNow+=499;dmsOn=true;assert(dmsTransmit(dmsStock));assert(!sends);
  canTwaiObserveErrorAlerts(TWAI_ALERT_TX_FAILED,false,millis());
  ++fakeNow;assert(dmsTransmit(dmsStock));assert(sends==1&&dmsTxOk==1);
  dmsOn=false;visionControlObserveStock(stock,1,false);assert(sends==2);
  canTwaiObserveErrorAlerts(alert,false,millis());
  visionControlBus=1;visionControlObserveBody(body,1);assert(sendsA==1);
  visionControlBus=0;visionControlObserveStock(stock,1,false);assert(sends==2);
  canTwaiResetErrorAlertWindow(); // TWAI restart/reinit ends the pause immediately.
  visionControlObserveStock(stock,1,false);assert(sends==3);
 }
 // Clean arbitration loss resends the newest clone, single-shot, at most three times.
 for(bool dms:{false,true}){
  auto arm=[&]{reset();dmsOn=dms;visionControlCacheStock(0,dmsStock.data,1,millis());
   if(dms)assert(dmsTransmit(dmsStock));else visionControlObserveStock(dmsStock,1,false);
   assert(sends==1);};
  arm();const auto first=sent;
  for(int i=0;i<5;++i){lose();mux1RetryService();assert(sends==1+(i<3?i:3)); // Not in the failing tick.
   ++fakeNow;lose();mux1RetryService();assert(sends==1+(i<3?i:3)); // A repeated alert neither sends nor restarts the wait.
   ++fakeNow;mux1RetryService();mux1RetryService();assert(sends==1+(i<3?i+1:3)&&traces==sends&&!held);
   assert(!memcmp(sent.data,first.data,8)&&sent.flags==TWAI_MSG_FLAG_SS);}
  // No TX_FAILED means the clone (or its retry) reached the wire: nothing more is sent.
  arm();for(int i=0;i<60;++i){++fakeNow;mux1RetryService();}assert(sends==1);
  arm();lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  for(int i=0;i<60;++i){++fakeNow;mux1RetryService();}assert(sends==2);
  // Bus error, error-passive and bus-off cancel, with or before/after TX_FAILED.
  for(uint32_t alert:{TWAI_ALERT_BUS_ERROR,TWAI_ALERT_ERR_PASS,0u})for(int order=0;order<3;++order){
   arm();if(order==1)lose();
   canTwaiObserveErrorAlerts(alert|(order==0?TWAI_ALERT_TX_FAILED:0u),alert==0u,millis());
   if(order==2)lose();
   assert(!mux1Retry.left);fakeNow+=2;mux1RetryService();assert(sends==1);
   if(alert){assert(!autopilotControlAdmissionOpen());fakeNow+=997;assert(!autopilotControlAdmissionOpen());
    ++fakeNow;assert(autopilotControlAdmissionOpen());mux1RetryService();assert(sends==1);}
  }
  // Every cancellation or closed gate ends the retry for good, also when it lands during the mutex take.
  for(int reason=0;reason<9;++reason){
   arm();lose();fakeNow+=2;
   if(reason==0)mux1CancelPendingLocked();if(reason==1)recover();if(reason==2)canTxAdministrativeHold=true;
   if(reason==3)twaiReady=false;if(reason==4)admission=false;if(reason==5)releaseAp();
   if(reason==6)busy=true;if(reason==7)takeHook=apOffOn;if(reason==8)takeHook=recover;
   mux1RetryService();assert(sends==1&&!held&&!mux1Retry.left);
   canTxAdministrativeHold=busy=false;twaiReady=admission=true;dasAutopilotState4=3;
   lose();fakeNow+=2;mux1RetryService();assert(sends==1);
  }
  arm();result=ESP_FAIL;lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  result=0;lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  // Age limit: 50 ms still sends, 51 ms does not.
  arm();fakeNow+=48;lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  arm();fakeNow+=49;lose();fakeNow+=2;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  // A newer stock frame replaces the pending retry with its own data and a full budget.
  arm();lose();fakeNow+=2;mux1RetryService();lose();
  auto newer=dmsStock;newer.data[1]=0x5A;visionControlCacheStock(0,newer.data,1,millis());
  if(dms)assert(dmsTransmit(newer));else visionControlObserveStock(newer,1,false);
  assert(sends==3);fakeNow+=2;mux1RetryService();assert(sends==3);
  for(int i=0;i<4;++i){lose();fakeNow+=2;mux1RetryService();}assert(sends==6&&sent.data[1]==0x5A);
  // A newer stock frame that produces no clone still drops the old retry.
  arm();lose();dmsOn=false;visionControlRequestDisabledState=false;
  visionControlObserveStock(newer,1,false);dmsOn=dms;visionControlRequestDisabledState=true;
  fakeNow+=2;mux1RetryService();assert(sends==1);
 }
 // All profile/topology combinations, both selectable routes, and every AP state.
 for(uint8_t profile=1;profile<=5;++profile)for(uint8_t topology=1;topology<=3;++topology)
 for(uint8_t bus=0;bus<2;++bus)for(uint8_t ap=0;ap<16;++ap){
  reset();activeVehicleProfile=profile;activeVehicleTopologyValue=topology;visionControlBus=bus;dasAutopilotState4=ap;
  bool valid=vehicleProfileTopologyValid(profile,topology)&&(bus==0||vehicleProfileCanAIsBody(profile,topology))&&ap>=3&&ap<=6;
  if(bus==0){visionControlCacheStock(0,stock.data,1,100);visionControlObserveStock(stock,1,false,100);assert(sends==int(valid));if(sends)assert(sent.data[6]==0xA0);}
  else{visionControlObserveBody(body,1,100);assert(sendsA==int(valid));if(sendsA)assert(sentA.data[6]==0xA0);}
 }
 // A missing selected-bus template never falls back to the other physical bus.
 reset();visionControlBus=1;visionControlCacheStock(0,stock.data,1,100);visionControlObserveStock(stock,1,false,100);assert(sends==0);
 reset();visionControlCacheStock(1,body.data,1,100);visionControlObserveBody(body,1,100);assert(sendsA==0);
 // Raw zero emits nothing extra, and diagnostics count actual changed-bit attempts only.
 reset();auto zero=stock;zero.data[6]=0xA0;visionControlCacheStock(0,zero.data,1,100);visionControlObserveStock(zero,1,false,100);assert(!sends);
 dmsOn=true;zero.data[5]|=0x08;assert(dmsTransmit(zero));assert(sends==1&&!visionControlTxOk&&!(sent.data[5]&0x08));
 reset();visionControlBus=1;auto bodyZero=body;bodyZero.data[6]=0xA0;visionControlObserveBody(bodyZero,1,100);assert(!sendsA);
 // Retired Lane Graph bit45 stays stock on Chassis and Body, even with Vision enabled.
 for(int bit=0;bit<2;++bit){
  reset();auto sample=stock;sample.data[5]=bit?0xA0:0x80;
  visionControlCacheStock(0,sample.data,1,100);visionControlObserveStock(sample,1,false,100);
  assert(sends==1&&sent.data[5]==sample.data[5]&&sent.data[6]==0xA0);
  reset();visionControlBus=1;auto sampleBody=body;sampleBody.data[5]=bit?0xA0:0x80;
  visionControlObserveBody(sampleBody,1,100);
  assert(sendsA==1&&sentA.data[5]==sampleBody.data[5]&&sentA.data[6]==0xA0);
  reset();dmsOn=true;visionControlRequestDisabledState=false;sample.data[5]|=0x08;
  assert(dmsTransmit(sample));
  assert(sends==1&&sent.data[5]==(sample.data[5]&0xF7)&&sent.data[6]==sample.data[6]);
 }
 // In Park with inactive AP, selected Vision never sends a parked test clone.
 reset();dasAutopilotState4=2;visionControlCacheStock(0,stock.data,1,100);
 visionControlObserveStock(stock,1,false,100);assert(!sends);
 reset();visionControlBus=1;dasAutopilotState4=2;visionControlObserveBody(body,1,100);assert(!sendsA);
 // A frame already claimed by the DMS clone is not sent a second time.
 reset();visionControlCacheStock(0,stock.data,1,100);visionControlObserveStock(stock,1,true,100);assert(!sends);
 // Final admission rechecks expiration, AP, epoch and cancellation after mutex acquisition.
 for(auto hook:{releaseAp,expireRx,recover,settingOff,selectBody}){
  reset();visionControlCacheStock(0,stock.data,1,100);takeHook=hook;visionControlObserveStock(stock,1,false,100);assert(!sends&&!held);
  reset();visionControlBus=1;takeHook=hook;visionControlObserveBody(body,1,100);assert(!sendsA&&!held);
 }
 // Production Visual Speed Control remains active when the LAB menu is OFF.
 reset();visionControlCacheStock(0,stock.data,1,100);takeHook=labOff;visionControlObserveStock(stock,1,false,100);assert(sends==1&&!held);
 reset();visionControlBus=1;takeHook=labOff;visionControlObserveBody(body,1,100);assert(sendsA==1&&!held);
 // AP disengagement after the claim: the final DMS recheck fails, so nothing is sent.
 reset();dmsOn=true;visionControlCacheStock(0,stock.data,1,100);takeHook=releaseAp;
 {auto d=stock;d.data[5]|=0x08;assert(dmsTransmit(d));assert(sends==0&&visionControlTxOk==0&&dmsTxOk==0);}
 // Stale stock (AP still latched active) keeps the DMS send but preserves stock bit49.
 reset();dmsOn=true;visionControlCacheStock(0,stock.data,1,100);takeHook=expireRx;
 {auto d=stock;d.data[5]|=0x08;assert(dmsTransmit(d));assert(sends==1&&sent.data[6]==0xA2&&!(sent.data[5]&0x08)&&visionControlTxOk==0);}
 // Pre-observer delays retain actual received timestamp, including exact boundary and wrap.
 reset();fakeNow=lastDASStatusMillis=3101;visionControlCacheStock(0,stock.data,1,100);visionControlObserveStock(stock,1,false,100);assert(!sends&&visionControlStock[0].lastMs==100);
 reset();fakeNow=lastDASStatusMillis=3100;visionControlCacheStock(0,stock.data,1,100);visionControlObserveStock(stock,1,false,100);assert(sends==1);
 reset();fakeNow=20;lastDASStatusMillis=UINT32_MAX-20;visionControlCacheStock(0,stock.data,1,UINT32_MAX-20);visionControlObserveStock(stock,1,false,UINT32_MAX-20);assert(sends==1);
 // Transport and stock profile/epoch mismatch close only the new overlay admission.
 for(unsigned reason=0;reason<8;++reason){reset();visionControlCacheStock(0,stock.data,1,100);
  if(reason==0)canTxAdministrativeHold=true;if(reason==1)twaiReady=false;if(reason==2)busy=true;
  if(reason==3)canTxBarrierState.freshMask=1;if(reason==4)++canTxBarrierState.epoch;
  if(reason==5)dasAutopilotStateValid=false;if(reason==6)visionControlStock[0].profile=1;if(reason==7)visionControlRequestDisabledState=false;
  visionControlObserveStock(stock,1,false,100);assert(!sends);}
 reset();result=ESP_FAIL;visionControlCacheStock(0,stock.data,1,100);visionControlObserveStock(stock,1,false,100);assert(sends==1&&visionControlTxFail==1&&visionControlTxOk==0);
 reset();visionControlBus=1;mcpFail=true;visionControlObserveBody(body,1,100);assert(sendsA==1&&visionControlTxFail==1);
 // MUX1 is the only page eligible; standard-ID/DLC checks reject malformed templates.
 for(unsigned reason=0;reason<5;++reason){reset();auto bad=stock;bad.data[0]=reason==0?0:1;
  if(reason==1)bad.extd=true;if(reason==2)bad.rtr=true;if(reason==3)bad.data_length_code=7;if(reason==4)bad.identifier=0x399;
  visionControlObserveStock(bad,1,false,100);assert(!sends);}
}
'''
# The retry runs only after the RX drain and the second alert read of the loop.
task=runtime[runtime.index('static void canTaskTwai('):]
assert task.count('mux1RetryService();')==1
assert task.index('rxResult = rxBudget') < task.rindex('canTwaiHandleAlerts();') < task.index('mux1RetryService();') < task.index('twai_get_status_info')
with tempfile.TemporaryDirectory() as d:
 source=Path(d)/'vision3fd.cpp';exe=Path(d)/'vision3fd';source.write_text(code)
 subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-I',str(ROOT),str(source),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('Production Visual Speed Control actual runtime composition PASS')
