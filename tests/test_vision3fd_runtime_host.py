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
constexpr int ESP_OK=0,ESP_ERR_INVALID_ARG=1,ESP_ERR_INVALID_STATE=2,ESP_ERR_TIMEOUT=3,pdTRUE=1;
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
int subMsUs=0;
uint32_t lastDASStatusMillis=100;
int64_t esp_timer_get_time(){return fakeNow*1000+subMsUs;}
uint32_t millis(){return fakeNow;}
bool dasAutopilotStateValid=true;uint8_t dasAutopilotState4=3;
uint32_t apSinceMs=0;
bool driverMonitoringControlSnapshot(){return dmsOn;}
bool activeProfileDmsNagSupported(){return true;}
void nagApGateSnapshot(bool& valid,bool& active,uint32_t& since){
 valid=dasAutopilotStateValid;active=dasAutopilotState4>=3&&dasAutopilotState4<=6;since=apSinceMs;}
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
twai_message_t sent{};int sends=0;esp_err_t result=0;
constexpr int TWAI_STATE_RUNNING=1;
struct twai_status_info_t{int state=TWAI_STATE_RUNNING;uint32_t msgs_to_tx=0,msgs_to_rx=0,tx_failed_count=0,arb_lost_count=0,tx_error_counter=0,rx_error_counter=0;} status;
esp_err_t twai_transmit(const twai_message_t*f,int wait){assert(held&&wait==0&&f->flags==TWAI_MSG_FLAG_SS);sent=*f;++sends;if(result==ESP_OK)++status.msgs_to_tx;return result;}
esp_err_t can3fdTimingTransmit(const twai_message_t*f,int wait,uint8_t){return twai_transmit(f,wait);}
#if __has_include("vision_speed_control_pure.h")
#include "vision_speed_control_pure.h"
#endif
bool visionControlRequestDisabledState=true;uint8_t visionControlBus=0;
VisionControlStockPure visionControlStock[2]{};
uint32_t visionControlTxOk=0,visionControlTxFail=0;
uint32_t visionControlGeneration=1;
'''
code+=r'''
#include <algorithm>
using std::min;
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
'''
code+=core[core.index('static constexpr uint8_t CAN_B_TX_TRACE_CAPACITY'):core.index('static void canBTraceReset()')]
code+=core[core.index('struct CanTwaiErrorAlertWindow'):core.index('static portMUX_TYPE canRecoveryMux')]
code+=core[core.index('static CanTwaiErrorAlertWindow canTwaiErrorAlertWindow'):core.index('static bool mcpSpiStarted')]
code+=r'''
constexpr uint32_t TWAI_ALERT_BUS_OFF=8;
uint32_t pendingAlerts=0,faultDuringStatus=0;
esp_err_t statusResult=ESP_OK;
esp_err_t twai_get_status_info(twai_status_info_t*s){
 *s=status;pendingAlerts|=faultDuringStatus;faultDuringStatus=0;return statusResult;}
void(*alertHook)()=nullptr; // Controller state change that lands during an alert read.
esp_err_t twai_read_alerts(uint32_t*a,int wait){assert(!wait);if(alertHook){auto h=alertHook;alertHook=nullptr;h();}*a=pendingAlerts;pendingAlerts=0;return ESP_OK;}
uint32_t canTwaiBusOffCount=0;
void recordTwaiBusOffSnapshot(const twai_status_info_t&,uint32_t){}
'''
code+=logic[logic.index('static constexpr uint8_t MUX1_RETRY_MAX'):logic.index('// Profile autopilot-control clones on CAN B.')]
code+=runtime[runtime.index('static void canTwaiResetErrorAlertWindow'):runtime.index('static void canATraceFreezeBusOff')]
code+=runtime[runtime.index('static void canTwaiHandleAlerts()'):runtime.index('static void canTaskMcp(')]
for name in ('visionControlSupported','visionControlBusSupported','visionControlBusSnapshot','visionControlRequestDisabled','visionControlGateOpen','visionControlApplyFinal','visionControlRecordTx','visionControlCacheStock'):
 if re.search(r'^static\s+[^;{}]*?\b'+name+r'\(',logic,re.M): code+=function(name)
for name in ('getBit','dmsControlActive','dmsApplyFinal','autopilotControlTransportReady','autopilotControlAdmissionOpen',
             'autopilotControlTransmitLocked','mux1DisplayTransmit','dmsTransmit',
             'visionControlObserveStock','visionControlObserveBody'):
 code+=function(name)
code+=function('mux1CancelPendingLocked')+function('mux1RetryService')
code+=function('mux1ObserveAny3fd')+function('mux1KeepaliveSafeWindow')
code+=function('mux1KeepaliveObserveStock')+function('mux1KeepaliveService')
code+=re.search(r'^static constexpr uint8_t\s+TWAI_RX_RETRY_SERVICE_FRAMES = \d+;$',logic,re.M).group(0)+'\n'
code+=function('mux1DrainFastPath')
code+=r'''
void reset(uint32_t now=100){fakeNow=lastDASStatusMillis=now;canTxBarrierState={1,3};
 apSinceMs=millis()-DMS_AP_ENGAGE_DELAY_MS_PURE;
 canTwaiResetErrorAlertWindow();mux1BackoffUntilUs=0;subMsUs=0;status={};statusResult=ESP_OK;pendingAlerts=faultDuringStatus=0;
 activeVehicleProfile=3;activeVehicleTopologyValue=2;dasAutopilotStateValid=true;dasAutopilotState4=3;
 labMenuEnabled=twaiReady=mcpReady=admission=true;canTxAdministrativeHold=busy=mcpFail=false;takeHook=nullptr;
 generation=1;dmsOn=false;dmsTxOk=dmsTxFail=0;dmsLastTxValid=false;sends=sendsA=tracesA=0;canBTxTraceSeq=0;result=0;
 visionControlRequestDisabledState=true;visionControlBus=0;visionControlTxOk=visionControlTxFail=0;
 visionControlStock[0]={};visionControlStock[1]={};
 mux1KeepaliveLastTxUs=0;mux1KeepaliveDeferredSlotMs=0;dmsClearedLastOkValid=false;dmsClearedMaxGapMs=0;
 dmsTxFailBackoffCount=dmsTxFailTimeoutCount=dmsTxFailOtherCount=0;
 mux1BackoffBusErrorCount=mux1BackoffErrPassCount=mux1BackoffBusOffCount=0;mux1RetryExhaustedCount=0;
 mux1KeepaliveDeferredCount=mux1KeepaliveCollisionCount=mux1IsolatedShotCount=0;
 mux1LastBusFaultUs=mux1IsolatedShotLastTryUs=-MUX1_ISOLATED_SHOT_GAP_US;alertHook=nullptr;}
void releaseAp(){dasAutopilotState4=2;}
void expireRx(){fakeNow=3101;lastDASStatusMillis=3101;}
void recover(){++canTxBarrierState.epoch;}
void settingOff(){visionControlRequestDisabledState=false;++generation;}
void labOff(){labMenuEnabled=false;}
void selectBody(){visionControlBus=1;++generation;}
void apOffOn(){mux1CancelPendingLocked();}
void alert(uint32_t mask){pendingAlerts|=mask;canTwaiHandleAlerts();}
void lose(){
 if(status.msgs_to_tx){--status.msgs_to_tx;++status.tx_failed_count;++status.arb_lost_count;}
 alert(TWAI_ALERT_TX_FAILED);
}
void crossExpiry(){++fakeNow;}
int main(){
 twai_message_t stock;stock.data[6]=0xA2;
 // The DMS mux1 clone composes bit43 clearing with the independent Vision policy.
 reset();dmsOn=true;visionControlCacheStock(0,stock.data,1,100);
 auto dmsStock=stock;dmsStock.data[5]|=0x08;
 assert(dmsTransmit(dmsStock));
 assert(sends==1&&sent.data[6]==0xA0&&sent.data[5]==0x80&&visionControlTxOk==1&&dmsTxOk==1&&dmsLastTxValid);
 assert(dmsStock.data[6]==0xA2&&dmsStock.data[5]==0x88);
 // A Vision retry can cross the DMS engagement threshold. Re-evaluate and account for both overlays.
 reset();dmsOn=true;apSinceMs=millis()-14999u;visionControlCacheStock(0,dmsStock.data,1,millis());
 assert(!dmsTransmit(dmsStock));visionControlObserveStock(dmsStock,1,false);
 assert(sends==1&&sent.data[5]==0x88&&!dmsTxOk);
 lose();fakeNow+=2;mux1RetryService();
 assert(sends==2&&sent.data[5]==0x80&&sent.data[6]==0xA0&&visionControlTxOk==2&&dmsTxOk==1);
 lose();fakeNow+=2;mux1RetryService();assert(sends==3&&dmsTxOk==2&&sent.data[5]==0x80);
 // DMS inactive, bit43 already clear, or a non-mux1 page: frame not claimed, nothing sent.
 reset();visionControlRequestDisabledState=false;assert(!dmsTransmit(dmsStock));assert(!sends);
 reset();dmsOn=true;assert(!dmsTransmit(stock));assert(!sends);
 reset();dmsOn=true;{auto mux2=dmsStock;mux2.data[0]=2;assert(!dmsTransmit(mux2));assert(!sends);}
 // With Vision deselected the DMS clone changes bit43 only.
 reset();dmsOn=true;visionControlRequestDisabledState=false;assert(dmsTransmit(dmsStock));
 assert(sends==1&&sent.data[5]==0x80&&sent.data[6]==0xA2);
 for(int i=0;i<8;++i)if(i!=5)assert(sent.data[i]==dmsStock.data[i]);
 // A failed DMS enqueue still claims the frame and is counted.
 reset();dmsOn=true;result=ESP_FAIL;assert(dmsTransmit(dmsStock));assert(dmsTxFail==1&&dmsTxOk==0&&dmsTxFailOtherCount==1);
 can_frame body;
 // Only passive/bus errors pause both CAN-B clone paths. A later error restarts the full window.
 for(auto alert:{TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_ERROR}){
  const unsigned pauseMs=alert==TWAI_ALERT_BUS_ERROR?250:1000;
  reset(UINT32_MAX-500);status.tx_error_counter=MUX1_ISOLATED_SHOT_TEC_LIMIT; // High TEC: no isolated shot.
  visionControlCacheStock(0,stock.data,1,millis());
  canTwaiObserveErrorAlerts(alert,false,millis());
  dmsOn=true;assert(dmsTransmit(dmsStock));assert(!sends&&!canBTxTraceSeq&&!held);
  assert(dmsTxFail==1&&dmsTxFailBackoffCount==1); // TEC-blocked shot also counts as backoff.
  dmsOn=false;fakeNow+=pauseMs-1;visionControlObserveStock(stock,1,false);assert(!sends);
  canTwaiObserveErrorAlerts(alert,false,millis());
  fakeNow+=100;
  canTwaiErrorAlertWindow = {}; // resetRuntimeStats clears diagnostics mid-backoff.
  fakeNow+=pauseMs-101;dmsOn=true;assert(dmsTransmit(dmsStock));assert(!sends);
  canTwaiObserveErrorAlerts(TWAI_ALERT_TX_FAILED,false,millis());
  ++fakeNow;assert(dmsTransmit(dmsStock));assert(sends==1&&dmsTxOk==1);
  dmsOn=false;visionControlObserveStock(stock,1,false);assert(sends==2);
  canTwaiObserveErrorAlerts(alert,false,millis());
  visionControlBus=1;visionControlObserveBody(body,1);assert(sendsA==1);
  visionControlBus=0;visionControlObserveStock(stock,1,false);assert(sends==2);
  canTwaiResetErrorAlertWindow(); // Restart cannot shorten the live pause.
  fakeNow+=pauseMs-1;visionControlObserveStock(stock,1,false);assert(sends==2);
  ++fakeNow;
  visionControlObserveStock(stock,1,false);assert(sends==3);
 }
 // A stray bus error cannot shorten an active error-passive pause.
 reset();alert(TWAI_ALERT_ERR_PASS);fakeNow+=100;alert(TWAI_ALERT_BUS_ERROR);
 fakeNow+=899;assert(!autopilotControlAdmissionOpen());
 ++fakeNow;assert(autopilotControlAdmissionOpen());
 // Resend the newest clone, single-shot, at most ten times with graduated spacing even with pending RX.
 for(bool dms:{false,true}){
  auto arm=[&](uint32_t now=100,bool queued=false){reset(now);
   status.msgs_to_tx=queued;status.tx_failed_count=UINT32_MAX-9;status.arb_lost_count=UINT32_MAX;
   dmsOn=dms;visionControlCacheStock(0,dmsStock.data,1,millis());
   if(dms)assert(dmsTransmit(dmsStock));else visionControlObserveStock(dmsStock,1,false);
   assert(sends==1);};
  arm();const auto first=sent;status.msgs_to_rx=12;
  const int expectedSpacingUs[10]={300,300,300,1000,1000,1000,2000,2000,2000,2000};
  for(int i=1;i<=10;++i){lose();mux1RetryService();assert(sends==i&&!mux1RetryReadyNow()); // Not in the failing tick.
   const int waitUs=expectedSpacingUs[i-1];
   fakeNow+=(waitUs-1)/1000;subMsUs=(waitUs-1)%1000;
   lose();mux1RetryService();assert(sends==i&&!mux1RetryReadyNow()); // Repeated alert neither sends nor restarts wait.
   if(subMsUs==999){++fakeNow;subMsUs=0;}else ++subMsUs;
   assert(mux1RetryReadyNow());
   mux1RetryService();mux1RetryService();assert(sends==i+1&&canBTxTraceSeq==unsigned(sends)&&!held);
   assert(!memcmp(sent.data,first.data,8)&&sent.flags==TWAI_MSG_FLAG_SS);
   ++fakeNow;subMsUs=0;}
  lose();fakeNow+=3;mux1RetryService();assert(sends==11&&!mux1Retry.left&&mux1RetryExhaustedCount==1);
  assert(visionControlTxOk==11&&!visionControlTxFail&&dmsTxOk==(dms?11u:0u)&&!dmsTxFail);
  // Crossing one millisecond tick with sub-ms spacing, including millis() rollover.
  arm(UINT32_MAX);subMsUs=800;lose();++fakeNow;subMsUs=99;mux1RetryService();assert(sends==1);
  subMsUs=100;mux1RetryService();assert(sends==2);
  arm(UINT32_MAX-10);lose();fakeNow+=81;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  // Initial barrier busy or TX queue timeout arms immediate/spaced retry instead of dropping the cycle.
  reset();dmsOn=dms;visionControlCacheStock(0,dmsStock.data,1,millis());busy=true;
  if(dms)assert(dmsTransmit(dmsStock));else visionControlObserveStock(dmsStock,1,false);
  assert(!sends&&mux1Retry.left==10&&mux1Retry.due&&mux1RetryReadyNow()&&!held);
  assert(dmsTxFailTimeoutCount==unsigned(dms));
  busy=false;mux1RetryService();assert(sends==1&&mux1Retry.left==9&&!mux1Retry.due);
  status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  // Busy initial retry cancels cleanly if epoch/generation/AP changes before the lock frees.
  reset();dmsOn=dms;visionControlCacheStock(0,dmsStock.data,1,millis());busy=true;
  if(dms)assert(dmsTransmit(dmsStock));else visionControlObserveStock(dmsStock,1,false);
  assert(!sends&&mux1Retry.left==10&&mux1Retry.due);
  busy=false;recover();mux1RetryService();assert(!sends&&!mux1Retry.left);
  // Initial twai_transmit timeout also arms spaced retry.
  reset();dmsOn=dms;visionControlCacheStock(0,dmsStock.data,1,millis());result=ESP_ERR_TIMEOUT;
  if(dms)assert(dmsTransmit(dmsStock));else visionControlObserveStock(dmsStock,1,false);
  assert(sends==1&&mux1Retry.left==10&&mux1Retry.due);
  result=ESP_OK;mux1RetryService();assert(sends==1);
  subMsUs=300;mux1RetryService();assert(sends==2&&mux1Retry.left==9&&!mux1Retry.due);
  // An old alert cannot claim a later enqueue, even if both stock frames arrived in one drain.
  arm();status.msgs_to_tx=0;++status.tx_failed_count;++status.arb_lost_count;
  auto next=dmsStock;next.data[1]=0x57;visionControlCacheStock(0,next.data,1,millis());
  if(dms)assert(dmsTransmit(next));else visionControlObserveStock(next,1,false);
  alert(TWAI_ALERT_TX_FAILED);fakeNow+=2;mux1RetryService();assert(sends==2&&!mux1Retry.due);
  lose();fakeNow+=2;mux1RetryService();assert(sends==3&&sent.data[1]==0x57);
  // The clone succeeded and another CAN-B frame then failed before alerts were read.
  for(auto id:{0x3C2,0x238,0x7FF}){
   arm();status.msgs_to_tx=0;auto other=stock;other.identifier=id;
   canBTraceRecordTx(&other,ESP_OK);++status.msgs_to_tx;lose();fakeNow+=2;mux1RetryService();
   assert(sends==2&&sent.identifier==0x3FD);
  }
  // Initial enqueue can share the queue. Busy TX and barrier defer without spending budget.
  arm(100,true);lose();++fakeNow;mux1RetryService();assert(sends==1&&mux1Retry.due&&mux1Retry.left==10&&!held);
  status.msgs_to_tx=0;busy=true;mux1RetryService();assert(sends==1&&mux1Retry.due&&mux1Retry.left==10&&!held);
  busy=false;mux1RetryService();assert(sends==2&&mux1Retry.left==9&&!held);
  // A nonblocking enqueue can also time out after the queue check.
  arm();lose();++fakeNow;result=ESP_ERR_TIMEOUT;mux1RetryService();assert(sends==2&&mux1Retry.left==9);
  result=ESP_OK;mux1RetryService();assert(sends==2);++fakeNow;mux1RetryService();assert(sends==3);
  arm();status.msgs_to_tx=0;++status.tx_failed_count;alert(TWAI_ALERT_TX_FAILED);
  ++fakeNow;mux1RetryService();assert(sends==2); // No arbitration loss.
  arm();status.msgs_to_tx=0;status.tx_failed_count+=2;mux1RetryService();assert(mux1Retry.due);
  ++fakeNow;mux1RetryService();assert(sends==2); // Polled failures without an alert.
  arm();status.state=0;lose();++fakeNow;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  arm();statusResult=ESP_FAIL;lose();fakeNow+=2;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  arm();lose();canTwaiResetErrorAlertWindow();fakeNow+=2;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  // An idle queue with no new failure ends the retry.
  arm();status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  for(int i=0;i<81;++i){++fakeNow;mux1RetryService();}assert(sends==1);
  arm();lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  for(int i=0;i<81;++i){++fakeNow;mux1RetryService();}assert(sends==2);
  // Bus error, error-passive and bus-off cancel, with or before/after TX_FAILED.
  for(uint32_t fault:{TWAI_ALERT_BUS_ERROR,TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_OFF,
                      TWAI_ALERT_BUS_ERROR|TWAI_ALERT_ERR_PASS})for(int order=0;order<3;++order){
   arm();if(order==1)lose();
   alert(fault|(order==0?TWAI_ALERT_TX_FAILED:0u));
   if(order==2)lose();
   assert(!mux1Retry.left);fakeNow+=2;mux1RetryService();assert(sends==1);
   assert(!autopilotControlAdmissionOpen());canTwaiResetErrorAlertWindow();
   fakeNow+=(fault==TWAI_ALERT_BUS_ERROR?250:1000)-3;assert(!autopilotControlAdmissionOpen());
   ++fakeNow;assert(autopilotControlAdmissionOpen());mux1RetryService();assert(sends==1);
   arm();for(int i=0;i<2;++i){lose();fakeNow+=2;mux1RetryService();}
   lose();fakeNow+=2;faultDuringStatus=fault;mux1RetryService();
   assert(sends==3&&!held&&!mux1Retry.left&&!autopilotControlAdmissionOpen());
  }
  // Every cancellation or closed gate ends the retry for good, also when it lands during the mutex take.
  for(int reason=0;reason<9;++reason){
   arm();lose();fakeNow+=2;
   if(reason==0)mux1CancelPendingLocked();if(reason==1)recover();if(reason==2)canTxAdministrativeHold=true;
   if(reason==3)twaiReady=false;if(reason==4)admission=false;if(reason==5)releaseAp();
   if(reason==6)status.state=0;if(reason==7)takeHook=apOffOn;if(reason==8)takeHook=recover;
   mux1RetryService();assert(sends==1&&!held&&!mux1Retry.left);
   canTxAdministrativeHold=false;status.state=TWAI_STATE_RUNNING;twaiReady=admission=true;dasAutopilotState4=3;
   lose();fakeNow+=2;mux1RetryService();assert(sends==1);
  }
  arm();result=ESP_FAIL;lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  assert(visionControlTxOk==1&&visionControlTxFail==1&&dmsTxOk==unsigned(dms)&&dmsTxFail==unsigned(dms));
  result=0;lose();fakeNow+=2;mux1RetryService();assert(sends==2);
  // Age limit: 80 ms still sends, 81 ms does not.
  arm();fakeNow+=79;lose();++fakeNow;mux1RetryService();assert(sends==2);
  arm();lose();fakeNow+=80;takeHook=crossExpiry;mux1RetryService();assert(sends==1&&!held&&!mux1Retry.left);
  arm();fakeNow+=80;lose();++fakeNow;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  // A newer stock frame replaces the pending retry with its own data and a full budget.
  arm();lose();fakeNow+=2;mux1RetryService();lose();
  auto newer=dmsStock;newer.data[1]=0x5A;visionControlCacheStock(0,newer.data,1,millis());
  if(dms)assert(dmsTransmit(newer));else visionControlObserveStock(newer,1,false);
  assert(sends==3);fakeNow+=2;mux1RetryService();assert(sends==3);
  for(int i=0;i<11;++i){lose();fakeNow+=2;mux1RetryService();}assert(sends==13&&sent.data[1]==0x5A);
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
 // +15 ms double-send confirm and 120 ms low-frequency single-shot keepalive.
 {
  auto rxStock=[&](const twai_message_t& m,bool transmit=true){
   if(!mux1BusPhase.hasLast)mux1ObserveAny3fd(millis()-500u, true);
   mux1ObserveAny3fd(millis(), true);
   visionControlCacheStock(0,m.data,canTxBarrierState.epoch,millis());
   mux1KeepaliveObserveStock(m,canTxBarrierState.epoch,millis());
   if(transmit)dmsTransmit(m,millis());
  };
  // A due retry defers keepalive even when the TX queue is empty.
  reset();dmsOn=true;rxStock(dmsStock);lose();fakeNow+=15;
  assert(mux1Retry.left&&mux1Retry.due&&!status.msgs_to_tx);
  mux1KeepaliveService();assert(sends==1&&mux1Keepalive.valid);
  reset();dmsOn=true;rxStock(dmsStock);assert(sends==1&&dmsTxOk==1&&mux1Keepalive.valid);
  fakeNow+=15;
  status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  // Confirm fires at +15 ms, composes Vision bit49, single-shot, arms bounded keepalive retry.
  mux1KeepaliveService();
  assert(sends==2&&dmsTxOk==2&&visionControlTxOk==2&&sent.flags==TWAI_MSG_FLAG_SS&&
         sent.data[5]==0x80&&sent.data[6]==0xA0&&mux1Retry.left==3&&mux1Retry.fromKeepalive&&!held);
  // Confirm/keepalive retry clears immediately on TX completion.
  status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  // Periodic keepalive every 120 ms thereafter.
  fakeNow+=119;mux1KeepaliveService();assert(sends==2);
  ++fakeNow;mux1KeepaliveService();assert(sends==3&&dmsTxOk==3&&sent.flags==TWAI_MSG_FLAG_SS&&mux1Retry.left==3);
  status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  // Confirm and keepalive retry up to 3 times (500/1500/2000 us) on clean arbitration loss, bounded by 15 ms window.
  fakeNow+=120;mux1KeepaliveService();assert(sends==4&&mux1Retry.left==3&&mux1Retry.fromKeepalive);
  lose();subMsUs=499;mux1RetryService();assert(sends==4);
  subMsUs=500;mux1RetryService();assert(sends==5&&mux1Retry.left==2&&dmsTxOk==5);
  lose();fakeNow+=1;subMsUs=999;mux1RetryService();assert(sends==5);
  ++fakeNow;subMsUs=0;mux1RetryService();assert(sends==6&&mux1Retry.left==1&&dmsTxOk==6);
  lose();fakeNow+=1;subMsUs=999;mux1RetryService();assert(sends==6);
  ++fakeNow;subMsUs=0;mux1RetryService();assert(sends==7&&mux1Retry.left==0&&dmsTxOk==7);
  assert(!mux1RetryExhaustedCount); // Keepalive retry budget is not the MUX1_RETRY_MAX budget.
  lose();fakeNow+=2;subMsUs=0;mux1RetryService();assert(sends==7&&!mux1Retry.left);
  // Busy TX queue or barrier defers without dropping keepalive.
  fakeNow+=114;status.msgs_to_tx=1;mux1KeepaliveService();assert(sends==7&&mux1Keepalive.valid);
  status.msgs_to_tx=0;busy=true;mux1KeepaliveService();assert(sends==7&&mux1Keepalive.valid);
  busy=false;mux1KeepaliveService();assert(sends==8&&dmsTxOk==8);
  status.msgs_to_tx=0;mux1RetryService();assert(!mux1Retry.left);
  // Newer stock frame refreshes payload and resets schedule to +15 ms.
  auto newer=dmsStock;newer.data[1]=0x3C;
  rxStock(newer);assert(sends==9);status.msgs_to_tx=0;mux1RetryService();
  fakeNow+=14;mux1KeepaliveService();assert(sends==9);
  ++fakeNow;mux1KeepaliveService();assert(sends==10&&sent.data[1]==0x3C&&sent.data[5]==0x80);
  status.msgs_to_tx=0;mux1RetryService();
  // Stock frame with bit43=0 cancels keepalive immediately.
  rxStock(stock,false);assert(!mux1Keepalive.valid);
  fakeNow+=200;mux1KeepaliveService();assert(sends==10);
  // Keepalive retry stops on bus fault or 15 ms armed age limit.
  reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=15;mux1KeepaliveService();assert(sends==1);
  lose();alert(TWAI_ALERT_BUS_ERROR);assert(!mux1Retry.left&&!mux1Keepalive.valid);
  assert(mux1KeepaliveCollisionCount==1&&mux1BackoffBusErrorCount==1);
  // A BUS_ERROR outside the 3 ms window is not attributed to the keepalive.
  reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=15;mux1KeepaliveService();assert(sends==1);
  fakeNow+=4;alert(TWAI_ALERT_BUS_ERROR);assert(!mux1KeepaliveCollisionCount);
  reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=15;mux1KeepaliveService();assert(sends==1);
  lose();fakeNow+=16;mux1RetryService();assert(sends==1&&!mux1Retry.left);
  // Multi-mux 0x3FD phase avoidance: 125 ms round-robin muxes defer the colliding 375 ms keepalive.
  reset();dmsOn=true;
  mux1ObserveAny3fd(100, false);fakeNow=225;mux1ObserveAny3fd(225, false); // Learn 125 ms cadence.
  fakeNow=350;rxStock(dmsStock);assert(sends==1);status.msgs_to_tx=0;mux1RetryService();
  fakeNow=365;mux1KeepaliveService();assert(sends==2);status.msgs_to_tx=0;mux1RetryService(); // +15 ms safe
  fakeNow=475;mux1ObserveAny3fd(475, false); // mux2 at +125 ms
  fakeNow=485;mux1KeepaliveService();assert(sends==3);status.msgs_to_tx=0;mux1RetryService(); // +135 ms (10 ms after mux2) safe
  fakeNow=600;mux1ObserveAny3fd(600, false); // mux3 at +250 ms
  fakeNow=605;mux1KeepaliveService();assert(sends==4);status.msgs_to_tx=0;mux1RetryService(); // +255 ms (5 ms after mux3) safe
  // At +375 ms (t=725, 125 ms after mux3), mux0 is due -> keepalive MUST defer!
  fakeNow=725;mux1KeepaliveService();assert(sends==4&&mux1Keepalive.valid);
  mux1ObserveAny3fd(725, false); // mux0 arrives at t=725
  fakeNow=727;mux1KeepaliveService();assert(sends==4); // < 3 ms post-non-mux1 guard
  fakeNow=728;mux1KeepaliveService();assert(sends==5); // 3 ms after mux0 -> fires safely!
  assert(mux1KeepaliveDeferredCount==1); // One deferred slot, counted once.
  status.msgs_to_tx=0;mux1RetryService();
  // Guard band never stalls permanently if stock 0x3FD stops arriving (> period + 12 ms).
  reset();dmsOn=true;
  mux1ObserveAny3fd(100, false);fakeNow=225;rxStock(dmsStock, false); // period=125
  fakeNow=350;mux1KeepaliveService();assert(!sends); // 125 ms since 225 -> guarded
  fakeNow=362;mux1KeepaliveService();assert(!sends); // 137 ms -> still guarded
  fakeNow=363;mux1KeepaliveService();assert(sends==1); // 138 ms > 125+12 -> unblocked!
  // Cached stock before DMS 15s threshold activates keepalive once threshold passes.
  reset();dmsOn=true;apSinceMs=millis()-14980u;rxStock(dmsStock,false);
  fakeNow+=15;mux1KeepaliveService();assert(!sends&&mux1Keepalive.valid);
  fakeNow+=5;mux1KeepaliveService();assert(sends==1&&dmsTxOk==1&&sent.data[5]==0x80);
  // Bus faults (including late fault during status) cancel keepalive.
  for(uint32_t fault:{TWAI_ALERT_BUS_ERROR,TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_OFF}){
   reset();dmsOn=true;rxStock(dmsStock,false);alert(fault);
   assert(!mux1Keepalive.valid);fakeNow+=15;mux1KeepaliveService();assert(!sends);
   reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=15;faultDuringStatus=fault;
   mux1KeepaliveService();assert(!sends&&!held&&!mux1Keepalive.valid);
  }
  // Generation/epoch/gate cancellations stop keepalive cleanly.
  for(int reason=0;reason<7;++reason){
   reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=15;
   if(reason==0)mux1CancelPendingLocked();if(reason==1)recover();if(reason==2)canTxAdministrativeHold=true;
   if(reason==3)twaiReady=false;if(reason==4)admission=false;if(reason==5)takeHook=releaseAp;
   if(reason==6)status.state=0;
   // Closed admission only pauses; every other reason cancels.
   mux1KeepaliveService();assert(!sends&&!held&&mux1Keepalive.valid==(reason==4));
   if(reason==4){admission=true;mux1KeepaliveService();assert(sends==1);}
  }
  // Stock received during bus-error backoff resumes keepalive once the backoff ends.
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=100;rxStock(dmsStock);
  assert(sends==1&&mux1IsolatedShotCount==1&&!mux1Retry.left);status.msgs_to_tx=0;
  fakeNow+=149;mux1KeepaliveService();assert(sends==1&&mux1Keepalive.valid);
  ++fakeNow;mux1KeepaliveService();assert(sends==2&&sent.data[5]==0x80);
  // One 500 ms stock cycle: nothing is sent close to the next stock frame.
  reset();dmsOn=true;rxStock(dmsStock);assert(sends==1);
  for(int ms=1,expected=1;ms<500;++ms){
   status.msgs_to_tx=0;++fakeNow;mux1RetryService();mux1KeepaliveService();
   if(ms==15||ms==135||ms==255||ms==375)++expected;
   assert(sends==expected);
  }
  assert(!mux1Keepalive.valid);
  // AP inactive or DMS toggle off pauses without sending.
  reset();dmsOn=true;rxStock(dmsStock,false);releaseAp();fakeNow+=15;mux1KeepaliveService();assert(!sends&&mux1Keepalive.valid);
  reset();dmsOn=true;rxStock(dmsStock,false);dmsOn=false;fakeNow+=15;mux1KeepaliveService();assert(!sends&&mux1Keepalive.valid);
  // Max age boundary (410 ms) and millis() wraparound.
  reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=410;mux1KeepaliveService();assert(sends==1);
  reset();dmsOn=true;rxStock(dmsStock,false);fakeNow+=411;mux1KeepaliveService();assert(!sends&&!mux1Keepalive.valid);
  reset(UINT32_MAX-5);dmsOn=true;rxStock(dmsStock,false);
  fakeNow=8;lastDASStatusMillis=8;mux1KeepaliveService();assert(!sends);
  fakeNow=9;lastDASStatusMillis=9;mux1KeepaliveService();assert(sends==1&&sent.data[5]==0x80);
 }
 // P3: unknown 0x3FD cadence defers keepalive; both of the last two gaps are guarded.
 reset();assert(!mux1KeepaliveSafeWindow(100));
 mux1ObserveAny3fd(100,true);assert(!mux1BusPhase.periodMs&&!mux1KeepaliveSafeWindow(150));
 reset();dmsOn=true;mux1ObserveAny3fd(millis(),true);mux1KeepaliveObserveStock(dmsStock,1,millis());
 fakeNow+=15;mux1KeepaliveService();assert(!sends&&mux1Keepalive.valid&&mux1KeepaliveDeferredCount==1);
 ++fakeNow;mux1KeepaliveService();assert(!sends&&mux1KeepaliveDeferredCount==1);
 reset();for(uint32_t t:{1000u,1100u,1250u,1350u,1500u})mux1ObserveAny3fd(t,false); // 100/150 alternation
 assert(mux1BusPhase.periodMs==150&&mux1BusPhase.prevPeriodMs==100);
 assert(mux1KeepaliveSafeWindow(1560)&&mux1KeepaliveSafeWindow(1613)&&mux1KeepaliveSafeWindow(1663));
 assert(!mux1KeepaliveSafeWindow(1588)&&!mux1KeepaliveSafeWindow(1600)&&!mux1KeepaliveSafeWindow(1612)); // 100 +/- 12
 assert(!mux1KeepaliveSafeWindow(1638)&&!mux1KeepaliveSafeWindow(1662));                             // 150 +/- 12
 mux1ObserveAny3fd(2200,false);assert(!mux1BusPhase.periodMs&&!mux1BusPhase.prevPeriodMs&&!mux1KeepaliveSafeWindow(2300));
 // P1: backoff reasons are bucketed by the strongest alert of the batch.
 reset();alert(TWAI_ALERT_BUS_ERROR);alert(TWAI_ALERT_ERR_PASS);alert(TWAI_ALERT_BUS_ERROR|TWAI_ALERT_ERR_PASS);
 alert(TWAI_ALERT_BUS_OFF);canTwaiObserveErrorAlerts(0u,true,millis());alert(TWAI_ALERT_TX_FAILED);
 assert(mux1BackoffBusErrorCount==1&&mux1BackoffErrPassCount==2&&mux1BackoffBusOffCount==2);
 // P1: largest gap between successful cleared clones, restarted when DMS/bit43 stops needing a clone.
 reset();dmsOn=true;assert(dmsTransmit(dmsStock));fakeNow+=120;assert(dmsTransmit(dmsStock));
 fakeNow+=50;assert(dmsTransmit(dmsStock));assert(dmsClearedMaxGapMs==120);
 assert(!dmsTransmit(stock));fakeNow+=5000;assert(dmsTransmit(dmsStock));assert(dmsClearedMaxGapMs==120);
 dmsOn=false;assert(!dmsTransmit(dmsStock));dmsOn=true;fakeNow+=5000;assert(dmsTransmit(dmsStock));
 fakeNow+=130;assert(dmsTransmit(dmsStock));assert(dmsClearedMaxGapMs==130&&dmsTxOk==6);
 // P2: an isolated BUS_ERROR at low TEC allows one single-shot clone of a newer stock frame, never retried.
 for(uint8_t tec:{0u,31u}){
  reset();dmsOn=true;status.tx_error_counter=tec;alert(TWAI_ALERT_BUS_ERROR);
  assert(mux1IsolatedShotArmed&&!autopilotControlAdmissionOpen());
  fakeNow+=10;assert(dmsTransmit(dmsStock));
  assert(sends==1&&sent.flags==TWAI_MSG_FLAG_SS&&sent.data[5]==0x80&&mux1IsolatedShotCount==1);
  assert(!mux1IsolatedShotArmed&&!mux1Retry.left&&!held&&dmsTxOk==1);
  lose();fakeNow+=2;mux1RetryService();assert(sends==1);             // The lost shot is not retried.
  status.msgs_to_tx=0;assert(dmsTransmit(dmsStock));assert(sends==1&&dmsTxFailBackoffCount==1); // One shot only.
  visionControlObserveStock(dmsStock,1,false);assert(sends==1);
  fakeNow+=237;assert(dmsTransmit(dmsStock));assert(sends==1); // +249 ms: still paused.
  ++fakeNow;assert(dmsTransmit(dmsStock));assert(sends==2&&mux1IsolatedShotCount==1); // Pause over: normal path.
 }
 // P2: high TEC, error-passive REC, a queued frame, an older stock frame or a non-DMS clone get no shot.
 for(int reason=-1;reason<4;++reason){
  reset(200);dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);
  if(reason==-1)status.rx_error_counter=TWAI_ERROR_PASSIVE_COUNTER;
  if(reason==0)status.tx_error_counter=MUX1_ISOLATED_SHOT_TEC_LIMIT;
  if(reason==1)status.msgs_to_tx=1;
  if(reason==2)assert(dmsTransmit(dmsStock,199));
  else if(reason==3){visionControlCacheStock(0,dmsStock.data,1,millis());visionControlObserveStock(dmsStock,1,false);}
  else assert(dmsTransmit(dmsStock));
  assert(!sends&&!held&&!mux1IsolatedShotCount&&!mux1Retry.left);
  assert(mux1IsolatedShotArmed==(reason>=2)); // Reasons 2/3 never reach the shot check.
  status.tx_error_counter=status.rx_error_counter=0;status.msgs_to_tx=0;
  if(reason<2){assert(dmsTransmit(dmsStock));assert(!sends);}
 }
 // P2: ERR_PASS, BUS_OFF, a repeated BUS_ERROR or an initial-send timeout keep the full stop.
 for(uint32_t fault:{TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_OFF,TWAI_ALERT_BUS_ERROR|TWAI_ALERT_ERR_PASS}){
  reset();dmsOn=true;alert(fault);assert(!mux1IsolatedShotArmed);
  fakeNow+=10;assert(dmsTransmit(dmsStock));assert(!sends);
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=5;alert(fault);assert(!mux1IsolatedShotArmed);
  fakeNow+=5;assert(dmsTransmit(dmsStock));assert(!sends);
  // A fault read during the shot's own status check cancels it (and starts the full pause).
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=5;faultDuringStatus=fault;
  assert(dmsTransmit(dmsStock));assert(!sends&&!held&&!mux1IsolatedShotArmed);
  fakeNow+=999;assert(!autopilotControlAdmissionOpen());
 }
 reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=5;alert(TWAI_ALERT_BUS_ERROR); // Inside the pause.
 assert(!mux1IsolatedShotArmed);assert(dmsTransmit(dmsStock));assert(!sends);
 reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=MUX1_ISOLATED_BUS_ERROR_GAP_MS-1;alert(TWAI_ALERT_BUS_ERROR);
 assert(!mux1IsolatedShotArmed);assert(dmsTransmit(dmsStock));assert(!sends);
 reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=MUX1_ISOLATED_BUS_ERROR_GAP_MS;alert(TWAI_ALERT_BUS_ERROR);
 assert(mux1IsolatedShotArmed);assert(dmsTransmit(dmsStock));assert(sends==1&&mux1IsolatedShotCount==1);
 reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);result=ESP_ERR_TIMEOUT;assert(dmsTransmit(dmsStock));
 assert(sends==1&&!mux1IsolatedShotCount&&!mux1Retry.left&&dmsTxFailTimeoutCount==1);
 result=ESP_OK;fakeNow+=2;mux1RetryService();assert(sends==1);
 // Review fix 1: shot attempts are >= 1000 ms apart on the monotonic us clock, measured from
 // the last real attempt, and neither a stats reset nor a TWAI restart forgets that history.
 reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);fakeNow+=240;assert(dmsTransmit(dmsStock));
 assert(sends==1&&mux1IsolatedShotCount==1);status.msgs_to_tx=0;
 fakeNow+=760;alert(TWAI_ALERT_BUS_ERROR);assert(!mux1IsolatedShotArmed); // 1000 ms after the fault, 760 ms after the try.
 assert(dmsTransmit(dmsStock));assert(sends==1);
 for(int edge=0;edge<2;++edge){ // 999.999 ms refused, 1000.000 ms allowed.
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);assert(dmsTransmit(dmsStock));assert(sends==1);status.msgs_to_tx=0;
  if(edge==0){fakeNow+=999;subMsUs=999;}else fakeNow+=1000;
  alert(TWAI_ALERT_BUS_ERROR);assert(mux1IsolatedShotArmed==(edge==1));
  assert(dmsTransmit(dmsStock));assert(sends==1+edge&&mux1IsolatedShotCount==1u+edge);
 }
 for(int edge=0;edge<2;++edge){ // The send-time limiter holds even if the shot is armed.
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);assert(dmsTransmit(dmsStock));assert(sends==1);status.msgs_to_tx=0;
  if(edge==0){fakeNow+=999;subMsUs=999;}else fakeNow+=1000;
  mux1BackoffUntilUs=mux1IsolatedShotDeadlineUs=esp_timer_get_time()+MUX1_BUS_ERROR_BACKOFF_US;
  mux1IsolatedShotArmed=true;mux1IsolatedShotArmedMs=millis();
  assert(dmsTransmit(dmsStock));assert(sends==1+edge);
 }
 for(int restart=0;restart<2;++restart){
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);assert(dmsTransmit(dmsStock));assert(sends==1);status.msgs_to_tx=0;
  if(restart)canTwaiResetErrorAlertWindow();else canTwaiErrorAlertWindow={}; // resetRuntimeStats() clears this.
  fakeNow+=400;alert(TWAI_ALERT_BUS_ERROR);assert(!mux1IsolatedShotArmed);
  assert(dmsTransmit(dmsStock));assert(sends==1&&mux1IsolatedShotCount==1);
 }
 // Review fix 2: alerts, then status, then alerts again right before enqueue, on every path.
 for(int flip=0;flip<3;++flip){ // Error passive (REC/TEC) or not running appears during the first alert read.
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);
  alertHook=flip==0?+[]{status.rx_error_counter=TWAI_ERROR_PASSIVE_COUNTER;}:
            flip==1?+[]{status.tx_error_counter=MUX1_ISOLATED_SHOT_TEC_LIMIT;}:+[]{status.state=0;};
  assert(dmsTransmit(dmsStock));assert(!sends&&!held&&!mux1IsolatedShotCount);
 }
 reset();dmsOn=true;alertHook=+[]{status.state=0;};assert(dmsTransmit(dmsStock));assert(!sends&&!held);
 for(uint32_t fault:{TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_OFF,TWAI_ALERT_BUS_ERROR}){ // First stock clone.
  reset();dmsOn=true;faultDuringStatus=fault;assert(dmsTransmit(dmsStock));
  assert(!sends&&!held&&!autopilotControlAdmissionOpen());
  reset();dmsOn=true;alertHook=+[]{pendingAlerts|=TWAI_ALERT_ERR_PASS;};assert(dmsTransmit(dmsStock));
  assert(!sends&&!held&&!autopilotControlAdmissionOpen());
 }
 // Review fix 3: a newer stock mux1 frame on an in-drain service slot supersedes the old retry,
 // even when it gets no DMS clone; other frames on that slot still service the retry.
 {
  auto old=dmsStock;old.data[1]=0x11;auto newer=stock;newer.data[1]=0x22; // newer: bit43 already clear.
  auto armOld=[&]{reset();dmsOn=true;assert(dmsTransmit(old));assert(sends==1);lose();fakeNow+=2;
   assert(mux1RetryReadyNow());};
  armOld();assert(!mux1DrainFastPath(newer,1,millis(),TWAI_RX_RETRY_SERVICE_FRAMES));
  assert(sends==1&&!mux1Retry.left);
  fakeNow+=2;mux1RetryService();assert(sends==1);
  armOld();auto newerDms=dmsStock;newerDms.data[1]=0x33;
  assert(mux1DrainFastPath(newerDms,1,millis(),TWAI_RX_RETRY_SERVICE_FRAMES));
  assert(sends==2&&sent.data[1]==0x33&&mux1Retry.left==MUX1_RETRY_MAX&&!mux1Retry.due);
  armOld();auto other=stock;other.identifier=0x3C2;
  assert(!mux1DrainFastPath(other,1,millis(),TWAI_RX_RETRY_SERVICE_FRAMES-1));assert(sends==1); // Not a slot.
  assert(!mux1DrainFastPath(other,1,millis(),TWAI_RX_RETRY_SERVICE_FRAMES));
  assert(sends==2&&sent.data[1]==0x11&&mux1Retry.left==MUX1_RETRY_MAX-1);
  armOld();pendingAlerts=TWAI_ALERT_BUS_ERROR; // Alerts are read before the in-drain retry.
  assert(!mux1DrainFastPath(other,1,millis(),TWAI_RX_RETRY_SERVICE_FRAMES));assert(sends==1&&!mux1Retry.left);
  auto mux2=dmsStock;mux2.data[0]=2;armOld();
  assert(!mux1DrainFastPath(mux2,1,millis(),TWAI_RX_RETRY_SERVICE_FRAMES));assert(sends==2&&sent.data[1]==0x11);
 }
 // Review fix 4: a keepalive-derived retry re-checks the phase guard (100 ms cadence, +/-12 ms).
 reset(1000);dmsOn=true;mux1ObserveAny3fd(900,false);mux1ObserveAny3fd(1000,true);
 visionControlCacheStock(0,dmsStock.data,1,1000);mux1KeepaliveObserveStock(dmsStock,1,1000);
 fakeNow=1087;mux1KeepaliveService();assert(sends==1&&mux1Retry.left==3&&mux1Retry.fromKeepalive);
 lose();fakeNow=1088;mux1RetryService();assert(sends==1&&mux1Retry.left==3); // 88 ms: inside the guard.
 fakeNow=1102;mux1RetryService();assert(sends==1);
 fakeNow=1103;mux1RetryService();assert(sends==1&&!mux1Retry.left); // 15 ms retry window ends.
 // Shared CAN-B pause seen by every generic TWAI wrapper: BUS_ERROR 250 ms, ERR_PASS/BUS_OFF 1000 ms.
 for(uint32_t fault:{TWAI_ALERT_BUS_ERROR,TWAI_ALERT_ERR_PASS,TWAI_ALERT_BUS_OFF}){
  const uint32_t pauseMs=fault==TWAI_ALERT_BUS_ERROR?250:1000;
  reset();assert(!canBTxBackoffActive());alert(fault);assert(canBTxBackoffActive());
  fakeNow+=pauseMs-1;subMsUs=999;assert(canBTxBackoffActive()&&!autopilotControlAdmissionOpen());
  ++fakeNow;subMsUs=0;assert(!canBTxBackoffActive()&&autopilotControlAdmissionOpen());
 }
 reset();canTwaiObserveErrorAlerts(0u,true,millis()); // Polled BUS_OFF without an alert.
 fakeNow+=999;assert(canBTxBackoffActive());++fakeNow;assert(!canBTxBackoffActive());
 // Round 3 fix 2: one fresh snapshot after the alert drain decides the shot, and readiness
 // itself reads no TWAI status (Summon priority makes twaiNonSummonAdmissionOpen read it).
 for(int over=0;over<2;++over){
  reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);
  alertHook=over?+[]{status.tx_error_counter=MUX1_ISOLATED_SHOT_TEC_LIMIT;}:
                 +[]{status.rx_error_counter=TWAI_ERROR_PASSIVE_COUNTER;};
  assert(dmsTransmit(dmsStock));assert(!sends&&!held&&!mux1IsolatedShotArmed);
 }
 reset();dmsOn=true;alert(TWAI_ALERT_BUS_ERROR);alertHook=+[]{admission=false;}; // A second queue read would refuse.
 assert(dmsTransmit(dmsStock));assert(sends==1&&mux1IsolatedShotCount==1); // The empty-queue snapshot decides.
 // Round 3 fix 3: an unused arm expires with its own 250 ms BUS_ERROR pause.
 reset();alert(TWAI_ALERT_BUS_ERROR);assert(mux1IsolatedShotDeadlineUs==mux1BackoffUntilUs);
 fakeNow+=249;subMsUs=999;assert(mux1IsolatedShotReady(millis())&&mux1IsolatedShotArmed);
 ++fakeNow;subMsUs=0;assert(!mux1IsolatedShotReady(millis())&&!mux1IsolatedShotArmed);
 mux1BackoffUntilUs=esp_timer_get_time()+MUX1_BUS_ERROR_BACKOFF_US; // Even if admission were closed again.
 dmsOn=true;assert(dmsTransmit(dmsStock));assert(!sends&&!mux1IsolatedShotCount);
 // Round 3 fix 4: the keepalive retry's phase/age checks use time sampled after the alert reads.
 reset(1000);dmsOn=true;mux1ObserveAny3fd(900,false);mux1ObserveAny3fd(1000,true);
 visionControlCacheStock(0,dmsStock.data,1,1000);mux1KeepaliveObserveStock(dmsStock,1,1000);
 fakeNow=1086;mux1KeepaliveService();assert(sends==1&&mux1Retry.left==3);
 lose();fakeNow=1087;alertHook=+[]{fakeNow=1088;}; // 87 ms is safe; time reaches 88 ms in the alert read.
 mux1RetryService();assert(sends==1&&mux1Retry.left==3&&!held);
 reset(1000);dmsOn=true;mux1ObserveAny3fd(500,true);mux1ObserveAny3fd(1000,true); // 500 ms cadence.
 visionControlCacheStock(0,dmsStock.data,1,1000);mux1KeepaliveObserveStock(dmsStock,1,1000);
 fakeNow=1409;mux1KeepaliveService();assert(sends==1&&mux1Retry.left==3);
 lose();fakeNow=1410;alertHook=+[]{++fakeNow;}; // Age 410 ms passes before, 411 ms after the alert read.
 mux1RetryService();assert(sends==1&&!mux1Retry.left&&!held);
}
'''
# The retry runs only after the RX drain and the second alert read of the loop.
task=runtime[runtime.index('static void canTaskTwai('):]
assert task.count('mux1RetryService();')==1
assert task.count('mux1KeepaliveService();')==1
fast=logic[logic.index('static bool mux1DrainFastPath('):logic.index('static void dmsObserveStock(')]
assert 'const bool mux1StockClaimed = mux1DrainFastPath(f, countryRxEpoch, stockRxMs, rxBudget);' in task
assert 'mux1ObserveAny3fd(stockRxMs, isMux1);' in fast
assert 'mux1KeepaliveObserveStock(f, countryRxEpoch, stockRxMs);' in fast
assert fast.index('mux1Retry.left = 0;') < fast.index('dmsTransmit(f, stockRxMs)') < fast.index('mux1RetryService();')
assert 'const uint32_t rxWaitTicks = mux1RetryReadyNow() ? 0u' in task
assert 'esp_err_t rxResult = twai_receive(&f, rxWaitTicks);' in task
assert 'delayMicroseconds(' not in task
assert 'if (rxBudget < TWAI_RX_DRAIN_BUDGET) mux1RetryService();' in task
assert 'if (rxBudget < TWAI_RX_DRAIN_BUDGET) mux1KeepaliveService();' in task
assert '__atomic_load_n(&canTxEpochFast, __ATOMIC_ACQUIRE)' in core
assert '__atomic_store_n(&canTxEpochFast, canTxBarrierState.epoch, __ATOMIC_RELEASE)' in runtime
assert task.index('rxResult = rxBudget') < task.rindex('canTwaiHandleAlerts();') < task.rindex('mux1RetryService();') < task.index('mux1KeepaliveService();') < task.index('twai_get_status_info')
drain=task[task.index('while (rxBudget < TWAI_RX_DRAIN_BUDGET'):task.index('rxResult = rxBudget')]
assert 'mux1DrainFastPath(' in drain
in_drain=fast[fast.index('if (mux1Retry.left && (rxBudget % TWAI_RX_RETRY_SERVICE_FRAMES) == 0u) {'):]
assert in_drain.index('canTwaiHandleAlerts();') < in_drain.index('mux1RetryService();')
assert 'vTaskDelay(1);' in task and 'TWAI_RX_DRAIN_BUDGET' in drain
with tempfile.TemporaryDirectory() as d:
 source=Path(d)/'vision3fd.cpp';exe=Path(d)/'vision3fd';source.write_text(code)
 subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-I',str(ROOT),str(source),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('Production Visual Speed Control actual runtime composition PASS')
