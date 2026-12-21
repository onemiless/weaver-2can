#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>
#include <driver/twai.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include "pin_config.h"
#include "assist.h"
#include "dashboard.h"

MCP2515 mcp(MCP2515_CS,10000000,&SPI);
WebServer web(80);
Preferences prefs;
Settings settings;
Status current;
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
char ssid[24],password[17];

void canTask(void *) {
  Assist assist;
  Settings cfg;
  uint32_t tick=millis(),nextYield=tick,overflows=0;
  bool sending=false;
  for(;;) {
    can_frame a;
    if(mcp.readMessage(&a)==MCP2515::ERROR_OK && a.can_id<=0x7ff && a.can_dlc<=8)
      assist.receive(false,a.can_id,a.can_dlc,a.data,millis());
    twai_message_t b;
    if(twai_receive(&b,0)==ESP_OK && !b.extd && !b.rtr && b.data_length_code<=8)
      assist.receive(true,b.identifier,b.data_length_code,b.data,millis());
    uint32_t now=millis();
    if(now-tick>=10) {
      tick=now;
      portENTER_CRITICAL(&mux);
      cfg=settings;
      portEXIT_CRITICAL(&mux);
      Status s=assist.evaluate(cfg,now);
      const bool allow=cfg.lamp && s.lampReady;
      if(allow!=sending) {
        auto result=allow?mcp.setNormalOneShotMode():mcp.setListenOnlyMode();
        if(result!=MCP2515::ERROR_OK) abort();
        sending=allow;
      }
      can_frame out{};
      if(sending && assist.light(s,cfg,now,out.data)) {
        out.can_id=0x679;
        out.can_dlc=7;
        if(mcp.sendMessage(&out)==MCP2515::ERROR_OK) ++assist.lightTx;
        else ++assist.lightFail;
      }
      if(mcp.getErrorFlags()&0xc0) { ++overflows; mcp.clearRXnOVRFlags(); }
      twai_status_info_t info{};
      if(twai_get_status_info(&info)==ESP_OK) s.bad+=info.rx_missed_count+info.rx_overrun_count;
      s.bad+=overflows;
      portENTER_CRITICAL(&mux);
      current=s;
      portEXIT_CRITICAL(&mux);
    }
    if(now-nextYield>=20) {nextYield=now; vTaskDelay(1);}
  }
}

void showConfig() {
  char buf[256];
  int n=snprintf(buf,sizeof(buf),
    "{\"speed\":%u,\"lamp\":%u,\"day\":%u,\"night\":%u,\"color\":\"#%02x%02x%02x\",\"offsets\":[",
    settings.speed,settings.lamp,settings.day,settings.night,settings.rgb[0],settings.rgb[1],settings.rgb[2]);
  for(int i=0;i<29;i++) n+=snprintf(buf+n,sizeof(buf)-n,"%s%d",i?",":"",settings.offsets[i]);
  strcpy(buf+n,"]}");
  web.send(200,"application/json",buf);
}

bool parseSettings(Settings &cfg) {
  String color=web.arg("color");
  if(color.length()!=7 || color[0]!='#') return false;
  for(int i=1;i<7;i++) if(!isxdigit(color[i])) return false;
  unsigned long rgb=strtoul(color.c_str()+1,nullptr,16);
  cfg.rgb[0]=rgb>>16; cfg.rgb[1]=rgb>>8; cfg.rgb[2]=rgb;
  String values=web.arg("speed")+","+web.arg("lamp")+","+web.arg("day")+","+web.arg("night")+","+web.arg("offsets");
  const char *p=values.c_str();
  uint8_t *fields[]={&cfg.speed,&cfg.lamp,&cfg.day,&cfg.night};
  for(int i=0;i<33;i++) {
    char *end;
    long v=strtol(p,&end,10);
    if(p==end || v<(i<4?0:-30) || v>127 || *end!=(i<32?',':0)) return false;
    if(i<4) *fields[i]=v;
    else cfg.offsets[i-4]=v;
    p=end+1;
  }
  return cfg.valid();
}

void saveConfig() {
  if(web.header("X-RoadAssist")!="1") return web.send(403,"text/plain","Forbidden");
  Settings cfg;
  if(!parseSettings(cfg)) return web.send(400,"text/plain","Invalid settings");
  if(prefs.putBytes("settings1",&cfg,sizeof cfg)!=sizeof cfg) return web.send(500,"text/plain","NVS error");
  portENTER_CRITICAL(&mux);
  settings=cfg;
  portEXIT_CRITICAL(&mux);
  showConfig();
}

void report(bool usb) {
  portENTER_CRITICAL(&mux);
  Status s=current;
  portEXIT_CRITICAL(&mux);
  char json[480];
  int n=snprintf(json,sizeof json,
    "{\"a\":\"%s\",\"b\":\"%s\",\"limit\":%u,\"cruise\":%.1f,\"target\":%u,\"step\":%d,"
    "\"fsd\":%u,\"left\":%u,\"right\":%u,\"warning\":%u,\"night\":%u,\"brightness\":%u,"
    "\"lampReady\":%u,\"reason\":\"%s\",\"rxA\":%lu,\"rxB\":%lu,\"bad\":%lu,\"lightTx\":%lu,\"lightFail\":%lu}",
    canBusDetectRoleNamePure(s.a),canBusDetectRoleNamePure(s.b),s.limit,s.half/2.0,s.target,s.step,
    s.fsd,s.left,s.right,s.warning,s.night,s.brightness,s.lampReady,s.reason,
    (unsigned long)s.rxA,(unsigned long)s.rxB,(unsigned long)s.bad,(unsigned long)s.lightTx,(unsigned long)s.lightFail);
  if(!usb) web.send(200,"application/json",json);
  else if(Serial && Serial.availableForWrite()>=n+2) Serial.println(json);
}

void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  if(!prefs.begin("roadassist",false)) abort();
  Settings cfg;
  if(prefs.getBytesLength("settings1")==sizeof cfg &&
      prefs.getBytes("settings1",&cfg,sizeof cfg)==sizeof cfg && cfg.valid()) settings=cfg;
  SPI.begin(SPI_SCLK,SPI_MISO,SPI_MOSI,MCP2515_CS);
  if(mcp.reset()!=MCP2515::ERROR_OK || mcp.setBitrate(CAN_500KBPS,MCP_16MHZ)!=MCP2515::ERROR_OK ||
     mcp.setListenOnlyMode()!=MCP2515::ERROR_OK) abort();
  twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX,(gpio_num_t)CAN_RX,TWAI_MODE_LISTEN_ONLY);
  g.tx_queue_len=0; g.rx_queue_len=256;
  twai_timing_config_t t=TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
  ESP_ERROR_CHECK(twai_driver_install(&g,&t,&f));
  ESP_ERROR_CHECK(twai_start());
  if(xTaskCreatePinnedToCore(canTask,"can",6144,nullptr,4,nullptr,1)!=pdPASS) abort();

  WiFi.mode(WIFI_AP);
  snprintf(ssid,sizeof ssid,"RoadAssist-%04X",(unsigned)(ESP.getEfuseMac()>>32)&0xffff);
  if(prefs.getString("ap",password,sizeof password)!=sizeof password) {
    snprintf(password,sizeof password,"%08lx%08lx",(unsigned long)esp_random(),(unsigned long)esp_random());
    if(prefs.putString("ap",password)!=16) abort();
  }
  if(!WiFi.softAP(ssid,password)) abort();
  const char *headers[]={"X-RoadAssist"};
  web.collectHeaders(headers,1);
  web.on("/",HTTP_GET,[]{web.send_P(200,"text/html; charset=utf-8",DASHBOARD);});
  web.on("/api/status",HTTP_GET,[]{report(false);});
  web.on("/api/config",HTTP_GET,showConfig);
  web.on("/api/config",HTTP_POST,saveConfig);
  web.begin();
}

void loop() {
  static uint32_t last=0;
  web.handleClient();
  if(Serial.available() && Serial.read()=='?') Serial.printf("WiFi %s %s http://192.168.4.1/\n",ssid,password);
  if(millis()-last>=1000) {last=millis(); report(true);}
  delay(1);
}
