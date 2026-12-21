#pragma once
#include <stdint.h>
#include <string.h>
#include "can_bus_detect_pure.h"

struct Settings {
  uint8_t speed=0, lamp=0, day=100, night=30, rgb[3]={255,0,0};
  int8_t offsets[29];
  Settings() { memset(offsets,127,sizeof offsets); }

  bool valid() const {
    if (speed>1 || lamp>1 || day>100 || night>100 || day%5 || night%5) return false;
    for (int i=0;i<29;i++) {
      int v=offsets[i], target=(i+1)*5+v;
      if (v!=127 && (v < -30 || v>30 || v%5 || target<5 || target>145)) return false;
    }
    return true;
  }
};

struct Stamp {
  uint32_t at=0;
  bool seen=false;
  void mark(uint32_t now) { at=now; seen=true; }
  bool fresh(uint32_t now,uint32_t ms) const { return seen && now-at<=ms; }
};

struct CheckedSignal {
  Stamp time;
  uint8_t counter=0;
  bool synced=false;
  uint32_t errors=0;
  bool accept(uint16_t id,const uint8_t *d,uint32_t now) {
    const bool di=id==0x286;
    const int check=di?0:7;
    uint8_t sum=(id&255)+(id>>8);
    for(int i=0;i<8;i++) if(i!=check) sum+=d[i];
    if(sum!=d[check]) { ++errors; time.seen=false; synced=false; return false; }
    const uint8_t next=di?d[1]&15:d[6]>>4;
    synced=time.fresh(now,di?500:1500) && ((counter+1)&15)==next;
    if(time.seen && !synced) ++errors;
    time.mark(now);
    counter=next;
    return synced;
  }
  bool fresh(uint32_t now,uint32_t ms) const { return synced && time.fresh(now,ms); }
};

struct Status {
  uint8_t a=0,b=0,limit=0,target=0,left=3,right=3,warning=0,brightness=0;
  int step=0;
  uint16_t half=0;
  bool fsd=false,night=false,lampReady=false;
  uint32_t rxA=0,rxB=0,bad=0,lightTx=0,lightFail=0;
  const char *reason="OFF";
};

struct Bus {
  CanBusDetectStatePure detector{};
  Stamp last;
  uint32_t frames=0;
  void observe(uint16_t id,uint8_t dlc,const uint8_t *d,uint32_t now) {
    if(last.seen && !last.fresh(now,1500)) canBusDetectResetPure(detector);
    last.mark(now);
    ++frames;
    if(!detector.role) canBusDetectObservePure(detector,id,false,false,dlc,d,now);
  }
  uint8_t role(uint32_t now) const { return last.fresh(now,1500)?detector.role:0; }
};

struct Assist {
  Bus a,b;
  CheckedSignal das,di,mapData[2];
  uint8_t mapLimit[2]{};
  Stamp lamp,display,beams,idle,alert,lastLight;
  uint8_t original[7]{},ap=0,left=3,right=3,cruise=0;
  bool dark=false,low=false,metric=false,manual=false,expired=false;
  uint16_t half=0;
  uint32_t lightTx=0,lightFail=0;
  bool diOnB=false, idleOnB=false;

  void receive(bool busB,uint16_t id,uint8_t dlc,const uint8_t *d,uint32_t now) {
    Bus &bus=busB?b:a;
    bus.observe(id,dlc,d,now);
    if(!busB && id==0x39B && dlc==8) {
      if(!das.accept(id,d,now)) return;
      ap=d[0]&15; left=(d[0]>>4)&3; right=d[0]>>6;
    } else if(id==0x238 && dlc==8) {
      // UI_mapSpeedLimit is a DBC enumeration, not DAS_fusedSpeedLimit.
      static constexpr uint8_t kph[32]={0,5,7,10,15,20,25,30,35,40,45,50,55,60,65,70,
        75,80,85,90,95,100,105,110,115,120,130,140,150,160,0,0};
      if(mapData[busB].accept(id,d,now))
        mapLimit[busB]=(d[0]&128) && (d[3]&16) ? kph[d[1]&31] : 0;
    } else if(id==0x286 && dlc==8) {
      if(diOnB!=busB) { di.time.seen=false; diOnB=busB; }
      if(!di.accept(id,d,now)) return;
      cruise=(d[1]>>4)&7; half=d[2]*2+(d[1]>>7); metric=d[3]&1;
      if(cruise==1) manual=false;
    } else if(id==0x3C2 && dlc==8 && (d[0]&1) &&
        (busB ? b.role(now)==CAN_BUS_DETECT_CHASSIS : b.role(now)==CAN_BUS_DETECT_PARTY)) {
      idleOnB=busB;
      if((d[1]&63)!=0x15 || (d[3]&63)) {
        if(cruise==2) manual=true;
        idle.seen=false;
      } else if(d[0]==0x29 && d[1]==0x55 && !d[2] && !d[3] && !d[4] && !d[5] &&
                !d[6] && (d[7]==0x80 || d[7]==0x40)) idle.mark(now);
      else idle.seen=false;
    } else if(!busB && id==0x679 && dlc==7) {
      memcpy(original,d,7); lamp.mark(now);
    } else if(id==0x3DF && dlc==8) {
      display.mark(now); dark=d[2]&0x40;
    } else if(id==0x3F5 && dlc==8) {
      beams.mark(now); low=((d[3]&0x30)==0x10 || (d[3]&0xc0)==0x40) && !(d[7]&0x20);
    }
  }

  Status evaluate(const Settings &cfg,uint32_t now) {
    Status s;
    s.a=a.role(now); s.b=b.role(now); s.rxA=a.frames;s.rxB=b.frames;
    s.lightTx=lightTx;s.lightFail=lightFail;s.bad=das.errors+di.errors+mapData[0].errors+mapData[1].errors;
    const bool hasDas=das.fresh(now,1500) && (s.a==CAN_BUS_DETECT_PARTY || s.a==CAN_BUS_DETECT_BODY);
    const bool combined=s.a==CAN_BUS_DETECT_BODY && s.b==CAN_BUS_DETECT_PARTY;
    const bool hasDi=di.fresh(now,500) && (diOnB?combined:s.a==CAN_BUS_DETECT_PARTY);
    const bool mapB=s.b==CAN_BUS_DETECT_CHASSIS;
    if((mapB || s.a==CAN_BUS_DETECT_BODY) && mapData[mapB].fresh(now,1500))
      s.limit=mapLimit[mapB];
    if(hasDas) {
      s.left=left; s.right=right; s.fsd=ap==6;
      if(cfg.lamp) s.warning=((left==1 || left==2)?1:0)|((right==1 || right==2)?2:0);
    }
    s.night=display.fresh(now,2000)?dark:(!beams.fresh(now,2000)||low);
    s.brightness=s.night?cfg.night:cfg.day;
    s.lampReady=s.a==CAN_BUS_DETECT_BODY && lamp.fresh(now,1000) && hasDas;
    if(!s.warning) { alert.seen=false; expired=false; }
    else if(!alert.seen) alert.mark(now);
    else if(now-alert.at>=15000) expired=true;
    if(expired) s.warning=0;
    if(hasDi && metric && half<=300) s.half=half;
    if(!cfg.speed) return s;
    if(s.limit && s.limit<=145 && s.limit%5==0) {
      int offset=cfg.offsets[s.limit/5-1];
      if(offset!=127) s.target=s.limit+offset;
    }
    if(!s.limit) s.reason="NO_MAP";
    else if(!s.target) s.reason="NO_RULE";
    else if(!hasDas) s.reason="NO_DAS";
    else if(!hasDi) s.reason="NO_DI";
    else if(!metric) s.reason="NOT_KPH";
    else if(!s.fsd) s.reason="NO_FSD";
    else if(cruise!=2 || !s.half) s.reason="NO_CRUISE";
    else if(manual) s.reason="OVERRIDE";
    else if((!combined && s.b!=CAN_BUS_DETECT_CHASSIS) || idleOnB==combined || !idle.fresh(now,1500)) s.reason="NO_SWITCH";
    else {
      int delta=2*s.target-s.half;
      s.step=delta>=10?5:delta<=-10?-5:delta>=2?1:delta<=-2?-1:0;
      s.reason=s.step?"PREVIEW":"AT_TARGET";
    }
    return s;
  }

  bool light(const Status &s,const Settings &cfg,uint32_t now,uint8_t *out) {
    if(!s.warning || !s.lampReady || lastLight.fresh(now,99)) return false;
    lastLight.mark(now);
    memcpy(out,original,7);
    out[0]=(out[0]&1)|2;
    memcpy(out+1,cfg.rgb,3);
    out[4]=(out[4]&128)|s.brightness;
    out[5]=(out[5]&6)|((s.warning&1)?0xA8:0)|((s.warning&2)?0x50:0);
    out[6]=(out[6]&0xFE)|(s.warning>>1);
    return true;
  }
};
