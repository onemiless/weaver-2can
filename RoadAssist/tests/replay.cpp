#include "../assist.h"
#include <cassert>
#include <cstdio>
#include <map>
#include <string>
#include <algorithm>
int main(int argc,char **argv){
  assert(argc==3);
  FILE *file=fopen(argv[1],"r"); assert(file);
  char line[128],bus; unsigned us,id,n; int pos;
  uint8_t d[8]={};
  Settings cfg; cfg.speed=cfg.lamp=1; memset(cfg.offsets,0,29);
  Assist a;
  unsigned tick=0,fsd=0,alerts=0,previews=0,di=0,light=0,ready=0;
  std::map<std::string,int> why;
  while(fgets(line,sizeof line,file)){
    if(sscanf(line,"%u,%c,%x,%u,%n",&us,&bus,&id,&n,&pos)!=4) continue;
    if(argv[2][0]=='C'){
      if(bus=='1')continue;
      bus=bus=='3'?'B':'A';
    } else if(bus>='1' && bus<='3' && bus!='1' && bus!=argv[2][0])continue;
    assert(n<=8);
    for(unsigned i=0;i<n;i++)assert(sscanf(line+pos+2*i,"%2hhx",&d[i])==1);
    unsigned now=us/1000;
    while(tick<=now){
      Status s=a.evaluate(cfg,tick);
      if(s.fsd) ++fsd;
      if(s.half) ++di;
      if(s.warning) ++alerts;
      if(s.lampReady) ++ready;
      if(s.step) ++previews;
      why[s.reason]++;
      uint8_t out[7];
      if(a.light(s,cfg,tick,out)){
        assert(s.a==CAN_BUS_DETECT_BODY && s.lampReady && s.warning);
        ++light;
      }
      tick+=10;
    }
    a.receive(bus=='1'||bus=='B',id,n,d,now);
  }
  fclose(file);
  if(tick<13000) assert(a.evaluate(cfg,tick).limit==30);
  printf("A=%s B=%s duration=%.2fs anomalies=%u FSD=%.2fs cruise=%.2fs alerts=%.2fs lightReady=%.2fs lampPlans=%u speedHints=%.2fs\n",
   canBusDetectRoleNamePure(a.a.role(tick)),canBusDetectRoleNamePure(a.b.role(tick)),
   tick*.001,a.das.errors+a.di.errors,fsd*.01,di*.01,alerts*.01,ready*.01,light,previews*.01);
  for(auto &p:why) printf("%s=%.2fs ",p.first.c_str(),p.second*.01);
  puts("");
  assert(a.a.role(tick)==(argv[2][0]=='3'?CAN_BUS_DETECT_PARTY:CAN_BUS_DETECT_BODY));
  if(argv[2][0]=='C'){
    assert(a.b.role(tick)==CAN_BUS_DETECT_PARTY && di && ready && light);
    return 0;
  }
  assert(a.b.role(tick)==CAN_BUS_DETECT_CHASSIS);
  if(argv[2][0]=='3')assert(!light && !ready);
  else assert(!di && !previews);
}
