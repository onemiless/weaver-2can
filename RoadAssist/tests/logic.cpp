#include "../assist.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
static void sample(Assist &a,unsigned t,int count,int half,int sides=0,bool kph=true) {
  uint8_t map[8]={128,13,0,16,0,0,uint8_t(count<<4),0x3a};
  for(int i=0;i<7;i++)map[7]+=map[i];
  a.receive(true,0x238,8,map,t);
  uint8_t das[8]={uint8_t(6|sides),6,0,0,0,0,uint8_t(count<<4),0x9e};
  for(int i=0;i<7;i++)das[7]+=das[i];
  a.receive(false,0x39b,8,das,t);
  uint8_t di[8]={0x88,uint8_t((count&15)|0x20|((half&1)<<7)),uint8_t(half>>1),uint8_t(kph)};
  for(int i=1;i<8;i++)di[0]+=di[i];
  a.receive(false,0x286,8,di,t);
  uint8_t idle[8]={0x29,0x55,0,0,0,0,0,0x80};
  a.receive(true,0x3c2,8,idle,t);
}

int main(){
  Settings cfg;
  assert(cfg.valid() && !cfg.speed && !cfg.lamp);
  cfg.offsets[28]=5; assert(!cfg.valid());
  cfg.offsets[28]=127;
  cfg.speed=cfg.lamp=1;
  Assist a;
  a.a.detector.role=CAN_BUS_DETECT_PARTY;
  a.b.detector.role=CAN_BUS_DETECT_CHASSIS;
  sample(a,0,15,116);
  sample(a,100,0,116);
  assert(!strcmp(a.evaluate(cfg,100).reason,"NO_RULE"));
  cfg.offsets[11]=5;
  assert(a.evaluate(cfg,100).step==5);
  sample(a,200,1,126); assert(a.evaluate(cfg,200).step==1);
  sample(a,300,2,130); assert(a.evaluate(cfg,300).step==0);
  sample(a,400,3,140); assert(a.evaluate(cfg,400).step==-5);
  sample(a,500,4,133); assert(a.evaluate(cfg,500).step==-1);
  sample(a,600,5,133,0,false); assert(!strcmp(a.evaluate(cfg,600).reason,"NOT_KPH"));
  sample(a,700,6,133);
  uint8_t input[8]={0x29,0x55,0,1};
  a.receive(true,0x3c2,8,input,710);
  assert(!strcmp(a.evaluate(cfg,710).reason,"OVERRIDE"));
  assert(!strcmp(a.evaluate(cfg,1201).reason,"NO_DI"));
  a.receive(false,0x39b,8,input,1202);
  assert(!strcmp(a.evaluate(cfg,1202).reason,"NO_DAS"));
  a.receive(true,0x123,8,input,1800);
  assert(a.evaluate(cfg,2300).limit==0);
  for (int code : {0,2,7,13,26,27,28,29,30,31}) {
    for(int i=0;i<2;i++){
      uint8_t map[8]={128,uint8_t(code),0,16,0,0,uint8_t(i<<4),0x3a};
      for(int k=0;k<7;k++)map[7]+=map[k];
      a.receive(true,0x238,8,map,2400+code*10+i);
    }
    auto state=a.evaluate(cfg,2401+code*10);
    assert(state.target==(code==13?65:0));
    if(code==26) assert(state.limit==130);
    if(code==7) assert(state.limit==30);
  }
  Assist b;
  b.a.detector.role=CAN_BUS_DETECT_BODY;
  uint8_t lamp[7]={13,247,255,227,4,248,1},out[7];
  for(int i=0;i<=160;i++){
    uint32_t t=100*i;
    sample(b,t,i,120,i<3?16:i<5?64:80);
    b.receive(false,0x679,7,lamp,t);
    Status s=b.evaluate(cfg,t);
    assert(!s.step);
    if(i==0 || i>=151)assert(!b.light(s,cfg,t,out));
    else{
      assert(b.light(s,cfg,t,out));
      assert(!b.light(s,cfg,t+99,out));
      assert(out[1]==255 && !out[2] && !out[3] && out[4]==30);
      assert(out[5]==(i<3?0xa8:i<5?0x50:0xf8));
      assert(out[6]==(i>=3));
    }
  }
  assert(!b.evaluate(cfg,17001).lampReady);
  assert(b.evaluate(cfg,17600).left==3);
  puts("logic PASS");
}
