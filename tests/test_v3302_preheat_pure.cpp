#include <cassert>
#include "../preheat_pure.h"
#include "../auto_blinker_pure.h"
int main() {
  for(unsigned missing=0;missing<6;++missing) {
    bool v[6]={true,true,true,true,true,true};v[missing]=false;
    assert(preheatEligibilityReasonPure(v[0],v[1],v[2],v[3],v[4],v[5])!=PREHEAT_SKIP_NONE);
  }
  assert(preheatEligibilityReasonPure(true,true,true,true,true,true)==PREHEAT_SKIP_NONE);
  assert(!preheatTargetReachedPure(false,0,500,400,1000));
  assert(!preheatTargetReachedPure(true,1001,500,400,1000));
  assert(!preheatTargetReachedPure(true,1000,399,400,1000));
  assert(preheatTargetReachedPure(true,1000,400,400,1000));
  assert(!preheatBusFreshPure(3,0));assert(preheatBusFreshPure(3,2));
  assert(!preheatDuePure(1099,1000,100));assert(preheatDuePure(1100,1000,100));
  BlinkerTxRequestStatePure s{};
  assert(blinkerTxArmPure(s,1,BLINKER_TX_SOURCE_S3XY_PURE,1,100,true));
  auto full=blinkerTxConsumeStockPure(s,101,true,200);assert(full.transmit&&full.fullDetent);
  assert(blinkerTxArmPure(s,2,BLINKER_TX_SOURCE_S3XY_PURE,2,200));
  auto soft=blinkerTxConsumeStockPure(s,201,true,200);assert(soft.transmit&&!soft.fullDetent);
}
