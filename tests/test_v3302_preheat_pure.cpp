#include <cassert>
#include "../preheat_pure.h"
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
}
