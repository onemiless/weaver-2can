#include <cassert>
#include <cstdint>
#include "../isa_suppression_pure.h"
#include "../vehicle_profile.h"
int main() {
  // ISA needs only Chassis CAN B: every valid topology, including CAN A still
  // detecting (CHASSIS_ONLY), supports it independently of Nag.
  for (uint8_t model=1; model<=6; ++model) {
    for (uint8_t topology=0; topology<=5; ++topology) {
      // Model IDs 1 (YL) and 6 (Model S) are retired and never valid.
      const bool retired = model==1u || model==6u;
      const bool valid = !retired && (topology==2u || topology==3u || topology==4u);
      assert(vehicleProfileIsaSuppressionSupported(model,topology)==valid);
      assert(vehicleProfileNagTorqueSupported(model,topology)==(!retired && topology==3u));
    }
  }
  assert(!vehicleProfileIsaSuppressionSupported(0u,2u));
  assert(!vehicleProfileIsaSuppressionSupported(255u,3u));
  for (uint8_t a=0; a<4; ++a)
    assert(vehicleProfileIsaSuppressionSupported(VEHICLE_MODEL_Y_LEGACY,
        vehicleTopologyFromDetectedRoles(a, CAN_BUS_DETECT_CHASSIS)));
  // All AP nibble values: ISA blocks unknown/inactive states and accepts 3..6.
  for (uint8_t ap=0; ap<16; ++ap) {
    uint8_t data[8]={ap,0x85u,0,0,0,0xFFu,0,0};
    assert(isaSuppressSpeedWarningPure(data,8u)==(ap>=3u && ap<=6u));
    assert(data[1]==(ap>=3u && ap<=6u ? 0xA5u : 0x85u));
  }
  return 0;
}
