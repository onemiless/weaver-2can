#include <assert.h>
#include <stdint.h>

#include "../isa_suppression_pure.h"
#include "../tesla_can_fields_pure.h"

// Standalone ISA on Chassis 0x399: only DAS_suppressSpeedWarning (bit 13)
// changes; Hands-On and every other payload bit stay untouched.
int main() {
  for (uint8_t ho = 0; ho < 16; ++ho) {
    for (uint8_t ap = 0; ap < 16; ++ap) {
      uint8_t frame[8] = {ap, 0x85u, 0xAAu, 0x55u, 0x12u,
                          (uint8_t)(0xC3u | (ho << 2)), 0x75u, 0x00u};
      const uint8_t before[8] = {frame[0], frame[1], frame[2], frame[3],
                                 frame[4], frame[5], frame[6], frame[7]};
      const bool active = ap >= 3u && ap <= 6u;
      assert(isaSuppressSpeedWarningPure(frame, 8u) == active);
      assert(frame[1] == (active ? 0xA5u : 0x85u));
      for (int i = 0; i < 8; ++i) if (i != 1) assert(frame[i] == before[i]);
      // Already suppressed: nothing to do, no re-send.
      if (active) assert(!isaSuppressSpeedWarningPure(frame, 8u));
    }
  }
  uint8_t shortFrame[8] = {3u, 0, 0, 0, 0, 0, 0, 0};
  assert(!isaSuppressSpeedWarningPure(nullptr, 8u));
  assert(!isaSuppressSpeedWarningPure(shortFrame, 7u));
  assert(shortFrame[1] == 0u);
  // The runtime re-checksums with the shared additive Tesla checksum.
  uint8_t d[8] = {3u, 0x20u, 1, 2, 3, 4, 0x50u, 0};
  uint16_t sum = 0x03u + 0x99u;
  for (int i = 0; i < 7; ++i) sum += d[i];
  assert(teslaAdditiveChecksumPure(0x399u, d) == (uint8_t)sum);
  return 0;
}
