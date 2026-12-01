#include <cassert>
#include <cstdint>
#include "gps_pure.h"

static void put28(uint8_t *data, uint8_t start, uint32_t value) {
  for (uint8_t bit = 0; bit < 28; ++bit) {
    const uint8_t index = start + bit;
    if ((value >> bit) & 1u) data[index / 8] |= (1u << (index % 8));
  }
}

int main() {
  uint8_t position[8] = {};
  put28(position, 0, 25123456u);
  put28(position, 28, 121654321u);
  position[7] = 50;
  const auto decoded = gpsPosition04fDecode(position, 8);
  assert(decoded.valid);
  assert(decoded.latitudeRaw == 25123456);
  assert(decoded.longitudeRaw == 121654321);
  assert(decoded.accuracyRaw == 25);
  assert(decoded.accuracyValid);
  assert(!gpsPosition04fDecode(position, 7).valid);

  uint8_t negative[8] = {};
  put28(negative, 0, (uint32_t)-25123456);
  put28(negative, 28, (uint32_t)-121654321);
  const auto southWest = gpsPosition04fDecode(negative, 8);
  assert(southWest.latitudeRaw == -25123456);
  assert(southWest.longitudeRaw == -121654321);

  const uint8_t speed[8] = {12, 0x00, 0x12, 0x00, 0x32, 0, 0x60, 0};
  const auto gps = gpsSpeed2f8Decode(speed, 8);
  assert(gps.valid);
  assert(gps.hdopRaw == 12);
  assert(gps.headingRaw == 4608);
  assert(gps.speedRaw == 12800);
  assert(gps.nmeaMia && gps.antennaDisconnected);
  assert(!gpsSpeed2f8Decode(speed, 7).valid);
  return 0;
}
