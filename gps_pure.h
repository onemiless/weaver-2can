#pragma once
#include <stdint.h>
#include <string.h>

struct GpsPositionPure {
  bool valid;
  int32_t latitudeRaw;
  int32_t longitudeRaw;
  uint8_t accuracyRaw;
  bool accuracyValid;
};

struct GpsSpeedPure {
  bool valid;
  uint16_t speedRaw;
  uint16_t headingRaw;
  uint8_t hdopRaw;
  bool nmeaMia;
  bool antennaDisconnected;
};

static inline int32_t gpsSignExtend28(uint32_t value) {
  return (value & 0x08000000UL) ? (int32_t)(value | 0xF0000000UL) : (int32_t)value;
}

static inline GpsPositionPure gpsPosition04fDecode(const uint8_t *data, uint8_t dlc) {
  GpsPositionPure out = {};
  if (!data || dlc < 8) return out;
  const uint32_t latitude = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
      ((uint32_t)data[2] << 16) | (((uint32_t)data[3] & 0x0Fu) << 24);
  const uint32_t longitude = ((uint32_t)data[3] >> 4) | ((uint32_t)data[4] << 4) |
      ((uint32_t)data[5] << 12) | ((uint32_t)data[6] << 20);
  out.valid = true;
  out.latitudeRaw = gpsSignExtend28(latitude);
  out.longitudeRaw = gpsSignExtend28(longitude);
  out.accuracyRaw = (uint8_t)((data[7] >> 1) & 0x7Fu);
  out.accuracyValid = true;
  return out;
}

static inline GpsSpeedPure gpsSpeed2f8Decode(const uint8_t *data, uint8_t dlc) {
  GpsSpeedPure out = {};
  if (!data || dlc < 8) return out;
  out.valid = true;
  out.hdopRaw = data[0];
  out.headingRaw = (uint16_t)data[1] | ((uint16_t)data[2] << 8);
  out.speedRaw = (uint16_t)data[3] | ((uint16_t)data[4] << 8);
  out.nmeaMia = (data[6] & 0x20u) != 0;
  out.antennaDisconnected = (data[6] & 0x40u) != 0;
  return out;
}
