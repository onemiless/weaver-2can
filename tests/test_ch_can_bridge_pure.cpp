#include "ch_can_bridge_pure.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <string>

int main() {
  uint32_t id = 0;
  assert(chCanBridgeParseId("293", id) && id == 0x293);
  assert(chCanBridgeParseId("0x7ff", id) && id == 0x7ff);
  assert(chCanBridgeParseId("1ABCDEEF", id) && id == 0x1ABCDEEFUL);
  assert(chCanBridgeParseId("0", id) && id == 0);
  for (const char *bad : {"", "0x", "xyz", "-1", "0x20000000", "100000000", "12 3"}) {
    assert(!chCanBridgeParseId(bad, id));
  }
  assert(!chCanBridgeParseId(nullptr, id));

  const uint32_t ids[] = {0x293, 0x3fd, 0x1abcdeff};
  assert(!chCanBridgeShouldForward(false, ids, 0xffffffff, 3, 0x293));
  assert(!chCanBridgeShouldForward(true, ids, 0, 3, 0x293));
  assert(chCanBridgeShouldForward(true, ids, 1, 3, 0x293));
  assert(!chCanBridgeShouldForward(true, ids, 1, 3, 0x3fd));
  assert(chCanBridgeShouldForward(true, ids, 4, 3, 0x1abcdeff));
  assert(!chCanBridgeShouldForward(true, ids, 0xffffffff, 3, 0x118));
  assert(!chCanBridgeShouldForward(true, nullptr, 0xffffffff, 3, 0x293));
  assert(!chCanBridgeShouldForward(true, ids, 0xffffffff, CH_CAN_BRIDGE_MAX_IDS + 1, 0x293));

  assert(CH_CAN_BRIDGE_PLANNER_ID_COUNT <= CH_CAN_BRIDGE_MAX_IDS);
  for (uint8_t i = 0; i < CH_CAN_BRIDGE_PLANNER_ID_COUNT; ++i) {
    assert(CH_CAN_BRIDGE_PLANNER_IDS[i] <= 0x7FF);
    for (uint8_t j = i + 1; j < CH_CAN_BRIDGE_PLANNER_ID_COUNT; ++j)
      assert(CH_CAN_BRIDGE_PLANNER_IDS[i] != CH_CAN_BRIDGE_PLANNER_IDS[j]);
  }
  assert(CH_CAN_BRIDGE_PLANNER_IDS[0] == 0x247);
  assert(CH_CAN_BRIDGE_PLANNER_IDS[1] == 0x24A);
  assert(CH_CAN_BRIDGE_PLANNER_IDS[2] == 0x399);

  uint8_t out[CH_CAN_BRIDGE_PACKET_SIZE];
  const uint8_t data[] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
  assert(CH_CAN_BRIDGE_PACKET_SIZE == 20);
  assert(chCanBridgeEncodePacket(0x293, 0, 8, data, out));
  const uint8_t expected[] = {0x93, 0x02, 0, 0, 8, 0,
                              0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
                              0, 0, 0, 0, 0, 0};
  for (uint8_t i = 0; i < CH_CAN_BRIDGE_PACKET_SIZE; ++i) assert(out[i] == expected[i]);
  assert(chCanBridgeEncodeRecord(0x331, 0, 8, data, CH_CAN_BRIDGE_RECORD_TX,
                                 0x07, 0x12345678, out));
  assert(out[14] == CH_CAN_BRIDGE_RECORD_TX && out[15] == 0x07);
  assert(out[16] == 0x78 && out[17] == 0x56 && out[18] == 0x34 && out[19] == 0x12);
  assert(chCanBridgeEncodeRecord(0, 0, 8, data, CH_CAN_BRIDGE_RECORD_BUS_OFF,
                                 0, 0x12345678, out));
  assert(out[14] == CH_CAN_BRIDGE_RECORD_BUS_OFF);
  assert(!chCanBridgeEncodeRecord(0x331, 0, 8, data, 4, 0, 0, out));
  assert(chCanBridgeEncodePacket(0x1abcdeff, 3, 8, nullptr, out));
  assert(out[0] == 0xff && out[1] == 0xde && out[2] == 0xbc && out[3] == 0x1a);
  assert(out[4] == 8 && out[5] == 3);
  for (uint8_t i = 6; i < CH_CAN_BRIDGE_PACKET_SIZE; ++i) assert(out[i] == 0);
  assert(!chCanBridgeEncodePacket(0x800, 0, 1, data, out));
  assert(!chCanBridgeEncodePacket(0x1fffffff, 1, 9, data, out));
  assert(!chCanBridgeEncodePacket(0x293, 4, 1, data, out));
  assert(!chCanBridgeEncodePacket(0x293, 0, 1, nullptr, out));
  assert(!chCanBridgeEncodePacket(0x293, 0, 1, data, nullptr));

  assert(chCanBridgeValidName("T2CAN-CH"));
  assert(chCanBridgeValidName("A"));
  assert(!chCanBridgeValidName(nullptr));
  assert(!chCanBridgeValidName(""));
  assert(!chCanBridgeValidName("123456789012345678901234"));
  assert(!chCanBridgeValidName("bad\nname"));

  ChCanBridgeObservedEntry entries[CH_CAN_BRIDGE_MAX_OBSERVED] = {};
  uint8_t observedCount = 0;
  assert(chCanBridgeCatalogObserve(entries, observedCount, 0x293, 0, 8, data, 100) == CH_CAN_BRIDGE_CATALOG_ADDED);
  assert(observedCount == 1 && entries[0].count == 1 && entries[0].lastMs == 100);
  assert(entries[0].data[7] == 0x88 && entries[0].dlc == 8);
  const uint8_t newer[] = {9,8,7,6,5,4,3,2};
  assert(chCanBridgeCatalogObserve(entries, observedCount, 0x293, 0, 2, newer, 200) == CH_CAN_BRIDGE_CATALOG_UPDATED);
  assert(observedCount == 1 && entries[0].count == 2 && entries[0].lastMs == 200);
  assert(entries[0].data[0] == 9 && entries[0].data[1] == 8 && entries[0].data[2] == 0);
  assert(chCanBridgeCatalogObserve(entries, observedCount, 0x293, 1, 0, nullptr, 300) == CH_CAN_BRIDGE_CATALOG_ADDED);
  assert(observedCount == 2 && entries[1].flags == 1);
  assert(chCanBridgeCatalogObserve(entries, observedCount, 0x800, 0, 1, data, 400) == CH_CAN_BRIDGE_CATALOG_INVALID);
  for (uint32_t id = 0x400; observedCount < CH_CAN_BRIDGE_MAX_OBSERVED; ++id)
    assert(chCanBridgeCatalogObserve(entries, observedCount, id, 0, 0, nullptr, id) == CH_CAN_BRIDGE_CATALOG_ADDED);
  assert(chCanBridgeCatalogObserve(entries, observedCount, 0x700, 0, 0, nullptr, 500) == CH_CAN_BRIDGE_CATALOG_FULL);
  assert(std::string(chCanBridgeDescription(0x293)).find("UI_chassisControl") != std::string::npos);
  assert(std::string(chCanBridgeDescription(0x04F)).find("GPS") != std::string::npos);
  assert(std::string(chCanBridgeDescription(0x118)).find("DI_systemStatus") != std::string::npos);
  assert(std::string(chCanBridgeDescription(0x239)).find("DAS_lanes") != std::string::npos);
  assert(std::string(chCanBridgeDescription(0x311)).find("UI_warning") != std::string::npos);
  assert(std::string(chCanBridgeDescription(0x39D)).find("IBST_status") != std::string::npos);
  assert(std::string(chCanBridgeDescription(0x765)).find("未知") != std::string::npos);
  std::puts("CH CAN bridge pure tests: PASS");
}
