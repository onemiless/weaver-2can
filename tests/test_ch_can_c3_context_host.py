"""Run actual boot migration and encode records for the existing C3 decoder."""
from pathlib import Path
import os
import subprocess
import tempfile
from test_ch_can_bridge_runtime_host import PREAMBLE, ROOT

MAIN = r'''
int main() {
  const uint32_t expected[] = {0x247,0x24A,0x399,0x3E9,0x239,0x238,0x249,0x3C2,0x293,0x3F8,
    0x331,0x3FD,0x398,0x7FF,0x309,0x3D9,0x2F8,0x3CA,0x353,0x5D9,0x5E9,0x389,0x3AB,0x04F};
  const uint32_t legacy[] = {0x331,0x3FD,0x398,0x7FF};
  Preferences::uintValues["count"] = 4; Preferences::uintValues["mask"] = 15;
  Preferences::byteValues["ids"] = std::vector<uint8_t>((const uint8_t*)legacy,(const uint8_t*)(legacy+4));
  Preferences::stringValues["name"] = "Existing-C3";
  chCanBridgeInit();
  const auto &frames = chCanBridgeQueue->frames;
  assert(CH_CAN_BRIDGE_MAX_IDS == 24 && chCanBridgeIdCount == 24 && chCanBridgeEnabled);
  assert(Preferences::uintValues["spProfile"] == 1);
  assert(std::string(chCanBridgeName) == "Existing-C3");
  assert(chCanBridgeQueue->capacity == 256);
  const uint8_t data[8] = {0xEA,0x9C,0xED,0x71,0x17,0xD0,0x72,0x0C};
  for (uint32_t id:expected) {
    assert(chCanBridgeFilterAccepts(id));
    chCanBridgeObserve(id,0,8,data);
  }
  assert(frames.size()==24);
  for (const auto &packet:frames) {
    for (uint8_t byte:packet) printf("%02x",byte);
    puts("");
  }
  assert(!chCanBridgeFilterAccepts(0x32B));
  assert(chCanBridgeSetIdEnabled(0x3D9,false)==CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeSetEnabled(false)==CH_CAN_BRIDGE_CONFIG_OK);
  chCanBridgeInit();
  assert(!chCanBridgeEnabled && chCanBridgeIdCount==24);
  assert(!(chCanBridgeEnabledMask & (1u<<15)));
  assert(chCanBridgeApplyPlannerPreset()==CH_CAN_BRIDGE_CONFIG_OK);
  assert(chCanBridgeFilterAccepts(0x3D9));
  for (uint32_t id:legacy) assert(chCanBridgeFilterAccepts(id));
  Preferences::uintValues.erase("spProfile"); Preferences::saveOk=false;
  chCanBridgeInit();
  assert(Preferences::uintValues.count("spProfile")==0);
  Preferences::saveOk=true;
  chCanBridgeInit();
  assert(Preferences::uintValues["spProfile"]==1);
}
'''
with tempfile.TemporaryDirectory(prefix='ch-c3-context-') as temporary:
    source=Path(temporary)/'probe.cpp';binary=Path(temporary)/'probe'
    source.write_text(PREAMBLE+'\n#include "ch_can_bridge.h"\n'+MAIN)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-function',
                    '-DCH_CAN_BRIDGE_TLSSC_DIAGNOSTIC','-I',str(ROOT),str(source),'-o',str(binary)],check=True)
    packets=subprocess.check_output([str(binary)],text=True).splitlines()
    assert len(packets)==24
    if os.environ.get('C3_DECODER_PATH'):
        import runpy
        decoder=runpy.run_path(os.environ['C3_DECODER_PATH'],run_name='decoder_only')['decode_notification']
        records=[decoder(bytes.fromhex(packet)) for packet in packets]
        assert {r['id'] for r in records} >= {0x309,0x3D9,0x2F8,0x5D9,0x5E9,0x24A,0x331}
        assert all(r['record_type']==0 and r['flags']==0 and r['data']=='ea9ced7117d0720c' for r in records)
        print('24 actual firmware records accepted unchanged by existing C3 decoder')
print('C3 context boot migration, reboot persistence, old diagnostics and bounded queue PASS')
