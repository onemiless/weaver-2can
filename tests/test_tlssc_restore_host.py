"""Verify independent TLSSC Restore CAN injection, persistence and dashboard gating."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
LOGIC = (ROOT / "vehicle_logic.h").read_text()


def extract_function(name):
    match = re.search(r"^static\s+[^;{}]*?\b" + name + r"\([^;{}]*?\)\s*\{", LOGIC, re.M)
    assert match, name
    end = LOGIC.index("{", match.start()) + 1
    depth = 1
    while depth:
        depth += (LOGIC[end] == "{") - (LOGIC[end] == "}")
        end += 1
    return LOGIC[match.start():end] + "\n"


PREFIX = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include "ap_drive_profile_pure.h"
#include "ap_right_scroll_pure.h"

struct twai_message_t {
 uint32_t identifier=0x331,flags=0;
 bool extd=false,rtr=false;
 uint8_t data_length_code=8,data[8]{};
};
using esp_err_t=int;
constexpr esp_err_t ESP_OK=0,ESP_ERR_INVALID_STATE=1;
constexpr uint8_t CAN_TX_FRESH_VH=2,CAN_TX_FRESH_BOTH=3;
bool profileSupported=true,bannedCar=false,tlsscRestoreEnabled=true,admissionOpen=true;
uint8_t freshMask=CAN_TX_FRESH_VH;
unsigned sends=0;
twai_message_t sent{};
bool activeProfileTlsscRestoreSupported(){return profileSupported;}
bool twaiNonSummonAdmissionOpen(){return admissionOpen;}
uint32_t canTxEpochSnapshot(){return 7;}
esp_err_t canTxTwaiTransmitWithMask(const twai_message_t *msg,uint32_t epoch,uint8_t required){
 assert(epoch==7);
 if((freshMask&required)!=required)return ESP_ERR_INVALID_STATE;
 ++sends;sent=*msg;return ESP_OK;
}
esp_err_t canTxTwaiTransmit(const twai_message_t *msg,uint32_t epoch){
 return canTxTwaiTransmitWithMask(msg,epoch,CAN_TX_FRESH_BOTH);
}
volatile uint32_t tlsscRestoreRxCount=0,tlsscRestoreTxOk=0,tlsscRestoreTxFail=0;
volatile uint32_t tlsscRestoreTxBlocked=0,tlsscRestoreLastTxMs=0;
volatile int tlsscRestoreLastError=0;
uint32_t millis(){return 1000;}
esp_err_t tlsscRestoreTransmitGuarded(const twai_message_t *msg,uint32_t epoch){
 return canTxTwaiTransmitWithMask(msg,epoch,CAN_TX_FRESH_VH);
}

bool featureConfigNvsReadOk=true,featureCfgReadOk=true;
bool bannedSupported=true,bodySupported=true,apDriveSupported=true;
bool activeProfileBannedCarSupported(){return bannedSupported;}
bool activeProfileBodyControlsSupported(){return bodySupported;}
bool activeProfileApDriveProfileSupported(){return apDriveSupported;}
uint8_t nagRightScrollPatternSanitize(uint8_t value){return value;}
uint8_t stored[14]{};
unsigned writes=0;
bool nvsCheckedWriteBlob(const char *ns,const char *key,const void *src,size_t length){
 assert(std::strcmp(ns,"features")==0&&std::strcmp(key,"cfg3282")==0);
 assert(length==sizeof(stored));std::memcpy(stored,src,length);++writes;return true;
}
'''

snapshot = re.search(r"^struct FeatureCfgSnapshot \{.*?^\};", LOGIC, re.M | re.S)
assert snapshot
CODE = PREFIX + snapshot.group(0) + "\n"
CODE += extract_function("doInjectTlsscRestore")
CODE += extract_function("doInjectGtwTierRestore")
CODE += extract_function("featureCfgPersistCandidate")
CODE += r'''
int main(int argc,char **argv){
 assert(argc==2);
 const std::string scenario=argv[1];
 if(scenario=="can"){
  twai_message_t src;
  src.data[0]=0x80;
  for(unsigned i=1;i<8;++i)src.data[i]=(uint8_t)(0x20+i);
  const auto original=src;
  bannedCar=false;tlsscRestoreEnabled=true;
  doInjectTlsscRestore(src);
  assert(sends==1);
  assert(sent.identifier==0x331&&sent.data[0]==0x9B);
  assert(std::memcmp(src.data,original.data,8)==0);
  for(unsigned i=1;i<8;++i)assert(sent.data[i]==original.data[i]);
  tlsscRestoreEnabled=false;doInjectTlsscRestore(src);assert(sends==1);
  tlsscRestoreEnabled=true;profileSupported=false;doInjectTlsscRestore(src);assert(sends==1);
  profileSupported=true;admissionOpen=false;doInjectTlsscRestore(src);assert(sends==1);
  admissionOpen=true;src.data[0]=0x9B;doInjectTlsscRestore(src);assert(sends==1);
  sends=0;src=twai_message_t{};src.identifier=0x7ff;
  src.data[0]=2;src.data[5]=0x51;const auto gtwOriginal=src;
  doInjectGtwTierRestore(src);
  assert(sends==1&&sent.data[5]==0x4D);
  for(unsigned i=0;i<8;++i)if(i!=5)assert(sent.data[i]==gtwOriginal.data[i]);
  assert(src.data[5]==0x51);
  src.data[5]=0x4D;doInjectGtwTierRestore(src);assert(sends==1);
  src.data[0]=1;src.data[5]=0x51;doInjectGtwTierRestore(src);assert(sends==1);
  src.data[0]=2;src.data_length_code=5;doInjectGtwTierRestore(src);assert(sends==1);
  src.data_length_code=8;admissionOpen=false;doInjectGtwTierRestore(src);assert(sends==1);
  return 0;
 }
 if(scenario=="nvs"){
  FeatureCfgSnapshot value={};
  value.banned=false;value.restore=true;value.regen=AP_DRIVE_REGEN_REDUCED_RAW;
  assert(featureCfgPersistCandidate(value));
  assert(writes==1&&stored[2]==0&&stored[4]==1);
  return 0;
 }
 return 2;
}
'''


class TlsscRestoreHostTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scratch = tempfile.TemporaryDirectory(prefix="tlssc-restore-")
        source = Path(cls.scratch.name) / "probe.cpp"
        binary = Path(cls.scratch.name) / "probe"
        source.write_text("#include <string>\n" + CODE)
        subprocess.run([
            os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
            "-Werror", "-I", str(ROOT), str(source), "-o", str(binary)
        ], check=True)
        cls.binary = binary

    @classmethod
    def tearDownClass(cls):
        cls.scratch.cleanup()

    def run_scenario(self, scenario):
        result = subprocess.run([str(self.binary), scenario], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_restore_sends_chassis_331_without_banned_car(self):
        self.run_scenario("can")

    def test_restore_persists_without_banned_car(self):
        self.run_scenario("nvs")

    def test_dashboard_visibility_depends_on_restore_capability_only(self):
        dashboard = (ROOT / "dashboard_source.html").read_text()
        assert "classList.toggle('show',restoreVisible)" in dashboard
        assert "restoreSupported=!!f.tlsscRestoreSupported" in dashboard
        assert "q('tlsscRestoreToggle').disabled=!restoreSupported" in dashboard
        assert "TLSSC restore override can result in a ban" in dashboard

    def test_restore_has_priority_path_and_tx_diagnostics(self):
        runtime = (ROOT / "can_runtime.h").read_text()
        runtime = runtime[runtime.index("static void canTaskTwai"):]
        self.assertLess(runtime.index("f.identifier == 0x331"), runtime.index("continuousApObserveStock"))
        self.assertLess(runtime.index("canTxMarkFresh"), runtime.index("doInjectTlsscRestore"))
        self.assertNotIn("case 0x331", runtime)
        self.assertIn("twai_transmit(out, pdMS_TO_TICKS(5))", LOGIC)
        api = (ROOT / "web_api.h").read_text()
        for field in ("tlsscRestoreRx", "tlsscRestoreTxOk", "tlsscRestoreTxFail",
                      "tlsscRestoreTxBlocked", "tlsscRestoreLastError"):
            self.assertIn('jw.u32("' + field + '"', api)


if __name__ == "__main__":
    unittest.main()
