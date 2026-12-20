"""Exercise production feature-group saves, checked loads and schema read faults.

The "features"/"cfg3282" blob keeps its 14-byte layout; bytes 2..6 are retired
slots (Banned Car, Door Cancel, TLSSC Restore, AP Drive Profile/regen) and are
written as zero. The Summon/R79/ULC/ALC groups no longer exist.
"""
from pathlib import Path
import os, re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[1]
LOGIC=(ROOT/'vehicle_logic.h').read_text()
def function(name):
    match=re.search(r'^static\s+[^;{}]*?\b'+name+r'\([^;{}]*?\)\s*\{',LOGIC,re.M)
    assert match,name
    start=match.start();b=LOGIC.index('{',start);depth=1;e=b+1
    while depth:
        depth+=(LOGIC[e]=='{')-(LOGIC[e]=='}');e+=1
    return LOGIC[start:e]+'\n'
prefix=r"""
#include <cassert>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "tsl9_input_scheduler_pure.h"
static std::map<std::string,unsigned> disk;
static std::map<std::string,std::vector<uint8_t>> blobs;
static bool beginOk=true,putOk=true,readOk=true;
static std::string failKey;
static unsigned writes=0;
static int canTxBarrierMutex=1;
constexpr int portMAX_DELAY=0,pdTRUE=1;
static bool barrierHeld=false;
static unsigned cancelledPending=0;
static int xSemaphoreTake(int,int){barrierHeld=true;return pdTRUE;}
static void xSemaphoreGive(int){barrierHeld=false;}
static void mux1CancelPendingLocked(){++cancelledPending;}
struct Preferences {
 std::string ns;
 bool good=true;
 bool begin(const char *value,bool) {ns=value;good=beginOk;return beginOk;}
 bool ok() const {return good;}
 bool isKey(const char *key){return disk.count(ns+"/"+key)>0;}
 unsigned read(const char *key,unsigned fallback){const auto q=ns+"/"+key;if(!readOk||q==failKey){good=false;return fallback;}return disk.count(q)?disk[q]:fallback;}
 bool getBool(const char *key,bool fallback){return read(key,fallback)!=0;}
 uint8_t getUChar(const char *key,uint8_t fallback){return read(key,fallback);}
 uint16_t getUShort(const char *key,uint16_t fallback){return read(key,fallback);}
 uint32_t getUInt(const char *key,uint32_t fallback){return read(key,fallback);}
 size_t write(const char *key,unsigned value,size_t size) {++writes;const auto q=ns+"/"+key;if(!beginOk||!putOk||q==failKey)return 0;disk[q]=value;return size;}
 size_t putBool(const char *key,bool value){return write(key,value,1);}
 size_t putUChar(const char *key,uint8_t value){return write(key,value,1);}
 size_t putUShort(const char *key,uint16_t value){return write(key,value,2);}
 bool remove(const char *key){++writes;disk.erase(ns+"/"+key);return true;}
 void end() {}
};
using CheckedPreferences=Preferences;
static bool nvsCheckedWriteBlob(const char *ns,const char *key,const void *src,size_t length){++writes;const std::string q=std::string(ns)+"/"+key;if(!beginOk||!putOk||q==failKey)return false;const auto data=static_cast<const uint8_t *>(src);blobs[q]={data,data+length};return true;}
static bool nvsCheckedReadBlob(const char *ns,const char *key,void *out,size_t length,bool &found){const std::string q=std::string(ns)+"/"+key;if(!beginOk||!readOk||q==failKey)return false;found=blobs.count(q)>0;if(!found)return true;if(blobs[q].size()!=length)return false;memcpy(out,blobs[q].data(),length);return true;}
static void portENTER_CRITICAL(int *){}
static void portEXIT_CRITICAL(int *){}
static int nagRightScrollMux=0,driverMonitoringControlMux=0,isaSuppressionControlMux=0;
static bool labMenuEnabled=false;
static bool nagTorqueRightScrollEnabled=false,nagTsl9RightPeriodicEnabled=false;
static uint16_t nagTorqueRightScrollIntervalSeconds=30,nagTsl9RightPeriodicIntervalSeconds=30;
static uint8_t nagTorqueRightScrollPattern=0;
static bool driverMonitoringDisableEnabled=false,isaSuppressionEnabled=false;
static uint32_t isaSuppressionGeneration=0;
#define T2CAN_SERIAL_PRINTLN(value) ((void)0)
"""
prefix+=LOGIC[LOGIC.index('static constexpr uint8_t NAG_RIGHT_SCROLL_PATTERN_FOUR_STEP'):LOGIC.index('static portMUX_TYPE nagRightScrollMux')]
prefix+=function('nagRightScrollPatternSanitize')
# These are production declarations, not duplicated configuration logic.
prefix+=LOGIC[LOGIC.index('static bool featureConfigNvsReadOk'):LOGIC.index('static FeatureCfgSnapshot featureCfgRuntimeSnapshot')]
prefix+='static uint16_t nvsSchemaVersion=0,nvsSchemaBootVersion=0;\n'
functions=['featureCfgRuntimeSnapshot','featureNvsU16','nvsSchemaRead','featureBoolPersist',
           'driverMonitoringControlApply','isaSuppressionControlApply','featureCfgLoad',
           'featureCfgPersistCandidate','featureCfgSave','featureCfgPersistLab',
           'countryOverrideSetLabEnabledWithBarrier']
main=r"""
static const std::vector<uint8_t>& featureBlob(){return blobs.at("features/cfg3282");}
int main(){
 nvsSchemaRead();assert(featureConfigNvsReadOk);
 // A failed LAB save publishes nothing and cancels nothing; success does both.
 labMenuEnabled=true;putOk=false;const auto cancellation=cancelledPending;
 assert(!countryOverrideSetLabEnabledWithBarrier(false,true));
 assert(labMenuEnabled&&cancelledPending==cancellation&&!barrierHeld);
 putOk=true;
 assert(countryOverrideSetLabEnabledWithBarrier(false,true));
 assert(!labMenuEnabled&&cancelledPending==cancellation+1&&!barrierHeld);
 assert(featureBlob()[0]==1u&&featureBlob()[1]==0u);
 // 14-byte layout: version, lab, retired 2..6 (zero), rightScroll, interval LE,
 // pattern, tsl9 periodic, tsl9 interval LE.
 labMenuEnabled=true;nagTorqueRightScrollEnabled=true;nagTorqueRightScrollIntervalSeconds=0x0123;
 nagTorqueRightScrollPattern=NAG_RIGHT_SCROLL_PATTERN_PAIR;
 nagTsl9RightPeriodicEnabled=true;nagTsl9RightPeriodicIntervalSeconds=0x0245;
 assert(featureCfgSave());
 const std::vector<uint8_t> expected={1,1,0,0,0,0,0,1,0x23,0x01,NAG_RIGHT_SCROLL_PATTERN_PAIR,1,0x45,0x02};
 assert(featureBlob()==expected);
 // Out-of-range values are sanitized before they are persisted.
 nagTorqueRightScrollIntervalSeconds=0;nagTsl9RightPeriodicIntervalSeconds=601;nagTorqueRightScrollPattern=9;
 assert(featureCfgSave());
 assert(featureNvsU16(featureBlob().data()+8)==AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE);
 assert(featureNvsU16(featureBlob().data()+12)==AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE);
 assert(featureBlob()[10]==NAG_RIGHT_SCROLL_PATTERN_PAIR);
 // A failed candidate leaves the stored record intact and returns false.
 assert(featureCfgSave());const auto before=blobs;
 labMenuEnabled=false;nagTorqueRightScrollEnabled=false;putOk=false;
 assert(!featureCfgSave());assert(blobs==before);putOk=true;
 // Load restores RAM from the snapshot; nonzero retired bytes are ignored.
 blobs["features/cfg3282"][2]=blobs["features/cfg3282"][3]=blobs["features/cfg3282"][6]=1;
 disk["features/dmsDisable"]=0;disk["features/isaSuppress"]=0;
 featureCfgLoad();assert(featureCfgReadOk);
 assert(labMenuEnabled&&nagTorqueRightScrollEnabled&&nagTsl9RightPeriodicEnabled);
 assert(nagTorqueRightScrollIntervalSeconds==AP_RIGHT_SCROLL_DEFAULT_INTERVAL_S_PURE);
 assert(featureCfgSave());for(int i=2;i<=6;++i)assert(featureBlob()[i]==0u);
 // Snapshot presence takes precedence over unrelated old scalar values.
 disk["features/lab"]=0;disk["features/rsEnabled"]=0;featureCfgLoad();
 assert(labMenuEnabled&&nagTorqueRightScrollEnabled);
 // An unsupported snapshot version is a read error, not a default.
 blobs["features/cfg3282"][0]=2;featureCfgLoad();assert(!featureCfgReadOk&&!featureCfgSave());
 blobs["features/cfg3282"][0]=1;featureCfgLoad();assert(featureCfgReadOk);
 // A typed schema read failure cannot authorize a save.
 failKey="t2meta/schema";const auto prior=disk;const auto priorBlobs=blobs;
 const auto priorWrites=writes;nvsSchemaRead();
 assert(!featureConfigNvsReadOk&&!featureCfgSave()&&!featureCfgPersistLab(false));
 assert(disk==prior&&blobs==priorBlobs&&writes==priorWrites);
 failKey.clear();nvsSchemaRead();assert(featureConfigNvsReadOk);
 // Per-namespace load errors prohibit persisting fallback/current RAM over a
 // stored snapshot, but do not alter the stored record.
 failKey="features/cfg3282";featureCfgLoad();assert(!featureCfgSave());assert(blobs==priorBlobs);
 failKey="features/rsInterval";blobs.clear();featureCfgLoad();assert(!featureCfgSave());assert(blobs.empty());
 failKey.clear();blobs=priorBlobs;featureCfgLoad();assert(featureCfgSave());
 // Scalar-only installations remain readable without eagerly overwriting NVS.
 blobs.clear();disk.clear();disk["t2meta/schema"]=1;nvsSchemaRead();
 disk["features/lab"]=0;disk["features/rsEnabled"]=1;disk["features/rsInterval"]=90;
 disk["features/tsl9RsEn"]=1;disk["features/tsl9RsInt"]=120;
 disk["features/dmsDisable"]=1;disk["features/isaSuppress"]=1;
 const auto scalarWrites=writes;featureCfgLoad();
 assert(featureCfgReadOk&&writes==scalarWrites&&blobs.empty());
 assert(!labMenuEnabled&&nagTorqueRightScrollEnabled&&nagTorqueRightScrollIntervalSeconds==90);
 assert(nagTsl9RightPeriodicEnabled&&nagTsl9RightPeriodicIntervalSeconds==120);
 assert(driverMonitoringDisableEnabled&&isaSuppressionEnabled);
}
"""
with tempfile.TemporaryDirectory(prefix='feature-nvs-') as d:
 source=Path(d)/'probe.cpp';binary=Path(d)/'probe'
 source.write_text(prefix+''.join(function(n) for n in functions)+main)
 subprocess.run([os.environ.get('CXX','/usr/bin/g++'),'-std=c++17','-Wall','-Wextra','-Werror','-I',str(ROOT),str(source),'-o',str(binary)],check=True)
 subprocess.run([str(binary)],check=True)
print('Feature checked NVS snapshot layout, load/save faults and scalar compatibility PASS')
