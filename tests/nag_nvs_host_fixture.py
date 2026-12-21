"""Production NAG persistence fixture using IDF NVS fault seams."""
from pathlib import Path
import re
ROOT=Path(__file__).resolve().parents[1]
# NVS/Preferences fault-injection seams (formerly shared with the retired
# profile-setup host test).
PREAMBLE = r"""
#include <cassert>
#include <cstdio>
#include <map>
#include <string>
#include <set>
#include <vector>
#include <cstring>
#include <stdint.h>
std::map<std::string,std::map<std::string,unsigned>> disk;
bool failProfileOpen=false;
std::set<std::string> failKeys;
unsigned erases=0;
struct Preferences {
 std::string ns;
 bool begin(const char*n,bool ro){ns=n;if(ro&&ns=="v3profile"&&failProfileOpen)return false;if(ro&&!disk.count(ns))return false;if(!ro)disk[ns];return true;}
 unsigned get(const char*k,unsigned d){if(failKeys.count(ns+"/"+k))return d;auto&m=disk[ns];return m.count(k)?m[k]:d;}
 bool getBool(const char*k,bool d){return get(k,d)!=0;}
 uint8_t getUChar(const char*k,uint8_t d){return get(k,d);}
 size_t putBool(const char*k,bool v){disk[ns][k]=v;return 1;}
 size_t putUChar(const char*k,uint8_t v){disk[ns][k]=v;return 1;}
 void end(){}
};
using esp_err_t=int;
constexpr int ESP_OK=0;
int nvs_flash_init(){return ESP_OK;}
int nvs_flash_erase(){++erases;disk.clear();return ESP_OK;}

using nvs_handle_t=unsigned;
using nvs_type_t=unsigned;
constexpr nvs_type_t NVS_TYPE_U8=1,NVS_TYPE_U16=2,NVS_TYPE_U32=4,NVS_TYPE_BLOB=66;
constexpr int ESP_ERR_NVS_NOT_FOUND=1,ESP_ERR_NVS_TYPE_MISMATCH=2,ESP_ERR_NVS_INVALID_LENGTH=3,ESP_FAIL=-1;
enum nvs_open_mode_t{NVS_READONLY,NVS_READWRITE};
std::map<unsigned,std::string> handles;
unsigned nextHandle=0;
std::map<std::string,std::map<std::string,std::vector<uint8_t>>> blobs;
std::set<std::string> typedWrong;
bool failWrite=false;
bool blobDataReadError=false;
esp_err_t nvs_open(const char*ns,nvs_open_mode_t mode,nvs_handle_t*out){
 if(mode==NVS_READONLY&&std::string(ns)=="v3profile"&&failProfileOpen)return ESP_FAIL;
 if(!disk.count(ns)&&!blobs.count(ns)&&mode==NVS_READONLY)return ESP_ERR_NVS_NOT_FOUND;
 if(mode==NVS_READWRITE){disk[ns];}*out=++nextHandle;handles[*out]=ns;return ESP_OK;
}
void nvs_close(nvs_handle_t h){handles.erase(h);}
int rawGet(nvs_handle_t h,const char*k,unsigned&v){auto ns=handles[h];if(failKeys.count(ns+"/"+k))return ESP_FAIL;if(typedWrong.count(ns+"/"+k))return ESP_ERR_NVS_TYPE_MISMATCH;if(!disk[ns].count(k))return ESP_ERR_NVS_NOT_FOUND;v=disk[ns][k];return ESP_OK;}
int nvs_get_u8(nvs_handle_t h,const char*k,uint8_t*out){unsigned v=0;int r=rawGet(h,k,v);if(r==ESP_OK)*out=v;return r;}
int nvs_get_u16(nvs_handle_t h,const char*k,uint16_t*out){unsigned v=0;int r=rawGet(h,k,v);if(r==ESP_OK)*out=v;return r;}
int nvs_get_u32(nvs_handle_t h,const char*k,uint32_t*out){unsigned v=0;int r=rawGet(h,k,v);if(r==ESP_OK)*out=v;return r;}
int nvs_find_key(nvs_handle_t h,const char*k,nvs_type_t*t){auto ns=handles[h];if(failKeys.count(ns+"/"+k))return ESP_FAIL;if(blobs[ns].count(k)){*t=NVS_TYPE_BLOB;return ESP_OK;}if(disk[ns].count(k)){*t=NVS_TYPE_U8;return ESP_OK;}return ESP_ERR_NVS_NOT_FOUND;}
int nvs_get_blob(nvs_handle_t h,const char*k,void*out,size_t*len){auto ns=handles[h];if(failKeys.count(ns+"/"+k)||(out&&blobDataReadError))return ESP_FAIL;if(disk[ns].count(k))return ESP_ERR_NVS_TYPE_MISMATCH;if(!blobs[ns].count(k))return ESP_ERR_NVS_NOT_FOUND;auto&v=blobs[ns][k];if(out&&*len<v.size())return ESP_ERR_NVS_INVALID_LENGTH;*len=v.size();if(out)std::memcpy(out,v.data(),v.size());return ESP_OK;}
int nvs_set_blob(nvs_handle_t h,const char*k,const void*src,size_t len){if(failWrite)return ESP_FAIL;const auto*b=static_cast<const uint8_t*>(src);blobs[handles[h]][k]={b,b+len};return ESP_OK;}
int nvs_commit(nvs_handle_t){return failWrite?ESP_FAIL:ESP_OK;}

#define T2CAN_SERIAL_PRINTLN(x) ((void)0)
#define ARDUINO 1
#include "vehicle_profile.h"
"""
core=(ROOT/'can_core.h').read_text().replace('#include "mode_h_runtime.h"', (ROOT / "mode_h_runtime.h").read_text())
def extract(src,name):
 m=re.search(r'^static\s+[^;{}]*?\b'+name+r'\([^;{}]*?\)\s*\{',src,re.M);assert m,name
 i=src.index('{',m.start())+1;depth=1
 while depth:depth+=(src[i]=='{')-(src[i]=='}');i+=1
 return src[m.start():i]+'\n'
def make_code():
 code=PREAMBLE.replace('bool failProfileOpen=false;', 'bool failProfileOpen=false;bool failAnyOpen=false;bool failCommit=false;')
 code=code.replace('if(mode==NVS_READONLY&&std::string(ns)', 'if(failAnyOpen)return ESP_FAIL;\n if(mode==NVS_READONLY&&std::string(ns)')
 code=code.replace('return failWrite?ESP_FAIL:ESP_OK;', 'return failWrite||failCommit?ESP_FAIL:ESP_OK;')
 code=code.replace("#define ARDUINO 1", "").replace('#include "vehicle_profile.h"', '#include "vehicle_profile.h"\n#include "nvs_checked.h"')
 code+=r'''
#include <cstdlib>
#include "das_status_pure.h"
#include "mode_h_pure.h"
#include "mode_h_pure.h"
#define T2CAN_SERIAL_DIAGNOSTICS 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
struct TestPreferences {decltype(disk)&data=disk;bool&fail=failAnyOpen;bool&failWrite=::failWrite;}prefs;
bool activeProfileNagTorqueSupported(){return true;}
void nagRxSelectorsRefreshFromConfig(){}
uint8_t nagHumanVariant=1;
ModeHConfigPure modeHConfig=modeHDefaultConfigPure();
ModeHStatePure modeHState={};
bool modeHInitialized=false;
static bool nagCfgSave();
'''
 code+=core[core.index('static const uint16_t NAG_TORQUE_RAW_MAX'):core.index('static portMUX_TYPE nagCfgMux')]
 for name in ('nagHumanRuntimeLoadDefaults','nagClampTorque','nagCfgSetCommonDefaults','nagCfgDefaultsModeA','nagCfgDefaultsModeB','nagCfgDefaultsModeC','nagCfgDefaultsModeH','nagCfgClampAll','nagModePersistedIdSupported'):
  code+=extract(core,name)
 code+=core[core.index('// Versioned, single-key NVS commit.'):core.index('static void nagCfgLoad()')]
 code+=extract(core,'nagCfgLoad')+extract(core,'nagCfgSave')
 return code
