"""Run the production retired lab speed-key cleanup against an NVS double."""
from pathlib import Path
import os,re,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[1]
logic=(ROOT/'vehicle_logic.h').read_text()
def function(source,name):
 match=re.search(r'^static\s+[^;{}]*?\b'+name+r'\([^;{}]*?\)\s*\{',source,re.M);assert match,name
 end=source.index('{',match.start())+1;depth=1
 while depth:
  depth+=(source[end]=='{')-(source[end]=='}');end+=1
 return source[match.start():end]+'\n'
code=r'''
#include <cassert>
#include <cstdint>
#include <map>
#include <string>
#include <vector>
std::map<std::string,uint16_t> nvs;bool openOk=true,removeOk=true;int opens=0,ends=0;
std::vector<std::string> removed;
struct Preferences {std::string ns;bool begin(const char*n,bool readOnly){++opens;assert(std::string(n)=="lab3f8"&&!readOnly);ns=n;return openOk;}void end(){++ends;}
 bool isKey(const char*k){return nvs.count(ns+"/"+k);}
 bool remove(const char*k){assert(std::string(k)=="visionDisabled"||std::string(k)=="adaptiveOff");removed.push_back(ns+"/"+k);if(!removeOk)return false;return nvs.erase(ns+"/"+k)!=0;}};
'''
code+=function(logic,'retiredLabSpeedSettingsCleanup')
code+=r'''
int main(){
 // Only the two retired keys may be removed, even beside other saved data.
 nvs={{"lab3f8/visionDisabled",1},{"lab3f8/adaptiveOff",1},{"lab3f8/alc",2},{"lab3f8/ulcbs",2},{"labv3fd/selection",257},{"ulc/confirm",1},{"s3xy/paired",7},{"features/lab",1}};
 retiredLabSpeedSettingsCleanup();
 assert(opens==1&&ends==1&&removed.size()==2&&!nvs.count("lab3f8/visionDisabled")&&!nvs.count("lab3f8/adaptiveOff"));
 assert(nvs.size()==6&&nvs["lab3f8/alc"]==2&&nvs["lab3f8/ulcbs"]==2&&nvs["labv3fd/selection"]==257&&nvs["ulc/confirm"]==1&&nvs["s3xy/paired"]==7&&nvs["features/lab"]==1);
 removed.clear();retiredLabSpeedSettingsCleanup();assert(removed.empty()&&ends==2);
 nvs["lab3f8/visionDisabled"]=1;nvs["lab3f8/adaptiveOff"]=1;auto before=nvs;
 openOk=false;auto beforeEnds=ends;retiredLabSpeedSettingsCleanup();assert(nvs==before&&removed.empty()&&ends==beforeEnds);openOk=true;
 // Failed removal leaves saved ON; a later successful cleanup still removes only the two keys.
 removeOk=false;retiredLabSpeedSettingsCleanup();assert(nvs==before&&removed.size()==2);removeOk=true;
 removed.clear();retiredLabSpeedSettingsCleanup();
 assert(removed.size()==2&&!nvs.count("lab3f8/visionDisabled")&&!nvs.count("lab3f8/adaptiveOff"));
 assert(nvs.size()==6&&nvs["labv3fd/selection"]==257&&nvs["s3xy/paired"]==7);
}
'''
with tempfile.TemporaryDirectory() as d:
 source=Path(d)/'retired.cpp';exe=Path(d)/'retired';source.write_text(code)
 subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-I',str(ROOT),str(source),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
# The 0x3F8 driver-assist compositor that consumed these settings was removed with ULC.
assert 'injectDriverAssistControl' not in logic and 'lab3f8FinalValidate' not in logic
print('Retired speed settings cleanup PASS')
