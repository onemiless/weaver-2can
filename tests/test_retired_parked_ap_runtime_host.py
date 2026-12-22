"""Execute surviving DMS production functions with ordinary AP state."""
from pathlib import Path
import os, re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[1]
logic=(ROOT/'vehicle_logic.h').read_text()
def function(name):
    match=re.search(r'^static\s+[^;{}]*?\b'+name+r'\([^;{}]*?\)\s*\{',logic,re.M)
    assert match,name
    end=logic.index('{',match.start())+1;depth=1
    while depth:
        depth+=(logic[end]=='{')-(logic[end]=='}');end+=1
    return logic[match.start():end]+'\n'
code=r'''
#include <cassert>
#include <cstdint>
#include "driver_monitoring_pure.h"
int driverMonitoringControlMux=0;
void portENTER_CRITICAL(int*){}void portEXIT_CRITICAL(int*){}
bool driverMonitoringDisableEnabled=true;
bool profileSupported=true,apValid=true,apActive=false;
uint32_t apSinceMs=0,fakeNow=0;
uint32_t millis(){return fakeNow;}
bool activeProfileDmsNagSupported(){return profileSupported;}
void nagApGateSnapshot(bool& valid,bool& active,uint32_t& sinceMs){valid=apValid;active=apActive;sinceMs=apSinceMs;}
'''
for name in ('driverMonitoringControlSnapshot','dmsControlActive'):
    code+=function(name)
code+=r'''
int main(){
 // A parked/inactive AP state cannot activate the DMS overlay.
 assert(!dmsControlActive());
 apActive=true;apSinceMs=1000;fakeNow=1000;assert(!dmsControlActive());
 fakeNow=15999;assert(!dmsControlActive());
 fakeNow=16000;assert(dmsControlActive());
 // Wraparound across UINT32_MAX preserves the 15 s delay.
 apSinceMs=UINT32_MAX-5000u;fakeNow=9998u;assert(!dmsControlActive());
 fakeNow=9999u;assert(dmsControlActive());
 apValid=false;assert(!dmsControlActive());apValid=true;
 driverMonitoringDisableEnabled=false;assert(!dmsControlActive());driverMonitoringDisableEnabled=true;
 profileSupported=false;assert(!dmsControlActive());profileSupported=true;
}
'''
with tempfile.TemporaryDirectory() as d:
    src=Path(d)/'ap.cpp';exe=Path(d)/'ap';src.write_text(code)
    subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-misleading-indentation','-I',str(ROOT),str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('Surviving DMS ordinary AP gates PASS')
