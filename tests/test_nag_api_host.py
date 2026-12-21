"""Run the production update handler: strict input and failed NVS writes."""
from pathlib import Path
import os, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[1]
support=ROOT/'tests/test_nag_legacy_persistence_host.py'
ns={'__file__':str(support)}
exec(compile(support.read_text().split('with tempfile.TemporaryDirectory')[0],str(support),'exec'),ns)
code=ns['code'].split('struct String:')[0]
code+=r'''
struct String:std::string {
 using std::string::string;
 String(const std::string&s):std::string(s){}
 String(unsigned i):std::string(std::to_string(i)){}
 int toInt()const{return std::atoi(c_str());}
 char charAt(size_t i)const{return at(i);}
};
#include "text_format_arduino.h"
struct Server {
 std::map<std::string,String> args;int status=0;
 bool hasArg(const String& k){return args.count(k);}
 String arg(const String& k){return args[k];}
 void send(int s,const char*,const String&){status=s;}
}server;
void nagCfgCommit(const NagConfig&c){nagCfg=c;}
String nagCfgToJson(){return "{}";}
bool hold=false;
void setCanTxAdministrativeHold(bool h){hold=h;}
void nagExactEchoReset(){}
void nagHumanRuntimeReset(bool){}
'''
extract=ns['extract'];api=(ROOT/'web_api.h').read_text();core=(ROOT/'can_core.h').read_text().replace('#include "mode_h_runtime.h"', (ROOT / "mode_h_runtime.h").read_text())
if 'static bool nagIgnoreApStatePersist' in core:code+=extract(core,'nagIgnoreApStatePersist')
for f in ('httpBoolArg','httpNagUpdate'):code+=extract(api,f)
code+=r'''
int main(){
 nagCfgDefaultsModeH(nagCfg);nagCfgSave();
 for(const auto*bad:{"", "2", "TRUE", "true!", " 1", "-1"}){
  server.args={{"ignoreApState",bad}};httpNagUpdate();assert(server.status==400&&!nagCfg.ignoreApState);
 }
 for(const auto*value:{"1","0","true","false","on","off"}){
  server.args={{"ignoreApState",value}};httpNagUpdate();assert(server.status==200);
  bool expected=std::string(value)=="1"||std::string(value)=="true"||std::string(value)=="on";
  assert(nagCfg.ignoreApState==expected);nagCfgLoad();assert(nagCfg.ignoreApState==expected);
 }
 // Rejected save must not publish a runtime-only bypass or claim success.
 prefs.fail=true;server.args={{"ignoreApState","1"}};httpNagUpdate();
 assert(server.status==500&&!nagCfg.ignoreApState&&!hold);
 prefs.fail=false;
 prefs.failWrite=true;httpNagUpdate();assert(server.status==500&&!nagCfg.ignoreApState&&!hold);prefs.failWrite=false;
 // Retired method/TSL9 parameters are ignored; enable is always accepted
 // (Mode H TX is gated on detected bus roles, not at the API).
 server.args={{"ignoreApState","1"},{"method","1"},{"tsl9InputMode","1"}};httpNagUpdate();assert(server.status==200&&nagCfg.ignoreApState);
 server.args={{"enabled","1"}};httpNagUpdate();assert(server.status==200&&nagCfg.enabled&&!hold);
 nagCfgLoad();assert(nagCfg.enabled&&nagCfg.ignoreApState&&nagCfg.mode==7);
}
'''
with tempfile.TemporaryDirectory(prefix='nag-api-host-') as d:
 (Path(d)/'nvs.h').write_text('#pragma once\n');src=Path(d)/'test.cpp';exe=Path(d)/'test';src.write_text(code)
 subprocess.run([os.environ.get('CXX','c++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-function','-Wno-unused-const-variable','-I',d,'-I',str(ROOT),str(src),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('PASS real NAG update API: parsing, NVS failure, retired params, always-accepted enable')
