"""Run production ISA transport, active-status and HTTP handlers with host doubles."""
from pathlib import Path
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def functions(filename, name):
    text = (ROOT / filename).read_text(encoding="utf-8")
    matches = list(re.finditer(
        r"^static\s+[^;{}]*?\b" + name + r"\([^;{}]*?\)\s*\{", text, re.M
    ))
    assert matches, name
    result = ""
    for match in matches:
        end = text.index("{", match.start()) + 1
        depth = 1
        while depth:
            depth += (text[end] == "{") - (text[end] == "}")
            end += 1
        result += text[match.start():end] + "\n"
    return result


code = r'''
#include "text_format_pure.h"
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <map>
#include <string>
#include "tesla_can_fields_pure.h"
#include "isa_suppression_pure.h"

int isaSuppressionControlMux=0;
void portENTER_CRITICAL(int*){} void portEXIT_CRITICAL(int*){}
bool isaSupported=true;
bool activeProfileIsaSuppressionSupported(){return isaSupported;}
bool apValid=true,apActive=true;
void nagApGateSnapshot(bool&valid,bool&active){valid=apValid;active=apActive;}
bool nonSummonAdmission=true;
bool twaiNonSummonAdmissionOpen(){return nonSummonAdmission;}
bool isaSuppressionEnabled=true;
volatile uint32_t isaSuppressionGeneration=7;
uint32_t isaSuppressionModified=0,isaSuppressionTxOk=0,isaSuppressionTxFail=0;
struct twai_message_t{
 uint32_t identifier=0x399,flags=0; bool extd=false,rtr=false;
 uint8_t data_length_code=8,data[8]{};
};
using esp_err_t=int;
constexpr int ESP_OK=0,ESP_FAIL=1;
constexpr uint8_t CAN_TX_TRACE_SOURCE_DEFAULT=0,CAN_TX_FRESH_VH=2;
uint32_t epoch=2;uint32_t canTxEpochSnapshot(){return epoch;}
unsigned attemptsB=0,sendsB=0;
twai_message_t sentB{};
bool guardedFail=false,cancelDuringTx=false;
esp_err_t canTxTwaiTransmitWithMaskTaggedGuarded(const twai_message_t*f,
 uint32_t e,uint8_t mask,uint8_t source,
 const volatile uint32_t*generation,uint32_t snapshot){
 // Standalone ISA needs only Chassis CAN B freshness, never CAN A.
 assert(e==epoch&&mask==CAN_TX_FRESH_VH&&source==CAN_TX_TRACE_SOURCE_DEFAULT);
 assert(generation==&isaSuppressionGeneration&&snapshot==7);
 ++attemptsB;if(cancelDuringTx)++isaSuppressionGeneration;
 if(guardedFail||*generation!=snapshot)return ESP_FAIL;
 ++sendsB;sentB=*f;return ESP_OK;
}
struct String:std::string{using std::string::string;String(const std::string&s):std::string(s){}};
struct JsonWriterArduino {
 String&out;bool first=true;explicit JsonWriterArduino(String&s):out(s){out="{";}
 void prefix(const char*k){if(!first)out+=",";first=false;out+="\"";out+=k;out+="\":";}
 void boolean(const char*k,bool b){prefix(k);out+=b?"true":"false";}
 void string(const char*k,const char*v){prefix(k);out+="\"";out+=v;out+="\"";}
 void u32(const char*k,uint32_t v){prefix(k);out+=std::to_string(v);}
 void finish(){out+="}";}
};
struct Server {
 std::map<std::string,String> parameters;int status=0;String body;
 unsigned args(){return parameters.size();}
 bool hasArg(const char*k){return parameters.count(k);}
 String arg(const char*k){return parameters[k];}
 void send(int s,const char*,const String&b){status=s;body=b;}
}server;
bool saveOk=true;unsigned applyCalls=0;
bool isaSuppressionControlApply(bool enabled){
 ++applyCalls;if(!saveOk)return false;isaSuppressionEnabled=enabled;return true;
}
'''

for name in ("isaSuppressionControlSnapshot", "isaSuppressionControlActive"):
    code += functions("vehicle_logic.h", name)
code += functions("can_core.h", "isaProcessTwai399")
for name in ("httpBoolArg", "isaSuppressionControlJson",
             "httpIsaSuppressionControlConfig", "httpIsaSuppressionControlUpdate"):
    code += functions("web_api.h", name)

code += r'''
void reset(){
 isaSupported=apValid=apActive=true;
 isaSuppressionEnabled=true;isaSuppressionGeneration=7;
 isaSuppressionModified=isaSuppressionTxOk=isaSuppressionTxFail=0;
 attemptsB=sendsB=applyCalls=0;
 guardedFail=cancelDuringTx=false;nonSummonAdmission=true;saveOk=true;server={};sentB={};
}
void fill(uint8_t*d,uint8_t ap=3,uint8_t ho=4){
 const uint8_t original[8]={0xB0,0x83,0x92,0x73,0x64,0xC3,0xFB,0x00};
 std::memcpy(d,original,8);d[0]=(d[0]&0xF0u)|ap;
 d[5]=(d[5]&0xC3u)|(ho<<2);d[7]=teslaAdditiveChecksumPure(0x399,d);
}
void verifyIsaOnly(const uint8_t*before,const uint8_t*after){
 assert(after[1]==(before[1]|0x20u));
 assert(after[6]==(before[6]&0x0Fu)); // counter 15 wraps once to zero
 assert(after[7]==teslaAdditiveChecksumPure(0x399,after));
 for(unsigned i:{0u,2u,3u,4u,5u})assert(before[i]==after[i]);
}
int main(){
 // Every Hands-On state and active AP state: only the ISA bit, counter and
 // checksum change; the source frame is untouched.
 for(uint8_t ap:{3,4,5,6})for(uint8_t ho:{0,1,2,3,4,5,15}){
  reset();twai_message_t src;fill(src.data,ap,ho);auto stock=src;
  assert(isaProcessTwai399(src));assert(sendsB==1);
  verifyIsaOnly(stock.data,sentB.data);assert(!std::memcmp(src.data,stock.data,8));
  assert(sentB.flags==0);
  assert(isaSuppressionModified==1&&isaSuppressionTxOk==1&&isaSuppressionTxFail==0);
 }
 // Disabled/already-suppressed/invalid AP/unsupported bus and malformed frames remain stock.
 for(unsigned reason=0;reason<9;++reason){
  reset();twai_message_t b;fill(b.data);
  if(reason==0)isaSuppressionEnabled=false;
  if(reason==1)b.data[1]|=0x20;
  if(reason==2)b.data[0]=(b.data[0]&0xF0u)|2;
  if(reason==3)b.data[0]=(b.data[0]&0xF0u)|15;
  if(reason==4)b.data_length_code=7;
  if(reason==5)b.identifier=0x39B;
  if(reason==6)b.extd=true;
  if(reason==7)b.rtr=true;
  if(reason==8)isaSupported=false;  // CAN B not (yet) confirmed Chassis
  assert(!isaProcessTwai399(b));
  assert(attemptsB==0&&isaSuppressionModified==0);
 }
 // Shared guarded send receives the independent cancellation generation.
 for(bool cancel:{false,true}){
  reset();cancelDuringTx=cancel;guardedFail=!cancel;
  twai_message_t b;fill(b.data);
  assert(!isaProcessTwai399(b));
  assert(attemptsB==1&&sendsB==0);
  assert(isaSuppressionModified==1&&isaSuppressionTxFail==1&&isaSuppressionTxOk==0);
 }
 // Summon admission ceiling blocks the re-send.
 reset();nonSummonAdmission=false;twai_message_t held;fill(held.data);
 assert(!isaProcessTwai399(held));assert(attemptsB==0&&sendsB==0);
 assert(isaSuppressionTxFail==1&&isaSuppressionTxOk==0);
 // Active status and API capability.
 reset();assert(isaSuppressionControlActive());httpIsaSuppressionControlConfig();
 assert(server.status==200&&server.body.find("\"supported\":true")!=String::npos);
 assert(server.body.find("CHASSIS_0x399")!=String::npos);
 for(unsigned reason=0;reason<4;++reason){
  reset();
  if(reason==0)isaSuppressionEnabled=false;
  if(reason==1)isaSupported=false;
  if(reason==2)apValid=false;
  if(reason==3)apActive=false;
  assert(!isaSuppressionControlActive());
 }
 reset();isaSuppressionEnabled=false;server.parameters={{"enabled","1"}};
 httpIsaSuppressionControlUpdate();assert(server.status==200&&isaSuppressionEnabled&&applyCalls==1);
 for(const char*invalid:{"","2","TRUE"," 1","-1"}){
  reset();server.parameters={{"enabled",invalid}};httpIsaSuppressionControlUpdate();
  assert(server.status==400&&applyCalls==0);}
 reset();server.parameters={{"enabled","1"},{"extra","1"}};
 httpIsaSuppressionControlUpdate();assert(server.status==400&&applyCalls==0);
 // Saving is allowed before CAN B is detected; TX stays gated.
 reset();isaSupported=false;isaSuppressionEnabled=false;server.parameters={{"enabled","1"}};
 httpIsaSuppressionControlUpdate();assert(server.status==200&&isaSuppressionEnabled&&applyCalls==1);
 assert(server.body.find("\"supported\":false")!=String::npos);
 reset();isaSuppressionEnabled=false;saveOk=false;server.parameters={{"enabled","1"}};
 httpIsaSuppressionControlUpdate();assert(server.status==503&&!isaSuppressionEnabled);
}
'''

with tempfile.TemporaryDirectory(prefix="isa-v327-host-") as directory:
    source = Path(directory) / "test.cpp"
    executable = Path(directory) / "test"
    source.write_text(code, encoding="utf-8")
    subprocess.run([
        os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
        "-Werror", "-Wno-unused-function", "-Wno-unused-const-variable",
        "-I", str(ROOT), str(source), "-o", str(executable)
    ], check=True)
    subprocess.run([str(executable)], check=True)

print("PASS production standalone ISA 0x399 transport, gates, active status and API")
