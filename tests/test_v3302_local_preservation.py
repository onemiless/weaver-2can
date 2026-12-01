"""Verify the local transport and 3/Y Restore path against the saved BLE331Z source."""
from pathlib import Path
import re
import sys
root=Path(__file__).resolve().parents[1]
before=Path(sys.argv[1])
for name in ('pin_config.h','gps_pure.h',
             'can_usb_logger.h','can_usb_logger_task.h','can_usb_logger_pure.h'):
  assert (root/name).read_bytes()==(before/name).read_bytes(), name

def extract(text,start):
  pos=text.index(start);brace=text.index('{',pos);end=brace+1;depth=1
  while depth:
    depth+=(text[end]=='{')-(text[end]=='}');end+=1
  return text[pos:end]
old=(before/'vehicle_logic.h').read_text();new=(root/'vehicle_logic.h').read_text()
name='static esp_err_t tlsscRestoreTransmitGuarded('
assert extract(old,name)==extract(new,name)
name='static void doInjectTlsscRestore('
a=extract(old,name);b=extract(new,name)
block=extract(b,'if (activeProfileIsModelS2017())')
b=b.replace(block,'')
assert re.sub(r'\s+','',a)==re.sub(r'\s+','',b)
assert 'forceChassis ? CAN_TX_FRESH_VH' in old
assert 'tlsscTx && !forceChassis ? CAN_TX_FRESH_BOTH : CAN_TX_FRESH_VH' in new
runtime=(root/'can_runtime.h').read_text();twai=runtime[runtime.index('static void canTaskTwai'):]
assert twai.index('doInjectTlsscRestore')<twai.index('preheatRuntimeIngestCanB')
assert 'static volatile bool labMenuEnabled = false;' in (root/'t2can_core_state.h').read_text()
print('BLE331Z transport bytes, 3/Y Restore clone/guard, early priority and local force gate preserved')
