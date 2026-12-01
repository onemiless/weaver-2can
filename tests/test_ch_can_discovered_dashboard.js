'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const root = path.resolve(__dirname, '..');
const html = fs.readFileSync(path.join(root, 'dashboard_source.html'), 'utf8');
const match = html.match(/function renderChCan\(s\)\{[\s\S]*?\n\}/);
const meta = html.match(/function chCanMeta\(f\)\{.*\}/);
assert(match && meta, 'production renderChCan/chCanMeta functions missing');
const ids = ['chCanName','chCanBridgeToggle','chCanState','chCanStats','chCanObservedSummary','chCanFilters','chCanSelectionNote',
  'chCanSelected','chCanSelectedNote','chCanSearch','bleClientCount','bleClientList'];
const elements = Object.fromEntries(ids.map(id => [id, {value:'', textContent:'', checked:false, innerHTML:''}]));
const context = {
  chCanFilterSig:'', chCanClientSig:'', lastChCan:null,
  document:{activeElement:null, querySelectorAll:()=>[]},
  $:id=>elements[id],
  esc:value=>String(value),
  fmtMs:value=>String(value)+' ms',
  JSON, Set, Map, Number, String,
};
vm.createContext(context);
vm.runInContext(meta[0] + '\n' + match[0] + '\nthis.renderChCan=renderChCan;', context);
const status = {
  bluetoothName:'T2CAN-CH', bridgeEnabled:true, bluetoothEnabled:true, clientConnected:true, subscribed:true,
  sent:8, dropped:1, queued:0, maxIds:24, maxObserved:96, observedOverflow:0,
  clients:[{address:'5C:F3:70:AA:01:9E', subscribed:true, connectedMs:1000}],
  observed:[
    {id:0x293,hex:'0x293',description:'UI_chassisControl：自动变道开关与底盘控制',count:42,ageMs:20,dlc:8,flags:0,data:'0102030405060708'},
    {id:0x765,hex:'0x765',description:'未知 / 未标注报文',count:3,ageMs:50,dlc:2,flags:0,data:'A1B2'},
  ],
  filters:[
    {id:0x293,hex:'0x293',description:'UI_chassisControl：自动变道开关与底盘控制',enabled:true},
    {id:0x3fd,hex:'0x3FD',description:'R79、TLSSC、DMS 与视觉限速',enabled:false},
  ],
};
context.renderChCan(status);
const selected = elements.chCanSelected.innerHTML, discovered = elements.chCanFilters.innerHTML;
// Selected list: configured IDs with live stats, toggle and remove.
assert.match(selected, /0x293 · 转发中/);
assert.match(selected, /42 帧 · STD · DLC 8/);
assert.match(selected, /0102030405060708/);
assert.match(selected, /UI_chassisControl/);
assert.match(selected, /0x3FD · 已暂停/);
assert.match(selected, /已保存 · 尚未接收/);
assert.equal((selected.match(/data-chcan-toggle=/g) || []).length, 2);
assert.equal((selected.match(/data-chcan-remove=/g) || []).length, 2);
// Discovered list: only unselected IDs, each with an add button.
assert.match(discovered, /0x765/);
assert.match(discovered, /A1B2/);
assert.match(discovered, /data-chcan-add="0x765"/);
assert.doesNotMatch(discovered, /0x293/);
assert.equal(elements.chCanSelectedNote.textContent, '1 转发中 · 2 / 24');
assert.equal(elements.chCanObservedSummary.textContent, '2 / 96 个 ID');
assert.match(elements.bleClientList.innerHTML, /5C:F3:70:AA:01:9E/);
assert.equal(elements.bleClientCount.textContent, '1 个客户端');
// Search narrows discovered candidates.
elements.chCanSearch.value = 'zzz';
context.chCanFilterSig = '';
context.renderChCan(status);
assert.match(elements.chCanFilters.innerHTML, /没有匹配的报文/);
assert.equal(elements.chCanBridgeToggle.checked, true);
assert.match(html, /id="chCanPlannerPreset"/);
assert.match(html, /applyChCanPlannerPreset/);
assert.match(html, /\/api\/chcan\/planner-preset/);
assert.match(html, /0x309、0x3D9、0x2F8、0x3CA/);
console.log('CH CAN discovered dashboard render: PASS');
