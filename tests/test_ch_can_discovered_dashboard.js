'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const root = path.resolve(__dirname, '..');
const html = fs.readFileSync(path.join(root, 'dashboard_source.html'), 'utf8');
const match = html.match(/function renderChCan\(s\)\{[\s\S]*?\n\}/);
assert(match, 'production renderChCan function missing');
const ids = ['chCanName','chCanBridgeToggle','chCanState','chCanStats','chCanObservedSummary','chCanFilters','chCanSelectionNote'];
const elements = Object.fromEntries(ids.map(id => [id, {
  value:'', textContent:'', checked:false, innerHTML:'',
  querySelectorAll: () => [],
}]));
const context = {
  chCanFilterSig:'',
  document:{activeElement:null},
  $:id=>elements[id],
  esc:value=>String(value),
  fmtMs:value=>String(value)+' ms',
  JSON, Set, Number, String,
};
vm.createContext(context);
vm.runInContext(match[0] + '\nthis.renderChCan=renderChCan;', context);
context.renderChCan({
  bluetoothName:'T2CAN-CH', bridgeEnabled:true, clientConnected:true, subscribed:true,
  sent:8, dropped:1, queued:0, maxObserved:96, observedOverflow:0,
  observed:[
    {id:0x293,hex:'0x293',description:'UI_chassisControl：自动变道开关与底盘控制',count:42,ageMs:20,dlc:8,flags:0,data:'0102030405060708'},
    {id:0x765,hex:'0x765',description:'未知 / 未标注报文',count:3,ageMs:50,dlc:2,flags:0,data:'A1B2'},
  ],
  filters:[
    {id:0x293,hex:'0x293',enabled:true},
    {id:0x3fd,hex:'0x3FD',description:'R79、TLSSC、DMS 与视觉限速',enabled:false},
  ],
});
const rendered = elements.chCanFilters.innerHTML;
assert.match(rendered, /0x293 · 转发中/);
assert.match(rendered, /42 帧 · STD · DLC 8/);
assert.match(rendered, /0102030405060708/);
assert.match(rendered, /UI_chassisControl/);
assert.match(rendered, /0x765 · 未转发/);
assert.match(rendered, /未知 \/ 未标注报文/);
assert.match(rendered, /A1B2/);
assert.match(rendered, /0x3FD · 未转发/);
assert.match(rendered, /已保存 · 尚未接收/);
assert.equal((rendered.match(/data-chcan-toggle=/g) || []).length, 3);
assert.match(rendered, /data-chcan-toggle="0x293"/);
assert.match(rendered, /data-chcan-toggle="0x765"/);
assert.doesNotMatch(rendered, /data-chcan-toggle="659"/);
assert.equal(elements.chCanObservedSummary.textContent, '2 / 96 个 ID');
assert.equal(elements.chCanBridgeToggle.checked, true);
assert.match(html, /id="chCanPlannerPreset"/);
assert.match(html, /applyChCanPlannerPreset/);
assert.match(html, /\/api\/chcan\/planner-preset/);
assert.match(html, /0x309、0x3D9、0x2F8、0x3CA/);
console.log('CH CAN discovered dashboard render: PASS');
