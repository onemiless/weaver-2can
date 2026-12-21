#pragma once
static const char DASHBOARD[] PROGMEM = R"HTML(<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="color-scheme" content="dark">
<title>Road Assist · 行车设置</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0b1015;color:#f2f5f8;font:15px/1.5 system-ui,sans-serif;font-variant-numeric:tabular-nums;--accent:#66e2c6;--muted:#9baaba;--line:#2c3743}
main,footer>div{max-width:880px;margin:auto;padding:16px}
main{padding-bottom:calc(110px + env(safe-area-inset-bottom))}
header,.row,summary,footer>div{display:flex;align-items:center;justify-content:space-between;gap:10px}
header{margin:6px 0 20px}
h1,h2,p{margin:0}h1{letter-spacing:-.7px;font-size:23px}h1 span,.accent{color:var(--accent)}h2{font-size:17px}
p,small,.meta,output{color:var(--muted);font-size:13px}
p{margin:8px 0}section,details{padding:16px;margin-bottom:14px;border:1px solid #25303b;background:#151d26;border-radius:18px}
.measure{display:grid;grid-template-columns:repeat(3,1fr);text-align:center;padding:18px 0;border-bottom:1px solid var(--line)}
.measure strong{display:block;font-size:clamp(26px,8vw,40px);line-height:1.35;font-weight:550}
.measure div+div{border-left:1px solid var(--line)}
#live{font-size:12px;color:#ffcd8c}#live.good{color:var(--accent)}
#live:before{content:"";display:inline-block;vertical-align:2px;background:currentColor;border-radius:50%;width:7px;height:7px;margin-right:6px}
button,select,input{font:inherit;color:inherit;accent-color:var(--accent);cursor:pointer}
input,select,button{border-radius:10px;min-height:42px;padding:8px 10px;background:#222e3a;border:1px solid #374551;min-width:0}
input[type=checkbox]{appearance:none;width:46px;min-height:26px;padding:3px;border:0;border-radius:20px;background:#415061;margin:0}
input[type=checkbox]:before{content:"";display:block;border-radius:50%;width:20px;height:20px;background:white}
input:checked{background:#218977}input:checked:before{margin-left:auto}
input[type=color]{width:74px;padding:4px}
input[type=range]{width:100%;padding:0;margin:0;border:none}
button{font-weight:600}button:disabled{opacity:.5;cursor:default}
label{display:flex;justify-content:space-between;align-items:center;gap:8px}
fieldset{border:0;padding:0;margin:0;min-width:0}
.pair{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.pair label{display:block;font-size:13px;color:var(--muted)}
.pair input,.pair select{display:block;width:100%;font-size:16px;margin-top:5px;color:#fff}
#rules{display:grid;grid-template-columns:repeat(auto-fit,minmax(116px,1fr));gap:8px;max-height:300px;overflow:auto}
#rules label{padding:3px 5px 3px 10px;border-radius:12px;background:#10171f}
#rules select{width:78px;border:0}
#rules label:has(.set){color:var(--accent)}
#rules .set{color:var(--accent);background:#183a38}
summary{cursor:pointer;font-weight:600;min-height:32px}
summary:after{content:"＋";color:var(--muted)}details[open] summary:after{content:"－"}
details details{border:none;background:#10171f;margin:12px 0 0}
.lamps{display:grid;grid-template-columns:1fr 44px 1fr;gap:12px;text-align:center;align-items:center;margin:16px 0}
.side{padding:13px 0;font-weight:600;color:#c0cfdc;border-radius:12px;background:#0c141b;box-shadow:inset 0 4px 0 var(--glow,#34424f)}
svg{width:44px;display:block}
footer{position:fixed;bottom:0;left:0;right:0;background:#101821;border-top:1px solid var(--line);padding-bottom:env(safe-area-inset-bottom)}
footer button{background:var(--accent);color:#102d29;border:0;padding:10px 22px;white-space:nowrap}
#note{overflow-wrap:anywhere}hr{border:0;border-top:1px solid var(--line);margin:14px 0}
@media(min-width:700px){.grid{display:grid;grid-template-columns:1fr 1fr;gap:16px;align-items:start}}
</style>
</head>
<body>
<main>
<header><h1>Road <span>Assist</span></h1><span id="live">连接中</span></header>
<section aria-label="车辆实时状态">
<div class="row"><h2>行车数据</h2><small id="fsd">FSD —</small></div>
<div class="measure">
<div><small>地图限速</small><strong id="limit">—</strong></div>
<div><small>巡航设定</small><strong id="cruise">—</strong></div>
<div><small>建议目标</small><strong id="target" class="accent">—</strong></div>
</div>
<p class="row"><span id="reason">等待车辆数据</span><span>km/h</span></p>
</section>
<fieldset id="settings" disabled>
<div class="grid">
<div>
<section>
<label><h2>速度编排</h2><input id="speed" type="checkbox" role="switch"></label>
<p>仅显示调速建议，不向车辆发送调速指令。只匹配已配置的限速，偏移单位为 km/h。</p>
<div id="rules"></div>
</section>
<details id="simulation">
<summary>本地调速模拟</summary>
<p>使用本页规则草稿，每 0.5 秒模拟一步。可模拟异常反馈，不读写车辆。</p>
<div class="pair">
<label>限速<select id="simLimit"></select></label>
<label>巡航设定<input id="simStart" type="number" min="5" max="150" value="60" step="0.5"></label>
</div>
<label>模拟反馈<select id="feedback"><option value="ok">正常</option><option value="timeout">超时</option><option value="mismatch">变化不符</option><option value="manual">人工接管</option></select></label>
<div class="row" style="margin-top:12px"><output id="simResult" aria-live="polite">未开始</output><button id="run">开始模拟</button></div>
</details>
</div>
<div>
<section>
<label><h2>盲区氛围灯</h2><input id="lamp" type="checkbox" role="switch"></label>
<div class="lamps">
<div class="side" id="left">左侧 —</div>
<svg viewBox="0 0 44 84" aria-hidden="true" fill="none" stroke="#8c9eac" stroke-width="1.5"><rect x="6" y="3" width="32" height="78" rx="11"/><path d="M3 26h4m30 0h4M10 21q12-6 24 0l-3 12H13zM13 59h18l3 9q-12 5-24 0zM11 34v22m22-22v22"/></svg>
<div class="side" id="right">右侧 —</div>
</div>
<p id="lampState">等待灯光数据</p>
<p>原车氛围灯需要 VEHICLE / BODY 总线上的有效灯光报文。请以实际路况和原车提示为准。</p>
<hr>
<label>提醒颜色<input type="color" id="color" value="#ff0000"></label>
<div class="pair" style="margin-top:14px">
<label>白天 <output id="dayPct"></output><input type="range" min="0" max="100" step="5" id="day"></label>
<label>夜间 <output id="nightPct"></output><input type="range" min="0" max="100" step="5" id="night"></label>
</div>
</section>
<details><summary>总线诊断</summary>
<p id="canA">CAN A —</p><p id="canB">CAN B —</p><p id="errors">—</p>
</details>
</div>
</div>
</fieldset>
</main>
<footer><div><small id="note" role="status">正在读取设置</small><button id="save" disabled>保存设置</button></div></footer>
<script>
'use strict';
const $=id=>document.getElementById(id), signed=n=>n>0?'+'+n:String(n);
const reasons={NO_MAP:'等待有效公制地图限速',OFF:'速度编排已关闭',NO_DAS:'等待驾驶辅助状态',NO_RULE:'未匹配限速规则',NO_DI:'等待巡航设定报文',NOT_KPH:'非公制巡航单位',NO_FSD:'FSD 未激活',NO_CRUISE:'巡航未激活',NO_SWITCH:'等待有效滚轮状态',OVERRIDE:'人工操作，编排暂停',WAIT:'等待反馈',AT_TARGET:'已达目标',PREVIEW:'建议步进'};
const rules=[];
for(let limit=5;limit<=145;limit+=5){
  const label=document.createElement('label'), select=document.createElement('select');
  label.append(String(limit),select);
  $('rules').append(label);
  $('simLimit').add(new Option(limit,limit));
  select.add(new Option('未设',127));
  for(let v=-30;v<=30;v+=5) if(limit+v>=5&&limit+v<=145)select.add(new Option(signed(v),v));
  rules.push(select);
}
$('simLimit').value=60;
function refresh(){
  for(const s of rules)s.classList.toggle('set',s.value!=='127');
  for(const id of ['day','night'])$(id+'Pct').value=$(id).value+'%';
}
let timer;
function stopSim(msg){
  clearInterval(timer);timer=null;$('run').textContent='开始模拟';$('simResult').value=msg;
}
$('run').onclick=()=>{
  if(timer)return stopSim('已停止');
  const limit=+$('simLimit').value,offset=+rules[limit/5-1].value,target=limit+offset;
  let speed=+$('simStart').value;
  if(offset===127)return stopSim('请先配置该档限速');
  if(!speed||!$('simStart').checkValidity())return stopSim('请输入 5 至 150，步长 0.5');
  $('run').textContent='停止';
  $('simResult').value=speed+' → '+target+' km/h';
  let pending=0, sent=0;
  timer=setInterval(()=>{
    if(pending){
      const feedback=$('feedback').value;
      if(feedback==='manual')return stopSim('人工接管 · 已暂停');
      if(feedback==='timeout'){
        if(performance.now()-sent>=1200)return stopSim('反馈超时 · 已暂停');
        return;
      }
      const actual=feedback==='mismatch'?-pending:pending;
      if(actual!==pending)return stopSim('反馈不符 · 已暂停');
      speed+=actual;pending=0;
    }
    const delta=target-speed,step=Math.sign(delta)*(Math.abs(delta)>=5?5:1);
    if(Math.abs(delta)<1)return stopSim('模拟完成 · '+speed+' km/h');
    pending=step; sent=performance.now();
    $('simResult').value=speed+' → '+target+' km/h · '+signed(step);
  },500);
};
$('settings').oninput=e=>{
  stopSim('未开始');
  if(e.target.closest('#simulation'))return;
  refresh();$('note').textContent='修改尚未保存';
};
async function request(path,options={}){
  const res=await fetch('/api/'+path,{...options,mode:'same-origin',cache:'no-store',signal:AbortSignal.timeout(3500)});
  if(!res.ok)throw Error((await res.text()).slice(0,80)||'HTTP '+res.status);
  return res;
}
let loaded=false;
async function configure(){
  $('save').disabled=true;
  const values=new URLSearchParams();
  if(loaded){
    for(const k of ['speed','lamp'])values.set(k,Number($(k).checked));
    for(const k of ['day','night','color'])values.set(k,$(k).value);
    values.set('offsets',rules.map(s=>s.value).join(','));
    $('settings').disabled=true;
  }
  try{
    if(loaded){
      await request('config',{method:'POST',headers:{'X-RoadAssist':'1'},body:values});
      $('note').textContent='已保存到设备';
    }else{
      const cfg=await (await request('config')).json();
      for(const k of ['speed','lamp'])$(k).checked=cfg[k];
      for(const k of ['day','night','color'])$(k).value=cfg[k];
      rules.forEach((s,i)=>s.value=cfg.offsets[i]);
      refresh();loaded=true;$('note').textContent='请在停车时设置';
    }
  }catch(err){$('note').textContent=(loaded?'保存失败 · ':'读取失败 · ')+err.message}
  $('save').disabled=false;$('settings').disabled=!loaded;$('save').textContent=loaded?'保存设置':'重新读取';
}
$('save').onclick=configure;
async function poll(){
  let s;
  try{s=await (await request('status')).json()}catch{}
  $('live').textContent=s?'设备已连接':'设备离线';
  $('live').classList.toggle('good',!!s);
  for(const k of ['limit','cruise','target'])$(k).textContent=s?.[k]||'—';
  $('fsd').textContent='FSD '+(!s||s.reason==='NO_DAS'?'—':s.fsd?'已激活':'未激活');
  $('reason').textContent=s?(reasons[s.reason]||s.reason)+(s.step?' '+signed(s.step):''):'实时数据不可用';
  for(const [id,mask,name] of [['left',1,'左侧'],['right',2,'右侧']]){
    const side=$(id);
    side.textContent=name+' '+(s?['无提醒','提醒','警告','未知'][s[id]]:'—');
    side.style.setProperty('--glow',s&&(s.warning&mask)?$('color').value:'#34424f');
  }
  $('lampState').textContent=s?((s.night?'夜间':'白天')+' · '+s.brightness+'% · '+(s.lampReady?'灯光模板可用':'缺少灯光模板')):'灯光数据不可用';
  $('canA').textContent='CAN A · '+(s?s.a+' · 接收 '+s.rxA:'—');
  $('canB').textContent='CAN B · '+(s?s.b+' · 接收 '+s.rxB:'—');
  $('errors').textContent=s?'异常 '+s.bad+' · 灯光提交 '+s.lightTx+' · 失败 '+s.lightFail:'—';
  setTimeout(poll,1000);
}
configure();poll();
</script>
</body>
</html>)HTML";
