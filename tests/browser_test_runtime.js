const { chromium } = require('playwright');
const fs=require('node:fs'),path=require('node:path'),zlib=require('node:zlib');

const DARWIN_SANDBOX_ARGS = [
  '--single-process',
  '--no-zygote',
  '--disable-crash-reporter',
  '--disable-crashpad',
  '--disable-features=NetworkService,NetworkServiceInProcess',
];

function launchBrowser() {
  const options = { headless: true };
  if (process.platform === 'darwin') options.args = DARWIN_SANDBOX_ARGS;
  if (process.env.T2CAN_BROWSER_EXECUTABLE) {
    options.executablePath = process.env.T2CAN_BROWSER_EXECUTABLE;
  }
  return chromium.launch(options).then(englishPages);
}

// The dashboard ends with a zh-CN text overlay that rewrites every English
// label after render. Browser suites assert behaviour against the English
// source strings, so pages served through route.fulfill/setContent drop it.
const ZH_OVERLAY=/<script>\s*\(\(\)=>\{\s*const exact=Object\.fromEntries\([\s\S]*?<\/script>/;
function stripZhOverlay(body) {
  if (Buffer.isBuffer(body)) { const text=body.toString('utf8'); return ZH_OVERLAY.test(text) ? text.replace(ZH_OVERLAY,'') : body; }
  return typeof body === 'string' ? body.replace(ZH_OVERLAY,'') : body;
}
function englishPage(page) {
  const route=page.route.bind(page), setContent=page.setContent.bind(page);
  page.route=(url,handler,opts)=>route(url,(r,req)=>handler(new Proxy(r,{get(t,p){
    if(p==='fulfill')return o=>t.fulfill(o&&o.body!==undefined?{...o,body:stripZhOverlay(o.body)}:o);
    const v=t[p];return typeof v==='function'?v.bind(t):v;
  }}),req),opts);
  page.setContent=(html,opts)=>setContent(stripZhOverlay(html),opts);
  return page;
}
function englishPages(browser) {
  const newPage=browser.newPage.bind(browser), newContext=browser.newContext.bind(browser);
  browser.newPage=async(...a)=>englishPage(await newPage(...a));
  browser.newContext=async(...a)=>{const ctx=await newContext(...a),np=ctx.newPage.bind(ctx);ctx.newPage=async()=>englishPage(await np());return ctx;};
  return browser;
}

// Shared artifact fixtures: every suite executes the editable source and the
// exact gzip bytes served by the firmware, without importing historical tests.
function dashboardArtifacts(root, sourceOnly=false) {
  const artifacts=[{label:'source',html:fs.readFileSync(path.join(root,'dashboard_source.html'),'utf8')}];
  if(!sourceOnly){
    const header=fs.readFileSync(path.join(root,'index_html.h'),'utf8');
    const data=header.match(/INDEX_HTML_GZ\[\][^{]*\{([\s\S]*?)\};/)[1];
    artifacts.push({label:'embedded',html:zlib.gunzipSync(Buffer.from(data.match(/0x[\da-f]+/gi).map(x=>parseInt(x,16)))).toString()});
  }
  return artifacts;
}
function dashboardFonts(root) {
  const header=fs.readFileSync(path.join(root,'lab_fonts.h'),'utf8');
  const bytes=symbol=>Buffer.from(header.match(new RegExp(`${symbol}\\[\\][^{]*\\{([\\s\\S]*?)\\};`))[1].match(/0x[\da-f]+/gi).map(x=>parseInt(x,16)));
  return {'/fonts/geist-lab.woff2':bytes('LAB_GEIST_FONT'),'/fonts/geist-mono-lab.woff2':bytes('LAB_GEIST_MONO_FONT')};
}
module.exports = { launchBrowser, stripZhOverlay, dashboardArtifacts, dashboardFonts };
