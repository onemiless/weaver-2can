from pathlib import Path
from playwright.sync_api import sync_playwright
import json
html=Path(__file__).resolve().parents[1].joinpath('dashboard.h').read_text().split('R"HTML(')[1].split(')HTML"')[0]
with sync_playwright() as pw:
    browser=pw.chromium.launch(channel="chrome",headless=True)
    p=browser.new_page(viewport={"width":375,"height":785})
    posts=[]
    def route(r):
        req=r.request
        if req.url.endswith('/'):return r.fulfill(content_type='text/html',body=html)
        if req.method=='POST':
            posts.append(req)
            return r.fulfill(json={})
        if req.url.endswith('config'):
            return r.fulfill(json=dict(speed=1,lamp=1,day=100,night=30,color='#ff0000',offsets=[127]*11+[5]+[127]*17))
        return r.fulfill(json=dict(a='PARTY',b='CHASSIS',limit=60,cruise=58,target=65,step=5,fsd=1,left=1,right=0,night=0,brightness=100,lampReady=0,reason='PREVIEW',rxA=12000,rxB=12300,bad=0,warning=1,lightTx=0,lightFail=0))
    p.route('**/*',route)
    p.goto('http://road.test/')
    p.wait_for_function("document.querySelector('#limit').innerText=='60'")
    assert p.locator('#rules select').count()==29
    assert p.evaluate('document.documentElement.scrollWidth<=innerWidth')
    p.click('#simulation summary')
    for code,message in [('ok','模拟完成 · 65'),('timeout','反馈超时'),('mismatch','反馈不符'),('manual','人工接管')]:
        p.select_option('#feedback',code)
        p.fill('#simStart','58')
        p.click('#run')
        p.wait_for_function('m=>document.querySelector("#simResult").value.includes(m)',arg=message,timeout=5000)
    p.click('#save')
    p.wait_for_function('document.querySelector("#note").innerText.includes("已保存")')
    assert posts[0].headers['x-roadassist']=='1'
    browser.close()
    print('mobile dashboard PASS')
