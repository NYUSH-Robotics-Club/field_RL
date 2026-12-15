// node --test tests/test_odin1_ui.mjs
// Set ODIN1_URL to an empty, disposable local UL3 standard sample room for Playwright.
import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import test from 'node:test';
import {mountNavigation} from '../web/navigation.js';

test('default, mode change, telemetry, observer and replay guards', t => {
  const elements=new Map();
  const panel={querySelector(id){
    if(!elements.has(id))elements.set(id,{});
    return elements.get(id);
  }};
  globalThis.document={createElement:()=>panel,getElementById:()=>({append(){}})};
  t.after(()=>{delete globalThis.document});
  const messages=[];
  const view=mountNavigation((op,msg)=>messages.push([op,msg]),()=>{});
  const state={navigation:{seat:0,enabled:false,mode:null,state:'off'}};
  const mode=elements.get('#navMode'),on=elements.get('#navEnable'),off=elements.get('#navOff');
  assert.match(panel.innerHTML,/value="auto">全自主决策/);
  mode.value='auto';
  view.update(state,0);
  on.onclick();
  assert.deepEqual(messages.pop(),['navigation',{seat:0,enabled:true,mode:'auto'}]);
  Object.assign(state.navigation,{enabled:true,mode:'auto',fsm:'contest',state:'holding',
    pose:[.01,-.03,Math.PI/2],seen:340,occupied:37,returns:12500,inCenterZone:true,atCenter:true});
  assert.equal(view.update(state,0),'争夺中央 · 已驻留');
  assert.match(elements.get('#navEstimate').textContent,/0.01, -0.03.*90°.*340.*37.*12500.*估计已进入中央区 · 已到达中央点/s);
  Object.assign(state.navigation,{pose:[-.8,-.46,0],atCenter:false});
  view.update(state,0);
  assert.match(elements.get('#navEstimate').textContent,/估计已进入中央区 · 未在中央点/);
  Object.assign(state.navigation,{pose:[1.51,0,0],inCenterZone:false});
  view.update(state,0);
  assert.match(elements.get('#navEstimate').textContent,/估计在中央区外 · 未在中央点/);
  mode.value='patrol';
  view.update(state,0);
  on.onclick();
  assert.equal(messages.pop()[1].mode,'patrol');
  off.onclick();
  assert.deepEqual(messages.pop(),['navigation',{seat:0,enabled:false}]);
  for(const key of ['paused','ended','loading']){
    view.update({...state,[key]:true},0);
    assert.ok(on.disabled&&mode.disabled);
  }
  view.update(state,2);
  assert.ok(on.disabled&&mode.disabled&&off.disabled);
  view.stop();
  assert.equal(messages.length,0);
  for(const s of [{},{...state,mode:'replay'}]){
    view.update(s,0);
    assert.ok(panel.hidden);
  }
});

test('live seat menu, telemetry, manual takeover and disable', {skip:!process.env.ODIN1_URL}, async t=>{
  const {chromium}=createRequire(import.meta.url)('playwright');
  const browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||undefined,
    args:['--enable-unsafe-swiftshader','--enable-webgl','--use-angle=swiftshader','--no-proxy-server']});
  t.after(()=>browser.close());
  const page=await browser.newPage({viewport:{width:1440,height:850}});
  const errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.setDefaultTimeout(12000);
  const url=new URL(process.env.ODIN1_URL);
  assert.equal(url.hostname,'127.0.0.1');
  const room=await (await page.request.get(new URL('/api/status',url).href)).json();
  assert.equal(room.clients,0);
  assert.equal(room.field,'ul3');
  assert.equal(room.profile,'sample');
  await page.goto(url.href);
  await page.waitForFunction(()=>document.querySelector('#seatLabel').textContent==='红方 01');
  const menu=page.locator('#seatBtn'),mode=page.locator('#navMode');
  const status=text=>page.waitForFunction(s=>document.querySelector('#navStatus').textContent.includes(s),text);
  await menu.click();
  assert.deepEqual(await mode.locator('option').allTextContents(),['全自主决策','占领中央','巡航','返回补给']);
  for(const [value,label] of [['auto','全自主决策'],['center','占领中央'],['patrol','巡航'],['supply','返回补给']]){
    if(value!=='auto')await mode.selectOption(value);
    assert.equal(await mode.inputValue(),value);
    await page.locator('#navEnable').click();
    await status(label);
    await menu.click();
    assert.match(await page.locator('#navEstimate').innerText(),/估计位姿.*地图 [1-9].*回波 [1-9].*估计在中央区外 · 未在中央点/s);
  }
  await page.locator('#navOff').click();
  await status('已关闭');
  for(const key of ['w','Space']){
    await menu.click();
    await page.locator('#navEnable').click();
    await status('探索');
    await page.keyboard.down(key);
    await status('已关闭');
    await page.keyboard.up(key);
    await page.waitForTimeout(350);
  }
  assert.deepEqual(errors,[]);
});
