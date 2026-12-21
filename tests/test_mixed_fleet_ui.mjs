// MIXED_URL must be a disposable, empty UL3 room. This test rebuilds its lineup.
import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import test from 'node:test';
import {heavyHint,seatChassis,seatProfile,vehicleName} from '../web/vehicles.js';

const team=['sentry','cross','heavy'],preset=[...team,...team];

test('focused and controlled seats do not inherit the primary chassis',()=>{
  const chassisByProfile={sentry:{name:'哨兵'},cross:{name:'过洞步兵'}};
  const s={profile:'mixed',chassis:chassisByProfile.sentry,chassisByProfile,seatProfiles:preset};
  assert.equal(seatProfile(s,3),'sentry');
  assert.equal(seatChassis(s,1),chassisByProfile.cross);
  assert.equal(seatChassis(s,2),null);
  assert.equal(vehicleName(s,5),'重装');
  s.cars=[{profile:'sample'}];
  assert.equal(vehicleName(s,0),'标准样车');
  assert.equal(seatProfile({profile:'sample'},1),'sample');
});

test('declining a remote detach must not suppress fire on a latched Heavy',()=>{
  const car={drive:{arm:{head_mounted:true,hint:'请先返回装配区'}},referee:{ammo:1,role:'heavy'}};
  assert.equal(heavyHint(car),'');
  car.referee.ammo=0;
  assert.match(heavyHint(car),/按 J 兑换 42 mm/);
  car.drive.arm.head_mounted=false;
  assert.equal(heavyHint(car),car.drive.arm.hint);
});

test('live mixed UL3 models, controls, HUD, mirrored and independent slots',
  {skip:!process.env.MIXED_URL},async t=>{
  const url=new URL(process.env.MIXED_URL);
  assert.equal(url.hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  const args=['--enable-unsafe-swiftshader','--enable-webgl','--no-proxy-server'];
  if(process.env.SENTRY_SOFTWARE)args.push('--use-angle=swiftshader');
  const browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||'chrome',args});
  t.after(()=>browser.close());
  const page=await browser.newPage({viewport:{width:1920,height:1000}});
  page.setDefaultTimeout(25000);
  const info=await (await page.request.get(new URL('/api/status',url).href)).json();
  assert.deepEqual([info.clients,info.field,info.profile,info.seatProfiles],[0,'ul3','mixed',preset]);
  const errors=[],inputs=[],assets=[],runeSwitches=[];
  let state;
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('response',r=>{
    if(r.url().endsWith('.glb')&&r.ok())assets.push(new URL(r.url()).pathname);
  });
  page.on('websocket',ws=>{
    ws.on('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='input')inputs.push(msg);
      if(msg.type==='vision')runeSwitches.push(msg);
    });
    ws.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='state'&&msg.ready&&!msg.loading)state=msg;
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
    });
  });
  const q=s=>page.locator(s),click=s=>q(s).click(),press=key=>page.keyboard.press(key);
  const tag=text=>page.waitForFunction(value=>document.querySelector('#carTag').textContent===value,text);
  async function seat(i,name){
    await click('#seatBtn');
    const row='#cars .row:nth-child('+(i+1)+') button:first-child';
    assert.ok((await q(row).textContent()).startsWith(name));
    await click(row);
    await tag(name);
    // Focus moves immediately. Wait for the room to grant the driving seat
    // before sending J or opening the seat's operator controls.
    await q(row+' small').filter({hasText:/^(驾驶中|导航中)$/}).waitFor({state:'attached'});
    await page.waitForFunction(name=>document.querySelector('#seatLabel').textContent===name,name.split(' · ')[0]);
  }
  async function hud(name,limit,armed,assist=armed){
    await press('o');
    await q('#operatorHud').waitFor();
    assert.equal(await q('[data-ref=model]').textContent(),name);
    assert.ok((await q('[data-ref=watts]').textContent()).endsWith('/ '+limit+' W'));
    assert.equal(await q('[data-ref=reticle]').isVisible(),armed);
    assert.equal(await q('[data-ref=ammoRow]').isVisible(),armed);
    assert.ok(await q('[data-ref=hp]').isVisible());
    await q('[data-ref=weights]').filter({hasText:'权重已加载'}).waitFor();
    assert.equal(await q('[data-ref=assist]').isVisible(),assist);
    if(name==='过洞步兵'){
      // J exchanges supplies outside O, and only toggles the seat flag inside O.
      const coins=state.cars[1].referee.coins;
      for(const enabled of [true,false]){
        await press('j');
        await q(`[data-ref=assist][aria-pressed="${enabled}"]`).waitFor();
        assert.equal(state.cars[1].armorVision.assist,enabled);
        assert.equal(state.cars[1].referee.coins,coins);
      }
    }
    await press('Escape');
  }
  // Inspect the next completed render without changing the scene or the controls.
  async function models(){
    return page.evaluate(async()=>{
      const {Arena}=await import('/arena.js');
      return new Promise(resolve=>{
        const draw=Arena.prototype.draw;
        Arena.prototype.draw=function(...args){
          Arena.prototype.draw=draw;
          draw.apply(this,args);
          resolve(this.cars.map(o=>o.getObjectByName('Fork1')?'sentry':
            o.getObjectByName('Turret_lift')?'cross':o.getObjectByName('DetachHead')?'heavy':o.cost>0?o.profile:null));
        };
      });
    });
  }
  await page.goto(url.href);
  await tag('红方 01 · 哨兵');
  await page.waitForFunction(()=>document.querySelector('#seatLabel').textContent==='红方 01');
  assert.deepEqual(await models(),preset);
  assert.deepEqual(state.cars.map(c=>c.referee.number),[7,3,1,7,3,1]);
  assert.match(await q('#roundStatus').innerText(),/哨兵 7 · 200 金币 · 补给 25%\/s/);
  for(const seat of [0,1,2,3,4,5]){
    const response=await page.request.get(new URL('/api/camera-profile?seat='+seat,url).href);
    assert.equal(response.status(),200);
    const config=await response.json();
    assert.equal(config.id,'hikvision');
    assert.deepEqual(config.mount,{translation_m:[0,0,0],rpy_deg:[0,0,0]});
  }
  assert.deepEqual(assets.sort(),['/fields/ul3.glb','/local-models/cross.glb','/local-models/heavy.glb','/local-models/sentry.glb']);
  await page.mouse.move(950,480);
  await page.mouse.wheel(0,260);
  await click('#field');
  assert.equal(await q('#slots select:visible').count(),3);
  assert.deepEqual(await q('#slots select:visible').evaluateAll(nodes=>nodes.map(n=>n.value)),team);
  if(process.env.MIXED_SCREENSHOT){
    await page.mouse.move(1700,850);
    await page.screenshot({path:process.env.MIXED_SCREENSHOT});
  }
  await click('#field');
  await press('m');await q('#sentryPanel').waitFor();
  assert.match(await q('#sentryCombat').innerText(),/400\/400.*750\/750/);
  await hud('哨兵',100,true);
  await click('#seatBtn');
  await q('#navMode').selectOption('autonomous');
  await click('#navEnable');
  await page.waitForFunction(()=>document.querySelector('#navStatus').textContent.includes('自主 ·'));
  await seat(1,'红方 02 · 过洞步兵');
  await press('m');await q('#crossPanel').waitFor();
  assert.equal(await q('#sentryPanel').isVisible(),false);
  assert.match(await q('#crossPanel [data-metric=hp]').innerText(),/350 \/ 350/);
  assert.match(await q('#roundStatus').innerText(),/步兵 3 · 200 金币/);
  await press('j');
  await page.waitForFunction(()=>document.querySelector('#roundStatus').textContent.includes('190 金币'));
  assert.equal(state.cars[1].referee.ammo,10);
  assert.equal(state.cars[0].referee.coins,190);
  assert.equal(state.cars[3].referee.coins,200);
  await press('z');await press('x');
  assert.ok(inputs.some(m=>m.posture==='retract')&&inputs.some(m=>m.posture==='extend'));
  await hud('过洞步兵',75,true);
  assert.equal(state.navigation.mode,'autonomous');
  await seat(5,'蓝方 03 · 重装');
  await press('m');await q('#sentryPanel').waitFor();
  await q('#headState').filter({hasText:'未装头'}).waitFor();
  inputs.length=0;
  await press('z');await press('w');
  await hud('重装',50,true,false);
  assert.ok(inputs.some(m=>m.f===1));
  assert.ok(inputs.every(m=>!m.posture&&!m.feed&&!m.fire));
  await press('h');await q('#headState').filter({hasText:'抓取中'}).waitFor();
  assert.equal(state.cars[2].drive.arm.state,'STOWED');
  await press('m');await press('k');await q('#robotDialog').waitFor();await press('Escape');
  await press('o');
  assert.equal(await q('#operatorHud').isVisible(),false);
  assert.ok(state.cars[5].drive.arm.drive_locked);
  assert.equal(state.navigation.mode,'autonomous');
  await seat(0,'红方 01 · 哨兵');
  await press('w');
  await page.waitForFunction(()=>document.querySelector('#navStatus').textContent==='已关闭');
  assert.equal(state.navigation.enabled,false);
  const round=state.roundId;
  await click('#resetBtn');await click('#apply');
  await page.waitForFunction(()=>document.querySelector('#notice').textContent==='本局已重置');
  assert.ok(state.roundId>round);
  assert.equal(state.navigation.enabled,false);
  assert.equal(state.cars[1].referee.ammo,0);
  assert.deepEqual(state.referee.coins,{red:200,blue:200});
  await click('#field');
  await q('#slots [data-seat="0"]').selectOption('sample');
  await click('#applyLineup');
  await tag('红方 01 · 标准样车');
  assert.deepEqual(await models(),['sample','cross','heavy','sample','cross','heavy']);
  await press('o');
  await q('[data-ref=weights]').filter({hasText:'权重已加载'}).waitFor();
  assert.equal(state.cars[0].armorVision.meta.profile,'sample');
  assert.equal(await q('[data-ref=assist]').isVisible(),false);
  await press('Escape');
  await click('#field');
  await q('#mirror').uncheck();
  assert.equal(await q('#slots select:visible').count(),6);
  await q('#slots [data-seat="3"]').selectOption('sentry');
  await click('#applyLineup');
  await page.waitForFunction(()=>document.querySelector('#cars .row:nth-child(4)').textContent.includes('哨兵'));
  assert.deepEqual(await models(),['sample','cross','heavy','sentry','cross','heavy']);
  await click('#field');await click('[data-profile=mixed]');await click('#apply');
  await tag('红方 01 · 哨兵');
  assert.deepEqual(await models(),preset);
  assert.equal(assets.filter(path=>path.endsWith('cross.glb')).length,1);
  assert.deepEqual(errors,[]);

  await t.test('UC inset and driver-only U switch on both teams and uniform rooms',async()=>{
    async function change(selector){
      await click('#field');await click(selector);await click('#apply');
      await q(selector+'.active').waitFor({state:'attached'});
      await q('#runeBtn').waitFor();
      await q('#visionBtn:enabled').waitFor();
      assert.ok(state.powerRune.interactive);
      await press('b');
      await q('#runePanel').waitFor();
      assert.match(await q('#runeLights').innerText(),/命中 .*激活/);
      const first=await q('#runeFeed').screenshot();
      const time=await q('#runeClock').textContent();
      await page.waitForFunction(t=>document.querySelector('#runeClock').textContent!==t,time);
      assert.notDeepEqual(await q('#runeFeed').screenshot(),first);
      await click('#runeBtn');
      await q('#runePanel').waitFor({state:'hidden'});
    }
    async function toggle(i){
      const count=runeSwitches.length;
      await press('u');
      await q('#visionBtn[aria-pressed=true]').waitFor();
      assert.equal(state.cars[i].runeVision,true);
      await q('#visionLabel').filter({hasText:/^视觉:(搜寻|跟踪|锁定)$/}).waitFor();
      if(state.cars[i].profile==='sentry'&&state.profile==='mixed'){
        const initial=page.viewportSize();
        for(const width of [320,1024]){
          await page.setViewportSize({width,height:768});
          const bar=await q('#views').boundingBox(),score=await q('.scoreboard').boundingBox();
          assert.ok(bar.x>=0&&bar.x+bar.width<=width&&bar.y>=score.y+score.height);
        }
        await page.setViewportSize(initial);
      }
      await click('#visionBtn');
      await q('#visionBtn[aria-pressed=false]').waitFor();
      assert.equal(state.cars[i].runeVision,false);
      assert.deepEqual(runeSwitches.slice(count),[true,false].map(enabled=>({type:'vision',enabled})));
    }
    await change('[data-field=uc]');
    await toggle(0);
    await seat(9,'蓝方 05 · 过洞步兵');
    await toggle(9);
    await seat(7,'蓝方 03 · 重装');
    const count=runeSwitches.length;
    await q('#visionBtn').waitFor({state:'hidden'});
    await press('u');
    await q('#teamUI').waitFor();
    await click('#seatBtn');
    await click('#cars .row:nth-child(6) button:last-child');
    await q('#seatLabel').filter({hasText:'观战'}).waitFor();
    await q('#visionBtn:disabled').waitFor();
    await press('u');
    assert.equal(runeSwitches.length,count);
    for(const profile of ['sentry','cross']){
      await change('[data-profile='+profile+']');
      assert.equal(state.profile,profile);
      await toggle(0);
    }
    assert.deepEqual(errors,[]);
  });
});
