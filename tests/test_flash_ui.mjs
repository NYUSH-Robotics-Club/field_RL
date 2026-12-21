// OPERATOR_PYTHON is the same simulator Python used by tools/check_live_ui.py.
// The fixture never connects to a pre-existing room or writes to local-models.
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {randomUUID} from 'node:crypto';
import {once} from 'node:events';
import {readFileSync,writeFileSync} from 'node:fs';
import {createRequire} from 'node:module';
import {join} from 'node:path';
import {createInterface} from 'node:readline';
import {setTimeout as wait} from 'node:timers/promises';
import test from 'node:test';
import {roomKey,roomQuery,vehicleName} from '../web/vehicles.js';
import {roomLink} from '../web/rooms.js';

test('keyed CAD room links and seat-specific labels',()=>{
  for(const address of ['/#key=demo%2Btest','/?key=demo%2Btest','/#demo+test'])
    assert.equal(roomKey(new URL(address,'http://localhost')),'demo+test');
  const link=roomLink('https://example.test','workbench','demo+test');
  assert.equal(link,'https://example.test/?room=workbench#key=demo%2Btest');
  assert.equal(roomQuery(new URL(link)),'?room=workbench&key=demo%2Btest');
  assert.equal(roomLink('https://example.test','default','key'),'https://example.test/#key=key');
  assert.equal(vehicleName({profile:'mixed',seatProfiles:['sample','custom:bench'],
    chassisByProfile:{'custom:bench':{name:'试验车'}}},1),'试验车');
});

async function start(t,mixed=false){
  const server=spawn(process.env.OPERATOR_PYTHON,['-c',
    'from tests.test_cad_import_pipeline import serve_browser_fixture; serve_browser_fixture('+(mixed?"'ul3','mixed'":'')+')'],
    {cwd:new URL('../',import.meta.url),stdio:['pipe','pipe','inherit']});
  const done=once(server,'exit');
  let browser;
  t.after(async()=>{
    try{await browser?.close()}finally{server.stdin.end();await done}
  });
  const lines=createInterface({input:server.stdout});
  const [line]=await Promise.race([once(lines,'line'),done.then(()=>{throw Error('Test room startup failed')})]);
  const [address,folder]=JSON.parse(line),url=new URL(address);
  assert.equal(url.hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||'chrome',
    args:['--enable-unsafe-swiftshader','--enable-webgl','--no-proxy-server']});
  return {url,folder,browser};
}

test('keyed live flash updates the real Worker, loads CAD wheels and releases GPU objects on rollback',
  {skip:!process.env.OPERATOR_PYTHON,timeout:90000},async t=>{
  const {url,folder,browser}=await start(t);
  const page=await browser.newPage({viewport:{width:1440,height:850}});
  page.setDefaultTimeout(25000);
  const room=await page.request.post(new URL('/api/rooms'+url.search,url).href,{data:{id:'garage'}});
  assert.ok(room.ok(),await room.text());
  url.searchParams.set('room','garage');
  const errors=[],inputs=[],modules=[],models=[];
  let state,channel,connections=0;
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('response',response=>{
    const asset=new URL(response.url());
    if(asset.pathname.startsWith('/api/flash/controller/'))modules.push(asset);
    if(asset.pathname.startsWith('/local-models/custom/'))models.push(asset);
  });
  page.on('websocket',ws=>{
    if(new URL(ws.url()).pathname!='/ws')return;
    channel=ws;connections++;
    ws.on('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='input')inputs.push(msg);
    });
    ws.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='state')state=msg;
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
    });
  });
  const q=s=>page.locator(s),click=s=>q(s).click();
  const headers={'X-Debugger-Id':'outside','X-Debugger-Token':randomUUID()};
  async function flash(change){
    const path=change?'/api/flash':'/api/flash/rollback';
    const res=await page.request.post(new URL(path+url.search,url).href,
      {headers,data:{seat:0,...change}});
    assert.equal(res.status(),200,await res.text());
    const {revision}=await res.json();
    await q('#flashBadge').filter({hasText:'r'+revision+' ·'}).waitFor();
  }
  const ready=()=>q('#flashBadge[data-state="ready"]').waitFor();
  async function drive(expected){
    const motion=channel.waitForEvent('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      return msg.type==='input'&&msg.boost&&Math.abs(msg.f-expected)<1e-5;
    });
    await page.keyboard.down('w');
    await motion;
    await page.waitForFunction(()=>+document.querySelector('#speed').textContent>.1);
    await page.keyboard.up('w');
  }
  await page.goto(url.href);
  await q('#seatLabel').filter({hasText:/^红方 01$/}).waitFor();
  assert.equal(new URL(page.url()).hash,'#key=flash-check');
  assert.equal(new URL(channel.url()).searchParams.get('room'),'garage');
  assert.equal(new URL(await q('#download').getAttribute('href'),url).searchParams.get('room'),'garage');
  const bundle=JSON.parse(readFileSync(new URL('../profiles/demo.rmcar.json',import.meta.url)));
  await flash({bundle,run_check:true});
  await ready();
  assert.match(await q('#notice').textContent(),/已刷写/);
  assert.ok((await q('#programBtn').getAttribute('title')).includes(bundle.vehicle.name));
  // The demo's 0.45 m/s output is normalized by the bundle's 1.5 m/s cap.
  await drive(.3);
  await flash({tune:{max_linear_mps:1}});
  await ready();
  await drive(.45);
  // Hand the sample model back before a different debugger rolls back to it.
  const unlock=await page.request.post(new URL('/api/debug-lock/release'+url.search,url).href,
    {headers,data:{model_key:'profile:sample'}});
  assert.ok(unlock.ok(),await unlock.text());
  await click('#field');await click('#robotEntry');
  await q('#robotFiles').setInputFiles(['model.json','model.glb','controller.rmcar.json'].map(f=>join(folder,f)));
  await click('#robotApply');
  await q('#robotDialog').waitFor({state:'hidden'});
  await q('#carTag').filter({hasText:'测试底盘'}).waitFor();
  await ready();
  assert.equal(state.seatProfiles[0],'custom:browser');
  assert.equal(state.seatProfiles[1],'sample');
  assert.ok(await q('#slots select[data-seat="0"] option[value="custom:browser"]').count());
  assert.equal(models.length,1);
  assert.equal(models[0].pathname,'/local-models/custom/browser/model.glb');
  assert.ok(modules.length>=2);
  for(const request of [...modules,...models]){
    assert.equal(request.searchParams.get('key'),'flash-check');
    assert.equal(request.searchParams.get('room'),'garage');
  }

  // Observe one completed real render. Keep references only to test disposal.
  await page.evaluate(async()=>{
    const {Arena}=await import('/arena.js');
    const draw=Arena.prototype.draw;
    return new Promise(resolve=>{
      Arena.prototype.draw=function(...args){
        Arena.prototype.draw=draw;
        draw.apply(this,args);
        const car=this.cars[0],items=new Set();
        car.traverse(obj=>{
          if(obj.geometry)items.add(obj.geometry);
          if(obj.material)items.add(obj.material);
          if(obj.material?.map)items.add(obj.material.map);
        });
        const counts=[...items].map(()=>0);
        [...items].forEach((item,i)=>item.addEventListener('dispose',()=>counts[i]++));
        window.probe={car,counts};
        resolve();
      };
    });
  });
  await page.keyboard.down('w');
  await page.waitForFunction(()=>{
    const {car}=window.probe;
    return Math.abs(car.getObjectByName('Wheel0').quaternion.w)<.98&&
      +document.querySelector('#speed').textContent>.1;
  });
  await page.keyboard.up('w');
  const pose=await page.evaluate(()=>{
    const {car}=window.probe,get=name=>car.getObjectByName(name);
    return {travel:get('Wheel0').parent.position.z,shadow:get('Shadow').position.z,camera:car.cameraMount.position.toArray(),
      team:get('Team').material.color.getHexString(),carrier:get('Carrier0').parent===get('Wheel0').parent};
  });
  const hub=state.chassisByProfile['custom:browser'].hubs[0];
  assert.deepEqual(pose.camera,state.chassisByProfile['custom:browser'].sensors.CAMERA_MAIN.pos_m);
  assert.ok(Math.abs(pose.travel-hub[2]-state.cars[0].drive.travel[0])<.01);
  assert.ok(Math.abs(pose.shadow)<.05&&pose.carrier);
  assert.equal(pose.team,'fa4255');
  await page.keyboard.press('m');await q('#sentryPanel').waitFor();
  await click('#field');await click('#robotEntry');
  await q('#robotSelect option[value="custom:browser"]').waitFor({state:'attached'});
  await click('#robotRollback');
  await q('#carTag').filter({hasText:bundle.vehicle.name}).waitFor();
  await ready();
  const counts=await page.evaluate(()=>window.probe.counts);
  assert.ok(counts.length>12&&counts.every(n=>n===1),counts);

  // A stale or corrupted fetch must not fall through to raw keyboard driving.
  await page.route('**/api/flash/controller/0?*',route=>route.fulfill({status:200,body:'bad'}),{times:1});
  await flash({bundle});
  await q('#flashBadge[data-state="failed"]').waitFor();
  inputs.length=0;
  await page.keyboard.down('w');
  await page.waitForFunction(()=>+document.querySelector('#speed').textContent<.05);
  await page.keyboard.up('w');
  assert.ok(inputs.length&&inputs.every(m=>m.brake&&m.f===0));
  await flash();await ready();
  assert.equal(connections,1);
  assert.deepEqual(errors,[]);
});

test('second Chrome client debugs, creates and joins a room, sees global conflicts, releases and hands off',
  {skip:!process.env.OPERATOR_PYTHON,timeout:95000},async t=>{
  const {browser,url,folder}=await start(t);
  const errors=[];
  async function tab(){
    const page=await browser.newPage({viewport:{width:1280,height:768}});
    page.setDefaultTimeout(18000);
    page.on('pageerror',e=>errors.push(e.message));
    page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
    page.on('websocket',ws=>ws.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
    }));
    await page.goto(url.href);
    return page;
  }
  const first=await tab();
  const label=(page,id,text)=>page.locator('#'+id).filter({hasText:text}).waitFor();
  await label(first,'host','房主');
  const guest=await tab();
  await label(guest,'host','成员');
  await label(guest,'seatLabel','观战');
  for(const selector of ['#resetBtn','#pauseBtn','#record','#seatBtn','#lineup','[data-profile=heavy]'])
    assert.ok(await guest.locator(selector).isEnabled(),selector);
  await guest.click('#pauseBtn');await label(guest,'stop','已暂停');
  await guest.click('#resetBtn');await guest.click('#apply');await label(guest,'notice','本局已重置');
  await guest.click('#field');
  await guest.selectOption('#slots select[data-seat="0"]','heavy');
  await guest.click('#applyLineup');
  await label(guest,'carTag','重装');
  await guest.click('#field');await guest.click('[data-profile=sample]');await guest.click('#apply');
  await label(guest,'carTag','标准样车');

  const openFlash=async page=>{
    await page.click('#field');await page.click('#robotEntry');
    await page.locator('#robotSelect option[value="sample"]').waitFor({state:'attached'});
  };
  const post=(page,selector,path='/api/flash')=>Promise.all([
    page.waitForResponse(r=>new URL(r.url()).pathname===path&&r.request().method()==='POST'),
    page.click(selector)
  ]).then(([result])=>result);
  await openFlash(guest);
  await guest.locator('#robotFiles').setInputFiles(join(folder,'controller.rmcar.json'));
  const flash=await post(guest,'#robotApply');
  assert.equal(flash.status(),200,await flash.text());
  await guest.locator('#robotDialog').waitFor({state:'hidden'});
  await label(guest,'lockBadge','本页');
  await openFlash(guest);
  await guest.click('#robotDialog summary');
  await guest.fill('#robotTuning input[name=chassis_mass_kg]','17');
  const adjusted=await post(guest,'#robotTune');
  assert.equal(adjusted.status(),200,await adjusted.text());
  const {tuning}=await adjusted.json();
  assert.equal(tuning.chassis_mass_kg,17);
  await guest.locator('#robotDialog').waitFor({state:'hidden'});
  await openFlash(guest);
  const rolled=await post(guest,'#robotRollback','/api/flash/rollback');
  assert.equal(rolled.status(),200,await rolled.text());
  assert.notEqual((await rolled.json()).tuning.chassis_mass_kg,17);

  await guest.click('#roomBtn');
  const holder=(await guest.textContent('#debugIdentity')).replace('本页 ','');
  assert.ok(holder);
  const release='#lockList [data-model="profile:sample"] button';
  await guest.locator(release).waitFor();
  await first.click('#roomBtn');
  await label(first,'lockList',holder);
  assert.equal(await first.locator(release).count(),0);
  await label(first,'roomCount','1/4');
  await first.fill('#newRoom','pit-two');
  await first.click('#createRoom');
  await first.waitForURL('**/?room=pit-two#key=flash-check');
  await label(first,'roomName','pit-two');
  await label(first,'seatLabel',/^红方 01$/);
  await openFlash(first);
  await first.click('#robotDialog summary');
  await first.fill('#robotTuning input[name=damping_ns_per_m]','155');
  await label(first,'lockBadge',holder);
  await first.click('#robotTune');
  await label(first,'robotStatus',holder);await label(first,'robotStatus','秒');
  // A client bypassing the UI guard must still be denied across rooms.
  const endpoint=new URL('/api/flash'+url.search,url);
  endpoint.searchParams.set('room','pit-two');
  const denied=await first.request.post(endpoint.href,{data:{
    seat:0,model_key:'profile:sample',tune:{damping_ns_per_m:155}
  }});
  assert.equal(denied.status(),409);
  assert.ok((await denied.json()).reason.includes(holder));
  await guest.click(release);
  await guest.locator(release).waitFor({state:'detached'});
  await first.locator('#lockBadge').waitFor({state:'hidden'});
  const ok=await post(first,'#robotTune');
  assert.equal(ok.status(),200,await ok.text());
  await label(first,'lockBadge','本页');
  await label(guest,'lockList','pit-two');
  await first.close();
  await guest.locator('#lockAcquire').waitFor();
  await guest.click('#lockAcquire');await guest.locator(release).waitFor();
  await guest.click(release);await guest.locator(release).waitFor({state:'detached'});

  // Fill the server while the room picker is closed. Reopening must update
  // the capacity indicator and disable creation until an empty slot is freed.
  await guest.keyboard.press('Escape');
  for(const id of ['pit-three','pit-four']){
    const created=await guest.request.post(new URL('/api/rooms'+url.search,url).href,{data:{id}});
    assert.ok(created.ok(),await created.text());
  }
  await guest.click('#roomBtn');await label(guest,'roomCount','4/4');
  assert.ok(await guest.locator('#createRoom').isDisabled());
  guest.once('dialog',event=>event.accept());
  await guest.click('[data-room="pit-three"] .remove');
  await label(guest,'roomCount','3/4');
  assert.ok(await guest.locator('#createRoom').isEnabled());
  await guest.locator('[data-room="pit-two"] button').filter({hasText:'加入'}).click();
  await guest.waitForURL('**/?room=pit-two#key=flash-check');
  await label(guest,'roomName','pit-two');await label(guest,'flashBadge','r1');
  assert.deepEqual(errors,[]);
});

test('quickstart drives Chrome through real comfort.cpp then watches the Sentry GLB controller',
  {skip:!process.env.OPERATOR_PYTHON,timeout:120000},async t=>{
  const {browser,url,folder}=await start(t);
  const page=await browser.newPage({viewport:{width:1280,height:768}});
  page.setDefaultTimeout(20000);
  const errors=[],motion=[],states=[];
  let connections=0;
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('websocket',ws=>{
    connections++;
    ws.on('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='input'&&msg.boost)motion.push(msg.f);
    });
    ws.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='state')states.push(msg);
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
    });
  });
  await page.goto(url.href);
  await page.locator('#seatLabel').filter({hasText:/^红方 01$/}).waitFor();

  // The keyed server fixture allocates and removes this temporary workspace.
  const root=join(folder,'..','..'),control=join(root,'precision.cpp');
  const source=readFileSync(new URL('../profiles/control/comfort.cpp',import.meta.url),'utf8');
  writeFileSync(control,source);
  function quickstart(...args){
    const proc=spawn(process.env.OPERATOR_PYTHON,['tools/rmsim_cli.py','quickstart',control,
        '--url',url.origin,'--debugger','compiler',...args],
      {cwd:new URL('../',import.meta.url),stdio:['ignore','pipe','inherit'],
       env:{...process.env,RMSIM_KEY:url.searchParams.get('key'),RMSIM_DEBUG_DIR:join(root,'debugger')}});
    const done=once(proc,'exit'),lines=createInterface({input:proc.stdout})[Symbol.asyncIterator]();
    async function next(){
      const line=await lines.next();
      assert.ok(!line.done,'quickstart closed before publishing a revision');
      const report=JSON.parse(line.value);
      assert.equal(report.check.combinations,128);
      assert.equal(report.flash.check.failed,0);
      return report;
    }
    return {proc,next,done};
  }
  async function until(predicate){
    const deadline=Date.now()+15000;
    while(!predicate()){
      assert.ok(Date.now()<deadline,'live drive stalled '+JSON.stringify({speed:states.at(-1)?.cars[0].v,
        motion:motion.slice(-4),errors}));
      await wait(25);
    }
  }
  async function measure(report,target){
    const {profile,revision,controller,limits}=report.flash;
    await page.locator('#flashBadge[data-state="ready"]').filter({hasText:'r'+revision+' ·'}).waitFor();
    assert.equal(states.at(-1).flash[0].controller,controller);
    assert.equal(states.at(-1).cars[0].profile,profile);
    motion.length=0;
    await page.keyboard.down('Shift');await page.keyboard.down('w');
    const expected=target/limits[0];
    await until(()=>Math.abs(motion.at(-1)-expected)<1e-5);
    const input=motion.at(-1),start=states.at(-1).t;
    await until(()=>states.at(-1).t>=start+.45);
    const speeds=states.filter(s=>s.flash?.[0]?.revision===revision&&s.t>=start+.2).map(s=>s.cars[0].v);
    const speed=speeds.reduce((a,b)=>a+b,0)/speeds.length;
    await page.keyboard.up('w');await page.keyboard.up('Shift');
    await page.keyboard.down('Space');await until(()=>states.at(-1).cars[0].v<.05);await page.keyboard.up('Space');
    t.diagnostic([profile,'r'+revision,'SHA-256 '+controller,'normalized f='+input.toFixed(6),
      'mean speed='+speed.toFixed(4)+' m/s across '+speeds.length+' frames'].join(' · '));
    assert.ok(speed>.15&&Number.isFinite(speed));
    return speed;
  }
  const plain=quickstart();
  const startReport=await plain.next();
  assert.equal((await plain.done)[0],0);
  assert.equal(startReport.flash.profile,'sample');
  await measure(startReport,.7);
  const watcher=quickstart('--cad','local-models/sentry.glb','--manifest','profiles/cad-import-example.json',
    '--id','precision','--watch');
  try{
    const before=await watcher.next();
    assert.ok(before.validation.passed);
    assert.equal(before.flash.profile,'custom:precision');
    const fast=await measure(before,.7);
    writeFileSync(control,source.replace('.7f','.35f'));
    const after=await watcher.next();
    assert.equal(after.cad_revision,before.cad_revision);
    assert.notEqual(after.flash.controller,before.flash.controller);
    assert.equal(after.flash.revision,before.flash.revision+1);
    const slow=await measure(after,.35);
    assert.ok(fast>slow+.1);
    assert.equal(connections,1);
    assert.deepEqual(errors,[]);
  }finally{
    watcher.proc.kill('SIGTERM');
    await watcher.done;
  }
});

test('live UL3 mixed built-ins run both EtherCAT tiers in Chrome without replacing the car',
  {skip:!process.env.OPERATOR_PYTHON,timeout:120000},async t=>{
  const {url,folder,browser}=await start(t,true);
  const page=await browser.newPage({viewport:{width:1440,height:850}});
  page.setDefaultTimeout(20000);
  const q=s=>page.locator(s),errors=[],inputs=[],samples=[];
  let state,connections=0;
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('pageerror',e=>errors.push(e.message));
  page.on('websocket',socket=>{
    connections++;
    socket.on('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='input')inputs.push(msg);
    });
    socket.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
      if(msg.type==='state'&&msg.ready){state=msg;samples.push(msg)}
    });
  });
  const root=join(folder,'..','..'),cpp=join(root,'ethercat.cpp'),key=join(root,'lan.key');
  writeFileSync(key,url.searchParams.get('key')+'\n');
  const source=readFileSync(new URL('../profiles/control/ethercat.cpp',import.meta.url),'utf8');
  async function cli(seat,...args){
    const proc=spawn(process.env.OPERATOR_PYTHON,['tools/rmsim_cli.py',...args,
      '--url',url.origin,'--key-file',key,'--seat',String(seat),
      '--debugger','match-test'],{cwd:new URL('../',import.meta.url),stdio:['ignore','pipe','inherit'],
      env:{...process.env,RMSIM_DEBUG_DIR:join(root,'debug')}});
    let output='';
    proc.stdout.on('data',chunk=>output+=chunk);
    assert.equal((await once(proc,'close'))[0],0);
    return JSON.parse(output);
  }
  async function flash(seat,tier){
    const heavy=seat===2;
    if(!heavy)writeFileSync(cpp,source.replace('1.f : .5f','1.f : '+tier+'f'));
    const {flash}=await cli(seat,'quickstart',heavy?'profiles/control/heavy_ethercat.cpp':cpp,
      '--vehicle',heavy?'profiles/heavy-ethercat.json':'profiles/ethercat.rmcar.json');
    assert.equal(flash.check.failed,0);
    await q('#flashBadge[data-state="ready"]').filter({hasText:'已启用 · r'+flash.revision+' · '+flash.name}).waitFor();
    assert.equal(state.flash[seat].controller,flash.controller);
    return flash.controller;
  }
  async function until(predicate){
    const deadline=Date.now()+36000;
    while(!predicate()){
      assert.ok(Date.now()<deadline,JSON.stringify({last:inputs.at(-1),errors}));
      await wait(20);
    }
  }
  await page.goto(url.href);
  await q('#seatLabel').filter({hasText:/^红方 01$/}).waitFor();
  const round=state.roundId;
  for(const [seat,profile] of [[0,'sentry'],[1,'cross']]){
    if(seat){
      await q('#seatBtn').click();
      await q('#cars .row:nth-child(2) button:first-child').click();
      await q('#seatLabel').filter({hasText:/^红方 02$/}).waitFor();
    }
    const speeds=[],hashes=[];
    for(const tier of [.5,.85]){
      hashes.push(await flash(seat,tier));
      assert.equal(state.roundId,round);
      assert.equal(state.cars[seat].profile,profile);
      assert.ok(await q('#programBtn').isVisible());
      inputs.length=0;
      await page.keyboard.down('w');
      await until(()=>inputs.some(m=>m.velocity===true&&m.f>tier*1.4));
      const start=state.t;
      samples.length=0;
      await until(()=>state.t>start+.68);
      const steady=samples.filter(s=>s.t>start+.35).map(s=>s.cars[seat].v);
      assert.ok(steady.length>=3);
      speeds.push(steady.reduce((a,b)=>a+b,0)/steady.length);
      await page.keyboard.up('w');
      await page.keyboard.down('Space');
      await until(()=>state.cars[seat].v<.05);
      await page.keyboard.up('Space');
    }
    assert.notEqual(hashes[0],hashes[1]);
    t.diagnostic(profile+' normal m/s '+speeds.map(v=>v.toFixed(4)).join(' -> '));
    assert.ok(speeds[0]>.65&&speeds[0]<.9&&speeds[1]>speeds[0]+.35);
    await page.keyboard.press('m');
    await q('#'+profile+'Panel').waitFor();
    await page.keyboard.press('m');
    await page.keyboard.press('k');
    await q('#robotDialog').waitFor();
    await q('#robotDialog details summary').click();
    await until(()=>state.flash[seat]?.revision>0);
    await page.waitForFunction(()=>document.querySelector('#robotTune').disabled===false);
    const tuning=await q('#robotTuning input').evaluateAll(fields=>Object.fromEntries(
      fields.map(el=>[el.name,el.valueAsNumber])));
    assert.equal(Object.keys(tuning).length,8);
    assert.equal(tuning.wheel_torque_nm,2.2);
    assert.equal(tuning.chassis_mass_kg,12);
    await page.keyboard.press('Escape');
    await page.keyboard.press('o');
    await q('#operatorHud').waitFor();
    await page.keyboard.press('f');
    await until(()=>inputs.some(m=>m.velocity&&m.frame==='turret'&&m.fire&&m.feed));
    await page.keyboard.press('Escape');
    await q('#operatorHud').waitFor({state:'hidden'});
    if(seat===1){
      await page.keyboard.press('z');await page.keyboard.press('x');
      for(const posture of ['retract','extend'])await until(()=>inputs.some(m=>m.velocity&&m.posture===posture));
    }else{
      await q('#seatBtn').click();await q('#navMode').selectOption('center');await q('#navEnable').click();
      await until(()=>state.navigation?.enabled&&state.navigation.returns>0);
      await page.keyboard.press('Space');await until(()=>!state.navigation.enabled);
    }
    for(const [mode,status] of [['manual','local'],['room','ready']]){
      await q('#programBtn').click();
      await q('#driveModule').selectOption(mode);await q('#driveApply').click();
      await q('#flashBadge[data-state="'+status+'"]').waitFor();
    }
  }
  await q('#seatBtn').click();
  await q('#cars .row:nth-child(3) button:first-child').click();
  await q('#seatLabel').filter({hasText:/^红方 03$/}).waitFor();
  const hash=await flash(2);
  const arm=()=>state.cars[2].drive.arm;
  await page.keyboard.press('h');
  await until(()=>arm().state==='PICKING');
  const tuned=await cli(2,'tune','--max-linear','0.55','--mass','22');
  await q('#flashBadge[data-state="ready"]').filter({hasText:'r'+tuned.revision+' ·'}).waitFor();
  assert.equal(tuned.controller,hash);
  assert.equal(tuned.model_key,'profile:heavy');
  inputs.length=0;
  await page.keyboard.down('w');
  // The H interlock suppresses even a tuned Worker's SI targets.
  const lockedAt=state.t;
  await until(()=>state.t>lockedAt+.3);
  assert.ok(inputs.every(m=>!m.f&&!m.l&&!m.r&&!m.fire&&!m.feed));
  assert.equal(arm().state,'PICKING');
  assert.ok(state.cars[2].v<.05);
  await page.keyboard.up('w');
  await page.keyboard.press('m');
  await q('#sentryMass').filter({hasText:'22.00 kg'}).waitFor();
  await page.keyboard.press('m');
  await until(()=>arm().state==='MOUNTED');
  assert.ok(arm().head_mounted);
  await page.keyboard.press('h');
  await until(()=>arm().state==='DETACHING');
  const restored=await cli(2,'rollback');
  await q('#flashBadge[data-state="ready"]').filter({hasText:'r'+restored.revision+' ·'}).waitFor();
  assert.equal(restored.controller,hash);
  assert.equal(restored.tuning.max_linear_mps,1.6);
  await until(()=>arm().state==='STOWED');
  assert.equal(state.cars[5].drive.arm.state,'STOWED');
  // Exercise the same speed limit on the ground after returning the head.
  const parked=await cli(2,'tune','--max-linear','0.55','--mass','22');
  await q('#flashBadge[data-state="ready"]').filter({hasText:'r'+parked.revision+' ·'}).waitFor();
  inputs.length=0;
  await page.keyboard.down('w');
  await until(()=>inputs.some(m=>m.velocity&&Math.abs(m.f-.55)<1e-5)&&state.cars[2].v>.35);
  await page.keyboard.up('w');
  assert.equal((await cli(2,'rollback')).controller,hash);
  assert.equal(state.roundId,round);
  assert.ok([0,1,2].every(i=>state.flash[i].controller));
  assert.equal(connections,1);
  assert.deepEqual(errors,[]);
});
