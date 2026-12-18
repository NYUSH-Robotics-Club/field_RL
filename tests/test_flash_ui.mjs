// OPERATOR_PYTHON is the same simulator Python used by tools/check_live_ui.py.
// The fixture never connects to a pre-existing room or writes to local-models.
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {readFileSync} from 'node:fs';
import {createRequire} from 'node:module';
import {join} from 'node:path';
import {createInterface} from 'node:readline';
import test from 'node:test';
import {roomKey,vehicleName} from '../web/vehicles.js';

test('keyed CAD room links and seat-specific labels',()=>{
  for(const address of ['/#key=demo%2Btest','/?key=demo%2Btest','/#demo+test'])
    assert.equal(roomKey(new URL(address,'http://localhost')),'demo+test');
  assert.equal(vehicleName({profile:'mixed',seatProfiles:['sample','custom:bench'],
    chassisByProfile:{'custom:bench':{name:'试验车'}}},1),'试验车');
});

test('keyed live flash updates the real Worker, loads CAD wheels and releases GPU objects on rollback',
  {skip:!process.env.OPERATOR_PYTHON,timeout:90000},async t=>{
  const server=spawn(process.env.OPERATOR_PYTHON,['-c',
    'from tests.test_cad_import_pipeline import serve_browser_fixture; serve_browser_fixture()'],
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
  const page=await browser.newPage({viewport:{width:1440,height:850}});
  page.setDefaultTimeout(25000);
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
  async function flash(change){
    const path=change?'/api/flash':'/api/flash/rollback';
    const res=await page.request.post(new URL(path+url.search,url).href,{data:{seat:0,...change}});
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
  await page.goto(address);
  await q('#seatLabel').filter({hasText:/^红方 01$/}).waitFor();
  assert.equal(new URL(page.url()).hash,'#key=flash-check');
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
  for(const request of [...modules,...models])assert.equal(request.searchParams.get('key'),'flash-check');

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
