// OPERATOR_PYTHON selects the simulator runtime. Chrome uses an ephemeral UL1 room.
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {createRequire} from 'node:module';
import {createInterface} from 'node:readline';
import {mkdir, readFile} from 'node:fs/promises';
import test from 'node:test';

test('Heavy CAD pickup, dock and return in Chrome',{skip:!process.env.OPERATOR_PYTHON,timeout:90000},async t=>{
  const server=spawn(process.env.OPERATOR_PYTHON,['-c',`
import asyncio, sys, tempfile
from aiohttp.test_utils import TestServer
from arena.session import Room
from server import application
async def main():
    with tempfile.TemporaryDirectory() as folder:
        async with TestServer(application(Room('ul1',folder,profile='heavy'))) as server:
            print(server.make_url('/'),flush=True)
            await asyncio.to_thread(sys.stdin.read,1)
asyncio.run(main())
`],{cwd:new URL('../',import.meta.url),stdio:['pipe','pipe','inherit']});
  let browser;
  const done=once(server,'exit');
  t.after(async()=>{server.stdin.end();await browser?.close();await done});
  const [url]=await Promise.race([once(createInterface({input:server.stdout}),'line'),
    done.then(()=>{throw Error('Heavy room failed to start')})]);
  assert.equal(new URL(url).hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||'chrome',
    args:['--enable-unsafe-swiftshader','--enable-webgl','--no-proxy-server']});
  const page=await browser.newPage({viewport:{width:1536,height:960}});
  page.setDefaultTimeout(22000);
  const errors=[],actions=[],states=new Set(),commands=[];
  let arm;
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('websocket',ws=>{
    ws.on('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='heavy_head')actions.push(msg.action);
      if(msg.type==='input'&&msg.velocity)commands.push(msg.f);
    });
    ws.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
      if(msg.cars?.[0]?.drive?.arm){
        arm=msg.cars[0].drive.arm;
        states.add(arm.state);
      }
    });
  });
  const status=text=>page.locator('#headState').filter({hasText:text}).waitFor();
  const capture=async name=>{
    if(process.env.HEAVY_SCREENSHOTS){
      const dir='docs/screenshots/heavy';
      await mkdir(dir,{recursive:true});
      await page.screenshot({path:dir+'/heavy-'+name+'.png'});
    }
  };
  await page.goto(url);
  await page.locator('#headButton:enabled').waitFor();
  await status('未装头');
  async function frameHeavy(){
    await page.mouse.move(950,470);
    await page.mouse.down();await page.mouse.move(606,444,{steps:20});await page.mouse.up();
    await page.mouse.wheel(0,-298);await page.mouse.move(1320,745);
  }
  await frameHeavy();
  await page.keyboard.press('m');
  const panel=page.locator('#sentryCombat');
  await panel.filter({hasText:'基座'}).waitFor();
  await panel.filter({hasText:'42 mm · 未装头禁射'}).waitFor();
  await page.keyboard.press('m');
  await capture('stowed');
  assert.equal(arm.head_mounted,false);
  const start=arm.head_pose_local;
  await page.keyboard.press('h');
  await status('抓取中');
  await status('举升对位中');
  await page.waitForFunction(()=>document.querySelector('#headButton').disabled);
  const limit=Date.now()+12000;
  while(arm.progress<.46&&Date.now()<limit)await page.waitForTimeout(30);
  assert.equal(arm.clamp,1);
  assert.ok(arm.head_pose_local[2]>start[2]+.06);
  await capture('assembling');
  await status('已锁紧装头');
  await capture('mounted');
  await page.keyboard.press('m');
  await panel.filter({hasText:'已锁紧装头'}).waitFor();
  await panel.filter({hasText:'42 mm · 裁判锁定'}).waitFor();
  await page.keyboard.press('m');
  await page.keyboard.press('o');
  await page.locator('[data-ref=heavyArm]').filter({hasText:'已锁紧装头'}).waitFor();
  await page.locator('[data-ref=vr]').filter({hasText:'未连接 · 工作区内'}).waitFor();
  await page.locator('[data-ref=posture]').filter({hasText:'42 mm · 裁判锁定'}).waitFor();
  await page.locator('[data-ref=warning]').filter({hasText:'裁判未确认装配'}).waitFor();
  await page.keyboard.press('Escape');
  await page.locator('#operatorHud').waitFor({state:'hidden'});
  assert.equal(arm.head_mounted,true);
  assert.deepEqual(arm.head_pose_local.slice(0,2),[0,0]);
  await page.locator('#headButton').click();
  await status('拆卸归位中');await status('未装头');
  assert.deepEqual(arm.head_pose_local,start);
  assert.deepEqual([...states],['STOWED','PICKING','LIFTING','DOCKING','MOUNTED','DETACHING']);
  assert.deepEqual(actions,['toggle','toggle']);
  await page.locator('#programBtn').click();
  await page.locator('#driveVehicle').click();
  await page.locator('#vehicleDialog').waitFor();
  await page.locator('#vehicleFile').setInputFiles('profiles/heavy-ethercat.rmcar.json');
  await page.locator('#applyVehicle').click();
  await page.locator('#vehicleDialog').waitFor({state:'hidden'});
  await page.locator('#programBtn[data-on="1"]').waitFor({state:'attached'});
  await page.keyboard.down('Shift');
  await page.keyboard.down('w');
  const deadline=Date.now()+6000;
  while(!commands.some(v=>v>1.5)&&Date.now()<deadline)await page.waitForTimeout(50);
  await page.keyboard.up('w');
  await page.keyboard.up('Shift');
  assert.ok(commands.some(v=>v>1.5)&&commands.every(v=>v<=1.60001),JSON.stringify(commands));
  // Keyboard fallback runs through the same WS input and VR telemetry.
  await page.keyboard.press('m');
  await panel.filter({hasText:'未连接'}).waitFor();
  // Compile the overlay before starting a time-sensitive 150 ms input stream.
  await page.keyboard.press('i');
  await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>
    requestAnimationFrame(()=>requestAnimationFrame(()=>resolve())))));
  await page.keyboard.press('l');
  await panel.filter({hasText:'离合器激活'}).waitFor();
  const initial=arm.ee_m[0];
  await page.keyboard.down('ArrowUp');
  const jogDeadline=Date.now()+4000;
  while(arm.ee_m[0]<=initial+.002&&Date.now()<jogDeadline)await page.waitForTimeout(25);
  await page.keyboard.up('ArrowUp');
  assert.ok(arm.ee_m[0]>initial+.002,JSON.stringify({arm,errors}));
  await page.keyboard.down('PageDown');
  await panel.filter({hasText:'越界限幅 · 车体'}).waitFor();
  await page.keyboard.up('PageDown');
  await page.keyboard.press('Enter');
  await panel.filter({hasText:'夹爪闭合'}).waitFor();
  await page.keyboard.press('i');
  await page.keyboard.press('l');
  await panel.filter({hasText:'未连接'}).waitFor();
  // In practice the physical latch is the only outstanding gate at spawn.
  await page.keyboard.press('m');
  for(const selector of ['#field','[data-timing=free]','#apply'])await page.locator(selector).click();
  await page.locator('#phase').filter({hasText:'自由训练'}).waitFor();
  await page.keyboard.press('m');
  await panel.filter({hasText:'未装头禁射 · 弹量 200/200'}).waitFor();
  await page.keyboard.press('h');
  await status('已锁紧装头');
  await panel.filter({hasText:'42 mm · 已解锁'}).waitFor();
  if(process.env.HEAVY_SCREENSHOTS)await frameHeavy();
  await page.keyboard.press('i');
  await page.waitForFunction(()=>document.querySelector('#sentryCombat').innerText.includes('工作区内'));
  await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve()))));
  await capture('workspace');
  await page.keyboard.press('i');
  await page.keyboard.press('m');
  await page.keyboard.press('o');
  await page.locator('[data-ref=posture]').filter({hasText:'42 mm · 已解锁'}).waitFor();
  await page.locator('[data-ref=weights]').filter({hasText:'权重已加载'}).waitFor();
  await capture('operator');
  assert.deepEqual(errors,[]);
});

test('Heavy offline drive v1 has no host imports and follows the 2 ms cycle',async()=>{
  const path=new URL('../profiles/heavy-ethercat.rmcar.json',import.meta.url);
  const pkg=JSON.parse(await readFile(path,'utf8'));
  const {module,instance}=await WebAssembly.instantiate(Buffer.from(pkg.wasm,'base64'));
  assert.deepEqual(WebAssembly.Module.imports(module),[]);
  const d=instance.exports;
  assert.equal(d.abi(),1);
  const check=(x,y,w,status=0)=>{
    assert.equal(d.ecsim_status(),status);
    for(const [v,target] of [[d.forward(),x],[d.left(),y],[d.ccw(),w]])
      assert.ok(Math.abs(v-target)<1e-5,`${v} ≠ ${target}`);
  };
  d.step(.001,0,0,1,0,-1,0,0);
  check(0,0,0,2);
  d.step(.001,0,0,1,0,-1,0,0);
  check(.0048,0,-.0096);
  for(let i=0;i<10;i++) d.step(.04,1.3,-2.1,1,0,-1,0,0);
  check(.7,0,-.9);
  assert.equal(d.ecsim_ticks(),201);
  d.step(.002,0,0,1,0,1,1,1);
  check(0,0,0,1);
  for(let i=0;i<20;i++)d.step(.04,0,0,1,1,1,1,0);
  check(1.6/Math.SQRT2,1.6/Math.SQRT2,2.2);
  d.step(.002,NaN,0,1,0,0,1,0);
  check(0,0,0,3);
  d.step(.121,0,0,1,0,0,1,0);
  check(0,0,0,6);
});

test('Heavy Python and WebAssembly controllers agree on variable time steps',
  {skip:!process.env.OPERATOR_PYTHON},async()=>{
    const {execFileSync}=await import('node:child_process');
    const trace=JSON.parse(execFileSync(process.env.OPERATOR_PYTHON,['-c',`
import json, random
from arena.heavy import HeavyEthercatController
drive = HeavyEthercatController()
rng = random.Random(709)
trace = []
for i in range(2000):
    if i % 31 == 0:
        axes = [rng.uniform(-1., 1.) for _ in range(3)]
        boost = rng.randrange(2)
    dt = rng.choice([.001, .002, .017, .020, .033, .04, .076, .12])
    args = [dt, rng.uniform(0., 1.9), rng.uniform(-2.6, 2.6), *axes, boost, int(i % 151 == 150)]
    trace.append([args, drive.step(*args), drive.clock.status, drive.clock.ticks])
print(json.dumps(trace))
`],{cwd:new URL('../',import.meta.url),encoding:'utf8'}));
    const path=new URL('../profiles/heavy-ethercat.rmcar.json',import.meta.url);
    const pkg=JSON.parse(await readFile(path,'utf8'));
    const {instance}=await WebAssembly.instantiate(Buffer.from(pkg.wasm,'base64'));
    const d=instance.exports;
    for(const [args,expected,status,ticks] of trace){
      d.step(...args);
      assert.equal(d.ecsim_status(),status);
      assert.equal(d.ecsim_ticks(),ticks);
      const actual=[d.forward(),d.left(),d.ccw()];
      actual.forEach((v,i)=>assert.ok(Math.abs(v-expected[i])<1e-5,`tick ${ticks}, axis ${i}`));
    }
  });
