// OPERATOR_PYTHON selects the simulator runtime. Chrome uses an ephemeral UL3 mixed room.
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {createRequire} from 'node:module';
import {createInterface} from 'node:readline';
import {mkdir, mkdtemp, readFile, rm, writeFile} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import test from 'node:test';

test('Heavy CAD pickup, dock and return in Chrome',{skip:!process.env.OPERATOR_PYTHON,timeout:220000},async t=>{
  const server=spawn(process.env.OPERATOR_PYTHON,['-c',`
import asyncio, sys, tempfile
from aiohttp.test_utils import TestServer
from arena.session import Room
from server import application
async def main():
    with tempfile.TemporaryDirectory() as folder:
        async with TestServer(application(Room('ul3',folder,profile='mixed'),key='heavy-test')) as server:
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
  page.setDefaultTimeout(42000);
  const errors=[],actions=[],states=new Set(),commands=[];
  let arm,car,shot;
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
      if(msg.cars?.[2]?.drive?.arm){
        car=msg.cars[2];
        arm=car.drive.arm;
        if(car.projectiles?.length)shot=car;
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
  await page.goto(url+'#key=heavy-test');
  async function seat(){
    await page.locator('#seatBtn').click();
    await page.locator('#cars .row:nth-child(3) button:first-child').click();
    await page.waitForFunction(()=>document.querySelector('#seatLabel').textContent==='红方 03');
    await page.locator('#headButton:enabled').waitFor();
  }
  async function until(condition,ms=38000){
    const deadline=Date.now()+ms;
    while(!condition()&&Date.now()<deadline)await page.waitForTimeout(40);
    assert.ok(condition(),JSON.stringify({arm,ref:car?.referee,errors}));
  }
  async function frameHeavy(firing=false,detail=false){
    if(!process.env.HEAVY_SCREENSHOTS)return;
    // Only adjust the orbit camera. Capture the actual WebGL frame before
    // the browser clears the drawing buffer on the next animation frame.
    await page.evaluate(async ([firing,detail])=>{
      const {Arena}=await import('/arena.js');
      const draw=Arena.prototype.draw;
      Arena.prototype.draw=function(...args){
        this.dist=firing?1.55:1.28;
        this.orbit=firing?1.39:2.14;
        this.pitch=firing?.18:.08;
        draw.apply(this,args);
        if(detail){
          const car=this.cars[2],cam=this.camera;
          const head=car.getObjectByName('DetachHead').getWorldPosition(cam.position.clone());
          const aim=head.clone().lerp(car.position,.22);
          aim.z=head.z+.09;
          cam.position.copy(aim);
          cam.position.x-=.64;
          cam.position.y-=.24;
          cam.position.z+=.22;
          cam.lookAt(aim);
          this.render.render(this.scene,cam);
          window.pickupFrame=this.render.domElement.toDataURL();
        }
        if(!firing){Arena.prototype.draw=draw;return}
        const ball=this.shots?.[2]?.find(p=>p.visible);
        const range=ball?.position.distanceTo(this.cars[2].position);
        if(range>.82&&range<1.55){
          window.heavyFlight=this.render.domElement.toDataURL();
          Arena.prototype.draw=draw;
        }
      };
    },[firing,detail]);
    await page.waitForTimeout(400);
  }
  await seat();
  await status('未装头');
  await frameHeavy();
  const mode=page.locator('#heavySwitch');
  assert.equal(arm.control_mode,'kb_mouse');
  await page.keyboard.press('l');
  await page.locator('#notice').filter({hasText:'按 Y 切换'}).waitFor();
  assert.equal(arm.vr.clutch,false);
  // Run the CLI against a real keyed Chrome session. Its companion connection
  // must wait for the mode switch and never claim the browser's driving seat.
  const owner=car.driver;
  const folder=await mkdtemp(join(tmpdir(),'heavy-bridge-'));
  const replay=join(folder,'motion.jsonl');
  await writeFile(replay,Array.from({length:60},(_,seq)=>{
    const a=Math.min(.45,seq*.025),c=Math.cos(a),s=Math.sin(a);
    return JSON.stringify({received_unix:seq/60,topic:'teleop_target',data:{
      seq,timestamp:seq/60,clutch:true,position:[0,0,0],rotation:[[c,-s,0],[s,c,0],[0,0,1]]}});
  }).join('\n'));
  const bridge=spawn(process.env.OPERATOR_PYTHON,
    ['tools/vr_heavy_bridge.py','--url',url,'--seat','2','--replay',replay],
    {cwd:new URL('../',import.meta.url),env:{...process.env,RM_ROOM_KEY:'heavy-test'},stdio:'inherit'});
  const bridgeDone=once(bridge,'exit');
  t.after(async()=>{if(bridge.exitCode===null)bridge.kill();await bridgeDone;await rm(folder,{recursive:true})});
  await mode.click();
  await until(()=>arm.vr.clutch&&arm.tool_yaw_offset>.2,8000);
  assert.equal(car.driver,owner);
  assert.equal((await bridgeDone)[0],0);
  await until(()=>!arm.vr.connected);
  await page.keyboard.press('y');
  await until(()=>arm.control_mode==='kb_mouse'&&!arm.arm_homing);
  assert.equal(car.driver,owner);
  await mode.click();
  await until(()=>arm.control_mode==='vr_arm');
  await page.locator('#heavyBadge').filter({hasText:'仅机械臂可操作'}).waitFor();
  await page.keyboard.down('w');
  for(const key of ['q','Shift','Space','f','g','j','o'])await page.keyboard.press(key);
  await page.mouse.click(800,500);
  await page.keyboard.up('w');
  assert.equal(await page.locator('#operatorHud').isVisible(),false);
  assert.equal(car.drive.gimbal.shooter_allowed,false);
  await page.keyboard.press('l');
  await until(()=>arm.vr.clutch);
  const initialPose=Object.values(arm.joints);
  for(const [key,axis] of [['Period','tool_yaw_offset'],['BracketRight','wrist_pitch_offset'],['Quote','wrist_roll_offset']]){
    await page.keyboard.down(key);
    await until(()=>Math.abs(arm[axis])>.17,4500);
    await page.keyboard.up(key);
  }
  await page.keyboard.press('m');
  await page.keyboard.press('Shift+P');
  await page.waitForTimeout(350);
  await page.locator('#notice.on').waitFor({state:'hidden'});
  await page.waitForTimeout(350);
  await capture('rotation');
  await page.keyboard.press('Shift+P');
  await page.keyboard.press('m');
  await page.keyboard.press('y');
  await until(()=>arm.control_mode==='kb_mouse'&&arm.arm_homing);
  await until(()=>!arm.arm_homing);
  assert.ok(Object.values(arm.joints).every((v,i)=>Math.abs(v-initialPose[i])<1e-6));
  assert.equal(arm.vr.clutch,false);
  const panel=page.locator('#sentryCombat');
  await page.keyboard.press('f');
  await page.locator('#notice').filter({hasText:'未装头：请先在装配区按 H 装头'}).waitFor();
  await page.keyboard.press('m');
  await panel.filter({hasText:'基座'}).waitFor();
  await panel.filter({hasText:'42 mm · 未装头禁射'}).waitFor();
  await panel.filter({hasText:'结合部 · 未接合'}).waitFor();
  await page.keyboard.press('m');
  if(process.env.HEAVY_SCREENSHOTS)await page.locator('#notice.on').waitFor({state:'hidden'});
  await capture('stowed');
  if(process.env.HEAVY_SCREENSHOTS){
    // At red spawn the outside of the left hub faces world +X.
    await page.evaluate(async()=>{
      const {Arena}=await import('/arena.js');
      const draw=Arena.prototype.draw;
      Arena.prototype.draw=function(...args){
        Arena.prototype.draw=draw;
        draw.apply(this,args);
        const cam=this.camera.clone();
        const hub=this.cars[2].getObjectByName('Wheel2').getWorldPosition(cam.position.clone());
        cam.position.copy(hub);
        cam.position.x+=.36;
        cam.position.y+=.072;
        cam.position.z+=.085;
        hub.z+=.038;
        hub.y-=.055;
        cam.lookAt(hub);
        this.render.render(this.scene,cam);
        window.rearLeftFrame=this.render.domElement.toDataURL();
      };
    });
    await page.waitForFunction(()=>window.rearLeftFrame);
    const data=await page.evaluate(()=>window.rearLeftFrame);
    await writeFile('docs/screenshots/heavy/heavy-rear-left.png',Buffer.from(data.split(',')[1],'base64'));
  }
  await page.keyboard.press('Shift+P');
  await page.locator('#wristInset').waitFor();
  await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve()))));
  assert.equal(await page.locator('#track canvas').count(),1);
  await capture('wrist-pip');
  await page.locator('#wristPip').click();
  await page.locator('#wristInset').waitFor({state:'hidden'});
  await page.locator('[data-camera="2"]').click();
  await page.keyboard.press('v');
  await page.locator('#wristView.selected').waitFor();
  await capture('wrist');
  await page.keyboard.press('v');
  await page.locator('[data-camera="0"].selected').waitFor();
  assert.equal(arm.head_mounted,false);
  assert.deepEqual(arm.stage_world,[-5.412,3.74,.403]);
  const start=arm.head_pose_local;
  await page.keyboard.press('h');
  await status('抓取中');
  await status('举升对位中');
  await page.waitForFunction(()=>document.querySelector('#headButton').disabled);
  await until(()=>arm.progress>=.60);
  assert.equal(arm.clamp,1);
  assert.ok(arm.head_pose_local[2]>start[2]+.01);
  if(process.env.HEAVY_SCREENSHOTS){
    await frameHeavy(false,true);
    await page.waitForFunction(()=>window.pickupFrame);
    const data=await page.evaluate(()=>window.pickupFrame);
    await writeFile('docs/screenshots/heavy/heavy-assembling.png',Buffer.from(data.split(',')[1],'base64'));
  }
  await status('已锁紧装头');
  await until(()=>arm.progress===1);
  await capture('mounted');
  assert.equal(arm.head_mounted,true);
  assert.ok(Math.hypot(...arm.head_pose_local.map((v,i)=>v-[0,-.001,.21813981443][i]))<.0003);
  await page.keyboard.press('o');
  await page.locator('[data-ref=heavyArm]').filter({hasText:'已锁紧装头'}).waitFor();
  await page.locator('[data-ref=posture]').filter({hasText:'42 mm · 无弹'}).waitFor();
  await page.locator('[data-ref=warning]').filter({hasText:'在补给区按 J 兑换 42 mm'}).waitFor();
  assert.equal(car.referee.can_exchange,true);
  assert.equal(car.referee.coins,200);
  await page.keyboard.press('j');
  await until(()=>car.referee.ammo===1,5000);
  assert.equal(car.referee.coins,190);
  await page.mouse.click(765,478);
  await until(()=>shot&&car.referee.ammo===0,6000);
  assert.ok(Math.abs(shot.drive.launcher.launch_speed-15.37)<.05);
  await page.keyboard.press('Escape');
  await page.locator('#operatorHud').waitFor({state:'hidden'});
  await page.locator('#headButton').click();
  await status('拆卸归位中');await status('未装头');
  assert.deepEqual(arm.stage_world,[-5.412,3.74,.403]);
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
  await until(()=>!arm.at_stage);
  await page.keyboard.press('h');
  const tooFar='请先开到己方 3v3 装配区工作台旁再装头或拆头';
  await page.locator('#notice').filter({hasText:tooFar}).waitFor();
  assert.equal(errors.pop(),tooFar);
  assert.equal(arm.state,'STOWED');
  assert.deepEqual(arm.head_world,arm.stage_world);
  await page.keyboard.press('y');
  await until(()=>arm.control_mode==='vr_arm');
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
  await mode.click();
  await until(()=>arm.control_mode==='kb_mouse'&&!arm.arm_homing);
  // In practice the physical latch is the only outstanding gate at spawn.
  await page.keyboard.press('m');
  for(const selector of ['#field','[data-timing=free]','#apply'])await page.locator(selector).click();
  await page.locator('#phase').filter({hasText:'自由训练'}).waitFor();
  if(await page.locator('#seatLabel').textContent()!=='红方 03')await seat();
  await page.locator('#headButton:enabled').waitFor();
  await page.keyboard.press('m');
  await panel.filter({hasText:'未装头禁射 · 弹量 200/200'}).waitFor();
  await until(()=>arm.at_stage&&!arm.drive_locked);
  await page.keyboard.press('h');
  await until(()=>arm.state==='PICKING',5000);
  await until(()=>arm.state==='MOUNTED');
  await until(()=>arm.progress===1);
  await panel.filter({hasText:'42 mm · 已解锁'}).waitFor();
  await panel.filter({hasText:/结合部.*轴向.*剪切.*弯矩.*峰值/}).waitFor();
  if(process.env.HEAVY_SCREENSHOTS)await frameHeavy();
  await page.keyboard.press('i');
  await page.waitForFunction(()=>document.querySelector('#sentryCombat').innerText.includes('工作区内'));
  await page.evaluate(()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(()=>resolve()))));
  await capture('workspace');
  await page.keyboard.press('i');
  await page.keyboard.press('m');
  await until(()=>arm.progress===1);
  await frameHeavy(true);
  shot=null;
  await page.keyboard.press('f');
  await until(()=>shot&&car.referee.ammo===199,6000);
  assert.ok(Math.abs(shot.drive.launcher.launch_speed-15.37)<.05);
  if(process.env.HEAVY_SCREENSHOTS){
    await page.waitForFunction(()=>window.heavyFlight);
    const data=await page.evaluate(()=>window.heavyFlight);
    await writeFile('docs/screenshots/heavy/heavy-firing.png',Buffer.from(data.split(',')[1],'base64'));
  }
  await page.keyboard.press('o');
  await page.locator('[data-ref=posture]').filter({hasText:'42 mm · 已解锁'}).waitFor();
  await page.locator('[data-ref=weights]').filter({hasText:'权重已加载'}).waitFor();
  await capture('operator');
  await page.keyboard.press('Escape');
  await page.locator('#operatorHud').waitFor({state:'hidden'});
  // The keyboard sends the same RFU stream as the VR bridge. Return the
  // module to the table without using the automatic trajectory.
  await mode.click();
  await until(()=>arm.control_mode==='vr_arm');
  await page.keyboard.press('l');
  await until(()=>arm.vr.clutch);
  await page.keyboard.press('2');
  await until(()=>arm.dock_aligned);
  await page.keyboard.press('Enter');
  await until(()=>arm.holding_head);
  await page.keyboard.press('y');
  await page.locator('#notice').filter({hasText:'请先放下或锁紧模块'}).waitFor();
  assert.equal(arm.control_mode,'vr_arm');
  await until(()=>car.drive.dock_load?.grip_n>14);
  if(process.env.HEAVY_SCREENSHOTS){
    await frameHeavy();
    await page.locator('#notice.on').waitFor({state:'hidden'});
    await page.keyboard.press('m');
    await panel.filter({hasText:'夹持中'}).waitFor();
    await page.screenshot({path:'docs/screenshots/heavy/heavy-vr.jpg',quality:92});
    await page.keyboard.press('m');
    await page.locator('#wristView').click();
    await page.waitForTimeout(250);
    await capture('wrist-grasp');
    await page.locator('[data-camera="0"]').click();
  }
  await page.keyboard.press('1');
  await until(()=>Math.hypot(...arm.ee_m.map((x,i)=>x-arm.stow_tip[i]))<.005);
  await page.keyboard.press('Enter');
  await until(()=>!arm.holding_head&&!arm.head_mounted&&arm.clamp===0);
  const {park_grip_m:park}=JSON.parse(await readFile(new URL('../local-models/heavy-model.json',import.meta.url))).arm;
  await page.keyboard.press('0');
  await until(()=>Math.hypot(...arm.ee_m.map((x,i)=>x-park[i]))<.0005);
  await page.keyboard.press('l');
  assert.deepEqual(arm.head_world,arm.stage_world);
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
