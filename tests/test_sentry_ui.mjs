// node --test tests/test_sentry_ui.mjs
// SENTRY_URL optionally exercises a disposable local UL3 sentry room (resets it).
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createRequire,registerHooks} from 'node:module';
import test from 'node:test';
import {mountNavigation} from '../web/navigation.js';
import {vehicleName,wheelReadings} from '../web/vehicles.js';

const hooks=registerHooks({
  resolve(name,context,next){
    if(name==='three')name='/vendor/three.module.js';
    if(name.startsWith('/vendor/'))name=new URL('../web'+name,import.meta.url).href;
    return next(name,context);
  }
});
const {Arena,teams}=await import('../web/arena.js');
const {operatorProjector}=await import('../web/operator.js');
const {GLTFLoader}=await import('../web/vendor/GLTFLoader.js');
const T=await import('three');
hooks.deregister();

const read=path=>readFileSync(new URL('..'+path,import.meta.url));
const cad=JSON.parse(read('/local-models/sentry-model.json'));
const chassis={...cad.chassis,wheels:cad.wheels,odin1:cad.odin1};
const V=T.Vector3,Z=new V(0,0,1);
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-6,a+' vs '+b);
const vec=(a,b)=>near(a.distanceTo(b),0);
const rotation=(obj,q)=>near(obj.getWorldQuaternion(new T.Quaternion()).angleTo(q),0);

test('operator projection uses the display lens, current eye and viewport',()=>{
  for(const [width,height,fov] of [[1600,900,62],[900,900,62],[520,800,48]]){
    const camera=new T.PerspectiveCamera(fov,width/height,.026,150);
    camera.position.set(3,4,2);
    camera.updateMatrixWorld();
    const eye=[1,0,0,3.1,0,1,0,4,0,0,1,2];
    const project=operatorProjector(camera,eye,width,height);
    const [x,y]=project([.1,.1,-2]);
    const scale=height/(2*Math.tan(fov*Math.PI/360));
    near(x,width/2+.1*scale);
    near(y,height/2-.05*scale);
    assert.equal(project([0,0,1]),null);
  }
});

async function scene(t,software=false){
  const context={fillRect(){},fillText(){},createRadialGradient:()=>({addColorStop(){}})};
  globalThis.document={createElement:()=>({getContext:()=>context})};
  globalThis.location={hash:'#key=test%2Broom'};
  t.after(()=>{delete globalThis.document;delete globalThis.location});
  const loads=[];
  t.mock.method(GLTFLoader.prototype,'loadAsync',function(url){
    loads.push(url);
    const bytes=read(url.split('?')[0]);
    return this.parseAsync(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.length),'');
  });
  const arena=Object.assign(Object.create(Arena.prototype),{
    scene:new T.Scene(),world:new T.Group(),camera:new T.PerspectiveCamera(57,1.6,.026,150),
    view:0,software,render:{render(){}}
  });
  const cars=Array.from({length:6},(_,i)=>({
    i,team:i<3?0:1,p:[i,0,.1415],q:[1,0,0,0],
    drive:{angle:[0,0,0,0],travel:[0,0,0,0],steer:[0,0,0,0]}
  }));
  const state={field:'ul3',profile:'sentry',t:0,cars,chassis,zones:[]};
  await arena.load(state.field,state.profile);
  arena.update(state);
  const draw=()=>arena.draw(state,0,.016);
  draw();
  return {arena,state,loads,draw,base:arena.cars[0]};
}

test('CAD order, signed wheel units and HUD names',()=>{
  assert.equal(vehicleName({profile:'sentry',chassis},0),'哨兵');
  assert.equal(vehicleName({profile:'heavy'},1),'重装');
  const d={rpm:[-101,55.6,20,0],steer:[0,-Math.PI/2,0,Math.PI/3],travel:[-.001,.004,0,.007]};
  assert.deepEqual(wheelReadings(d,0),['-101.0','固定','-1.0']);
  assert.deepEqual(wheelReadings(d,1),['55.6','-90.0','4.0']);
  assert.deepEqual(wheelReadings(d,3),['0.0','60.0','7.0']);
  assert.deepEqual(wheelReadings(null,1),['—','—','—']);
});

test('one GLB, shared detail levels and release on profile change',async t=>{
  const {arena,state,loads,draw,base}=await scene(t,true);
  const {parts}=arena.sentry;
  const cost=level=>parts.reduce((n,p)=>n+p[level].index.count/3,0);
  t.diagnostic('full, mid, lite triangles per car '+['full','mid','lite'].map(cost).join(', '));
  assert.ok(cost('full')>cost('mid')&&cost('mid')>cost('lite'));
  assert.ok(cost('full')+2*cost('mid')+3*cost('lite')<=129000);
  assert.equal(base.level,'mid');
  assert.equal(base.getObjectByName('Frame').material.isMeshLambertMaterial,true);
  assert.equal(base.getObjectByName('Team').material.color.getHexString(),teams[0].slice(1));
  assert.equal(arena.cars[3].getObjectByName('Team').material.color.getHexString(),teams[1].slice(1));
  arena.setView(2);draw();
  assert.ok(arena.cars.every(o=>o.level==='lite'));
  for(const part of parts){
    assert.ok(part.lite.index.count>0);
    for(const o of arena.cars)assert.equal(o.getObjectByName(part.part).geometry,part.lite);
    if(!part.part.startsWith('Wheel'))continue;
    const w=chassis.wheels[Number(part.part.at(-1))];
    const [x,y]=w.roll_direction;
    for(const level of ['full','mid','lite']){
      const p=part[level].attributes.position;
      // A rotation must not lift a simplified tire or roller row off the mat.
      for(let degrees=0;degrees<360;degrees+=3){
        const a=degrees*Math.PI/180,c=Math.cos(a),s=Math.sin(a);
        let radius=0;
        for(let k=0;k<p.count;k++){
          radius=Math.max(radius,c*p.getZ(k)+s*(x*p.getX(k)+y*p.getY(k)));
        }
        assert.ok(Math.abs(radius-w.radius_m)<.0015,part.part+' '+level);
      }
    }
  }
  arena.update({...state,t:.08});draw();
  assert.deepEqual(loads,['/fields/ul3.glb','/local-models/sentry.glb?key=test%2Broom']);
  const resources=new Set(parts.flatMap(p=>[p.lite,p.mid,p.full]));
  resources.add(arena.sentry.shadowMap);
  const disposed=new Set();
  for(const r of resources)r.addEventListener('dispose',()=>{
    assert.ok(!disposed.has(r));disposed.add(r);
  });
  await arena.load('ul3','heavy');
  assert.equal(arena.sentry,null);
  assert.equal(disposed.size,resources.size);
  assert.equal(arena.scene.getObjectByName('Wheel0'),undefined);
});

test('a late GLB cannot replace a newer field or leak resources',async t=>{
  const {arena}=await scene(t);
  const waiting=Promise.withResolvers(),arrived=Promise.withResolvers();
  const load=GLTFLoader.prototype.loadAsync;
  t.mock.method(GLTFLoader.prototype,'loadAsync',async function(url){
    const file=await load.call(this,url);
    if(url.includes('sentry.glb')){
      arrived.resolve(file.scene);await waiting.promise;
    }
    return file;
  });
  const pending=arena.load('ul1','sentry');
  const stale=await arrived.promise;
  const dispose=t.mock.method(stale.getObjectByName('Frame').geometry,'dispose');
  await arena.load('ul3','sample');
  waiting.resolve();
  assert.equal(await pending,false);
  assert.equal(dispose.mock.callCount(),1);
  assert.equal(arena.profile,'sample');
  assert.equal(arena.sentry,null);
});

test('remote poses absorb bursts, hold at the newest sample and reset with the round',async t=>{
  let now=1000;
  t.mock.method(performance,'now',()=>now);
  const {arena,state,draw}=await scene(t);
  const remote=arena.cars[1];
  let last=1;
  for(const gap of [16,16,32,1,2,30,15,16,16]){
    now+=gap;state.t+=.016;
    state.cars[1].p[0]=1+state.t;
    arena.update(state);draw();
    assert.ok(remote.position.x>=last&&remote.position.x<=1+state.t);
    if(gap===2)assert.ok(remote.position.x<1+state.t-.016);
    last=remote.position.x;
  }
  now+=130;draw();
  near(remote.position.x,1+state.t);
  state.roundId=2;state.cars[1].p[0]=1;state.t+=.016;
  arena.update(state);draw();
  near(remote.position.x,1);
});

test('measured travel, offset steering and spin interpolate on the chassis clock',async t=>{
  let now=1000;
  t.mock.method(performance,'now',()=>now);
  const {arena,state,draw,base}=await scene(t);
  const car=state.cars[0],drive=car.drive;
  const mesh=name=>base.getObjectByName(name);
  assert.equal(base.level,'full');
  assert.equal(arena.cars.filter(c=>c.level==='mid').length,2);
  assert.equal(mesh('Frame').material.isMeshStandardMaterial,true);
  assert.equal(base.turret,undefined);
  for(const [i,hub] of chassis.hubs.entries()){
    vec(mesh('Wheel'+i).getWorldPosition(new V()),new V(...hub).add(base.position));
    const fork=mesh('Fork'+i);
    if(i%2){
      const box=new T.Box3().setFromObject(fork);
      // The fork includes the axle and central drive plates, not the top
      // mounting plate, slider blocks or vertical guides.
      assert.ok(box.min.z<.03&&box.max.z>.15&&box.max.z<.154);
      assert.ok(box.getSize(new V()).x<.11&&box.getSize(new V()).y<.11);
      const fixed=new T.Box3().setFromObject(mesh('Carrier'+i));
      assert.ok(fixed.min.z>.1&&fixed.max.z>.19);
    }else assert.equal(fork,undefined);
  }
  now+=40;state.t=.04;car.p[0]=.4;
  drive.angle=[8,-7,2,1];drive.steer=[0,1.4,0,-.7];drive.travel=[.004,-.006,.01,.008];
  arena.update(state);
  now+=20;arena.update(state);draw();
  near(base.position.x,.2);
  const shade=base.children.find(o=>o.material?.map===arena.sentry.shadowMap);
  near(shade.position.z,chassis.ground_z_m+.004+drive.travel.reduce((sum,z)=>sum+z)/8);
  rotation(mesh('Frame'),new T.Quaternion());
  for(const [i,w] of chassis.wheels.entries()){
    const hub=new V(...chassis.hubs[i]);
    const pivot=w.steering_pivot_xy_m?new V(...w.steering_pivot_xy_m,hub.z):hub.clone();
    const turn=new T.Quaternion().setFromAxisAngle(Z,drive.steer[i]/2);
    const spin=new T.Quaternion().setFromAxisAngle(new V(...w.spin_axis).normalize(),drive.angle[i]/2);
    const shift=base.position.clone().addScaledVector(Z,drive.travel[i]/2);
    const centre=hub.clone().sub(pivot).applyQuaternion(turn).add(pivot).add(shift);
    vec(mesh('Wheel'+i).getWorldPosition(new V()),centre);
    vec(mesh('Carrier'+i).getWorldPosition(new V()),hub.add(shift));
    rotation(mesh('Carrier'+i),new T.Quaternion());
    if(w.steering_pivot_xy_m){
      vec(mesh('Fork'+i).getWorldPosition(new V()),centre);
      rotation(mesh('Fork'+i),turn);
    }
    rotation(mesh('Wheel'+i),turn.multiply(spin));
  }
  // A replay seek snaps all joints. The driver looks along +X, independent
  // of the off-axis Odin1 and the fixed upper geometry.
  state.t=0;state.mode='replay';car.q=[Math.SQRT1_2,0,0,Math.SQRT1_2];
  arena.update(state);arena.setView(1);draw();
  near(base.position.x,.4);near(mesh('Wheel0').quaternion.w,Math.cos(4));
  assert.equal(base.visible,false);
  vec(arena.camera.position,new V(.4,.16,.3515));
  vec(arena.camera.getWorldDirection(new V()),new V(0,1,0).applyAxisAngle(new V(1,0,0),-8*Math.PI/180));
  arena.setView(0);draw();assert.equal(base.visible,true);
});

test('Odin1 requires the advertised UL3 red 01 driver and a live session',t=>{
  const elements={};
  const panel={querySelector:id=>elements[id]??={}};
  globalThis.document={createElement:()=>panel,getElementById:()=>({append(){}})};
  t.after(()=>{delete globalThis.document});
  const messages=[];
  const menu=mountNavigation((type,msg)=>messages.push({type,...msg}),()=>{});
  const s={profile:'sentry',field:'ul3',navigation:{seat:0,enabled:false,mode:null}};
  const on=elements['#navEnable'];
  for(const [state,seat] of [[s,1],[s,-1],[{...s,mode:'replay'},0],[{...s,field:'ul1'},0],
    [{...s,profile:'heavy'},0],[{...s,navigation:null},0],[{...s,navigation:{seat:1}},1]]){
    menu.update(state,seat);assert.ok(panel.hidden&&on.disabled);on.onclick();menu.stop();
  }
  for(const key of ['paused','loading','ended']){
    menu.update({...s,[key]:true},0);assert.ok(on.disabled);on.onclick();
  }
  assert.deepEqual(messages,[]);
  menu.update(s,0);assert.ok(!panel.hidden&&!on.disabled);
  for(const mode of ['center','patrol','supply']){
    elements['#navMode'].value=mode;on.onclick();
    assert.deepEqual(messages.pop(),{type:'navigation',seat:0,enabled:true,mode});
  }
});

test('autonomous mode is sentry-only and reports the current branch',t=>{
  const elements={};
  const panel={querySelector:id=>elements[id]??={}};
  globalThis.document={createElement:()=>panel,getElementById:()=>({append(){}})};
  t.after(()=>{delete globalThis.document});
  const messages=[];
  const menu=mountNavigation((type,msg)=>messages.push({type,...msg}),()=>{});
  const navigation={seat:0,enabled:false,mode:null};
  const state={field:'ul3',profile:'sentry',navigation};
  const mode=elements['#navMode'];
  menu.update(state,0);
  assert.match(mode.innerHTML,/value="autonomous">自主决策/);
  assert.doesNotMatch(mode.innerHTML,/value="auto"/);
  mode.value='autonomous';
  elements['#navEnable'].onclick();
  assert.deepEqual(messages.pop(),{type:'navigation',seat:0,enabled:true,mode:'autonomous'});
  Object.assign(navigation,{enabled:true,mode:'autonomous',state:'driving',returns:42,arrivals:0});
  for(const [bt_branch,label] of [['center','争夺中心'],['patrol','巡逻'],['retreat_heal','返回补给']]){
    navigation.bt_branch=bt_branch;
    assert.equal(menu.update(state,0),'自主 · '+label);
  }
  Object.assign(navigation,{healing:true,in_supply_zone:true,state:'holding'});
  assert.equal(menu.update(state,0),'自主 · 基地补血中');
  assert.match(elements['#navStatus'].textContent,/已驻留 · 回波 42/);
  menu.update({...state,profile:'sample',navigation:{seat:0,mode:null,enabled:false}},0);
  assert.doesNotMatch(mode.innerHTML,/value="autonomous"/);
  assert.equal(mode.value,'auto');
  mode.value='autonomous';
  elements['#navEnable'].onclick();
  assert.equal(messages.length,0);
  mode.value='center';
  elements['#navEnable'].onclick();
  assert.equal(messages.pop().mode,'hold');
});

test('desktop manual takeover, operator HUD and switching profiles',{skip:!process.env.SENTRY_URL},async t=>{
  const url=new URL(process.env.SENTRY_URL);
  assert.equal(url.hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  const args=['--enable-webgl','--no-proxy-server'];
  if(process.env.SENTRY_SOFTWARE)args.push('--enable-unsafe-swiftshader','--use-angle=swiftshader');
  const browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||undefined,args});
  t.after(()=>browser.close());
  const page=await browser.newPage({viewport:{width:1200,height:760}});
  page.setDefaultTimeout(20000);
  const room=await (await page.request.get(new URL('/api/status',url).href)).json();
  assert.deepEqual([room.field,room.profile,room.clients,room.mode],['ul3','sentry',0,'drive']);
  const errors=[],inputs=[],requests=[];
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('request',r=>{if(r.url().includes('/sentry.glb'))requests.push(r.url())});
  let autonomous;
  page.on('websocket',socket=>{
    socket.on('framesent',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='input')inputs.push(msg);
    });
    socket.on('framereceived',({payload})=>{
      const {navigation}=JSON.parse(payload);
      if(navigation?.enabled&&navigation.mode==='autonomous'&&navigation.bt_branch){
        autonomous??=navigation;
      }
    });
  });
  const q=s=>page.locator(s),click=s=>q(s).click();
  const waitText=(id,text)=>page.waitForFunction(([id,text])=>
    document.getElementById(id)?.textContent.includes(text),[id,text]);
  const ready=async name=>{
    await waitText('carTag','红方 01 · '+name);
    await page.waitForFunction(()=>document.getElementById('seatLabel').textContent==='红方 01');
  };
  await page.goto(url.href);await ready('哨兵');
  assert.equal(await q('.cross-only:visible,#visionBtn:visible').count(),0);
  assert.ok(await q('#programBtn').isVisible());
  await page.keyboard.press('m');await q('#sentryPanel').waitFor();
  assert.equal(await q('#sentryWheels tbody tr').count(),4);
  await q('#sentryCombat').waitFor();
  const telemetry=await q('#sentryCombat').innerText();
  assert.match(telemetry,/血量 400\/400 · 弹量 750\/750 · 热量 0\/260/);
  assert.match(telemetry,/云台 Y -?\d+\.\d° \/ P -?\d+\.\d°/);
  await click('#seatBtn');
  for(const [mode,label] of [['center','中央驻留'],['patrol','巡航'],['supply','返回补给'],
                             ['autonomous','自主 · 接敌']]){
    await q('#navMode').selectOption(mode);
    await click('#navEnable');await waitText('navStatus',label);
    if(mode==='autonomous'){
      // The default policy's activity badge takes precedence over the BT branch label.
      assert.equal(autonomous.engagement_active,true);
      assert.equal(autonomous.bt_branch,'center');
      assert.equal(autonomous.bt_node,'go_center');
      assert.equal(autonomous.bt_state,'RUNNING');
    }
    await click('#seatBtn');
  }
  await page.waitForFunction(()=>/回波 [1-9]/.test(document.getElementById('navStatus').textContent));
  await click('#navOff');await waitText('navStatus','已关闭');
  await click('#seatBtn');await q('#navMode').selectOption('center');
  await click('#navEnable');await waitText('navStatus','中央驻留');
  await page.keyboard.down('w');
  await waitText('navStatus','已关闭');
  await page.waitForFunction(()=>Number(document.getElementById('speed').textContent)>.1&&
    Math.abs(Number(document.querySelector('#sentryWheels tbody td').textContent))>5);
  await page.keyboard.up('w');await page.keyboard.press('Space');
  await click('#seatBtn');await q('#navMode').selectOption('center');
  await click('#navEnable');await waitText('navStatus','中央驻留');
  await page.keyboard.press('o');await q('#operatorHud').waitFor();
  assert.equal(await q('[data-ref=model]').innerText(),'哨兵');
  await q('[data-ref=ctrl]').filter({hasText:'Odin1'}).waitFor();
  await page.keyboard.press('Space');await waitText('navStatus','已关闭');
  assert.ok(await q('[data-ref=crossHelp]').isHidden());
  for(const ref of ['reticle','vitals','summary','energy']){
    assert.ok(await q('[data-ref='+ref+']').isVisible(),ref);
  }
  assert.equal(await q('[data-ref=hp]').innerText(),'400 / 400');
  assert.equal(await q('[data-ref=ammo]').innerText(),'750 / 750');
  assert.equal(await q('[data-ref=heat]').innerText(),'0 / 260');
  assert.match(await q('[data-ref=round]').innerText(),/^哨兵 7 · 200 金币/);
  assert.match(await q('[data-ref=watts]').innerText(),/^\d+\.\d \/ 100 W$/);
  assert.match(await q('[data-ref=buffer]').innerText(),/^\d+\.\d \/ 60 J$/);
  await page.keyboard.press('Escape');
  await click('#seatBtn');await click('#cars .row:nth-child(2) button:first-child');
  await waitText('seatLabel','红方 02');await click('#seatBtn');
  assert.ok(await q('#navigation').isVisible());
  await page.keyboard.press('Escape');
  assert.ok(inputs.some(msg=>msg.f===1&&msg.frame==='turret'));
  assert.ok(inputs.some(msg=>msg.brake&&msg.frame==='turret'));
  let previous=0;
  for(const {f,l,r,boost,brake,frame,inSeq,...rest} of inputs){
    assert.ok(Number.isSafeInteger(inSeq)&&inSeq>previous);
    previous=inSeq;
    assert.ok([f,l,r].every(Number.isFinite));
    assert.equal(typeof boost,'boolean');
    assert.equal(typeof brake,'boolean');
    assert.ok(['chassis','turret'].includes(frame));
    assert.deepEqual(rest,{type:'input',feed:false,fire:false,yaw:0,pitch:0,yaw_step:0,pitch_step:0,posture:null});
  }
  assert.equal(requests.length,1);
  await click('#field');
  assert.deepEqual(await q('[data-profile]:visible').evaluateAll(nodes=>nodes.map(n=>n.dataset.profile).sort()),
    ['cross','heavy','mixed','sample','sentry']);
  await click('[data-profile=heavy]');await click('#apply');await ready('重装');
  await q('#headButton').waitFor();
  await click('#field');await click('[data-profile=sentry]');
  await waitText('confirmTitle','哨兵');await click('#apply');await ready('哨兵');
  assert.equal(requests.length,2);
  const calibration=async()=>{
    const response=await page.request.get(new URL('/api/camera-profile',url).href);
    const preset=await response.json();
    assert.equal(preset.id,'hikvision');
    assert.ok(!('source' in preset || 'metadata' in preset));
    await click('#sensorsBtn');
    await click('[data-page=vision]');
    await q('#lens').selectOption('hikvision');
    await waitText('visionInfo',preset.width/preset.scale+'×'+preset.height/preset.scale+' · 标记 ID 42');
    await click('#closeLab');
  };
  await calibration();
  await click('#field');await click('[data-profile=cross]');await click('#apply');
  await ready('过洞步兵');
  await calibration();
  await waitText('roundStatus','步兵 3 · 200 金币');
  await page.keyboard.press('j');
  await waitText('roundStatus','步兵 3 · 190 金币');
  await click('#field');await click('[data-choice="power burst"]');
  await q('[data-choice="power burst"][aria-pressed=true]').waitFor();
  // The following host-handoff scenario shares this disposable room.
  await click('[data-profile=sentry]');await click('#apply');await ready('哨兵');
  assert.deepEqual(errors,[]);
});

test('host operates Red 01 from Blue or spectator without changing the manual HUD',t=>{
  const elements={};
  const panel={querySelector:id=>elements[id]??={}};
  globalThis.document={createElement:()=>panel,getElementById:()=>({append(){}})};
  t.after(()=>{delete globalThis.document});
  const messages=[];
  const menu=mountNavigation((type,msg)=>messages.push({type,...msg}),()=>{});
  const navigation={seat:0,enabled:true,mode:'autonomous',hosted:true,bt_branch:'center',state:'driving'};
  const state={field:'ul3',profile:'sentry',navigation};
  for(const seat of [3,-1]){
    assert.equal(menu.update(state,seat,true),'');
    assert.ok(!panel.hidden&&!elements['#navEnable'].disabled);
    assert.match(elements['#navStatus'].textContent,/自主 · 争夺中心/);
    elements['#navMode'].value='patrol';
    elements['#navEnable'].onclick();
    assert.deepEqual(messages.pop(),{type:'navigation',seat:0,enabled:true,mode:'patrol'});
    elements['#navOff'].onclick();
    assert.deepEqual(messages.pop(),{type:'navigation',seat:0,enabled:false});
    menu.update(state,seat,false);
    assert.ok(panel.hidden);
    menu.stop();
    assert.deepEqual(messages,[]);
  }
});

test('Sentry host drives Blue, retakes Red, resets and hands off to the next tab',
  {skip:!process.env.SENTRY_URL},async t=>{
  const url=new URL(process.env.SENTRY_URL);
  assert.equal(url.hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  const args=['--enable-webgl','--no-proxy-server'];
  if(process.env.SENTRY_SOFTWARE)args.push('--enable-unsafe-swiftshader','--use-angle=swiftshader');
  const browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||undefined,args});
  t.after(()=>browser.close());
  const errors=[];
  async function tab(){
    const page=await browser.newPage({viewport:{width:1200,height:760}});
    page.setDefaultTimeout(20000);
    page.on('pageerror',e=>errors.push(e.message));
    page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
    page.on('websocket',socket=>socket.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
    }));
    return page;
  }
  const page=await tab();
  const info=await (await page.request.get(new URL('/api/status',url).href)).json();
  assert.deepEqual([info.field,info.profile,info.clients,info.mode],['ul3','sentry',0,'drive']);
  let state;
  const firstFrames=new Map();
  page.on('websocket',socket=>socket.on('framereceived',({payload})=>{
    const msg=JSON.parse(payload);
    if(msg.type==='state'&&msg.ready){
      state=msg;
      if(!firstFrames.has(msg.roundId))firstFrames.set(msg.roundId,msg);
    }
  }));
  const click=s=>page.locator(s).click();
  const wait=(id,text)=>page.waitForFunction(([id,text])=>
    document.getElementById(id).textContent.includes(text),[id,text]);
  async function seat(n,label){
    await click('#seatBtn');
    await click(n<0?'#spectate':'#cars .row:nth-child('+(n+1)+') button:first-child');
    await wait('seatLabel',label);
  }
  async function enable(mode='autonomous'){
    await click('#seatBtn');
    await page.locator('#navMode').selectOption(mode);
    await click('#navEnable');
    await wait('navStatus',mode==='autonomous'?'自主 ·':'循环巡航');
    assert.equal(state.navigation.mode,mode);
  }
  async function reset(){
    const round=state.roundId;
    await click('#resetBtn');
    await wait('confirmTitle','重置本局');
    await click('#apply');
    await page.locator('#confirm').waitFor({state:'hidden'});
    await wait('navStatus','已关闭');
    await page.waitForFunction(()=>document.getElementById('stop').hidden);
    const first=firstFrames.get(round+1);
    assert.ok(first,'room acknowledged the new round');
    assert.ok(first.t<.2);
    assert.equal(first.navigation.enabled,false);
    assert.equal(first.paused,false);
    assert.equal(first.ended,false);
  }
  await page.goto(url.href);
  await wait('seatLabel','红方 01');
  await enable();
  const before=state.navigation.scans;
  await seat(3,'蓝方 01');
  await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
  await page.keyboard.down('w');
  await page.waitForFunction(()=>Number(document.getElementById('speed').textContent)>.3);
  await page.keyboard.up('w');
  assert.equal(state.navigation.mode,'autonomous');
  assert.ok(state.navigation.scans>before);
  assert.equal(await page.locator('#carMode').innerText(),'驾驶中');
  await enable('patrol');
  await enable();
  await seat(0,'红方 01');
  await page.keyboard.down('w');
  await wait('navStatus','已关闭');
  await page.waitForFunction(()=>Number(document.getElementById('speed').textContent)>.2);
  await page.keyboard.up('w');
  await enable();
  await seat(3,'蓝方 01');
  await reset();
  assert.ok(state.cars[3].driver);
  await enable();
  await click('#pauseBtn');
  await wait('stop','已暂停');
  await reset();
  await click('#field');await click('[data-timing=free]');await click('#apply');
  await wait('phase','自由训练');
  await click('#field');await click('[data-target-mode=spin]');await page.keyboard.press('Escape');
  await enable();
  await seat(-1,'观战');
  assert.equal(state.targetMode,'spin');
  const start=state.t;
  await page.waitForFunction(previous=>document.getElementById('clock').textContent!==previous,
    await page.locator('#clock').innerText());
  assert.ok(state.t>start&&state.navigation.enabled);
  await click('#seatBtn');await click('#navOff');await wait('navStatus','已关闭');
  await enable();
  await reset();
  assert.equal(state.t,0);
  await enable();
  const guest=await tab();
  await guest.goto(url.href);
  await guest.locator('#host').filter({hasText:'成员'}).waitFor();
  assert.ok(await guest.locator('#resetBtn').isEnabled());
  assert.equal(state.navigation.mode,'autonomous');
  await page.close();
  await guest.locator('#host').filter({hasText:'房主'}).waitFor();
  await guest.locator('#resetBtn').click();
  await guest.locator('#apply').click();
  await guest.locator('#notice').filter({hasText:'本局已重置'}).waitFor();
  assert.deepEqual(errors,[]);
});

test('mixed seats share active CAD buffers and release both assets exactly once',async t=>{
  const {arena,state,loads,draw}=await scene(t);
  t.mock.method(globalThis,'fetch',async()=>({
    ok:true,json:async()=>JSON.parse(read('/local-models/cross-turret-assembly.json'))
  }));
  const sentry=arena.sentry;
  const profiles=['sentry','cross','heavy','cross','sample','sentry'];
  await arena.load('ul3','mixed',profiles);
  assert.equal(arena.sentry,sentry);
  assert.equal(loads.filter(n=>n.includes('sentry.glb')).length,1);
  assert.equal(loads.filter(n=>n.includes('cross.glb')).length,1);
  state.profile='mixed';
  state.chassis=null;
  state.chassisByProfile={
    sentry:{...chassis,launcher:{projectile_count:2,projectile_radius:.0085}},
    cross:{...JSON.parse(read('/local-models/cross-model.json')).chassis,
           launcher:{projectile_count:3,projectile_radius:.01}}
  };
  state.cars.forEach((car,i)=>{
    car.profile=profiles[i];
    car.projectiles=[[1,2,3]];
    car.projectile_ids=[i===1?2:0];
    if(car.profile!=='sentry')delete car.drive;
  });
  arena.update(state);draw();
  assert.deepEqual(arena.cars.map(o=>o.profile),profiles);
  assert.equal(arena.shots[0][0].geometry.parameters.radius,.0085);
  assert.equal(arena.shots[1][2].geometry.parameters.radius,.01);
  assert.equal(arena.shots[2],undefined);
  assert.ok(arena.cars[0].currDrive.steer);
  assert.ok(arena.cars[1].currDrive.slides);
  for(const i of [0,1,2]){
    arena.draw(state,i,.016);
    const cost=arena.cars.reduce((n,o)=>n+(o.cost??arena[o.profile][o.level+'Cost']),0);
    assert.ok(cost<=129000);
  }
  const cross=arena.cross;
  const tracked=[sentry,cross].map(asset=>{
    const resources=new Set([asset.shadowMap,...asset.parts.flatMap(p=>[p.full,p.mid,p.lite])]);
    const disposed=new Set();
    for(const resource of resources)resource.addEventListener('dispose',()=>{
      assert.ok(!disposed.has(resource));disposed.add(resource);
    });
    return ()=>[disposed.size,resources.size];
  });
  await arena.load('ul3','mixed',['cross','heavy']);
  assert.equal(arena.sentry,null);
  assert.equal(arena.cross,cross);
  assert.equal(tracked[0]()[0],tracked[0]()[1]);
  assert.equal(tracked[1]()[0],0);
  await arena.load('ul3','sample');
  assert.equal(arena.cross,null);
  assert.equal(tracked[1]()[0],tracked[1]()[1]);
});

test('Heavy CAD shares LOD buffers, interpolates the mechanism and releases each resource once',async t=>{
  const {arena,state,loads}=await scene(t);
  const spec=JSON.parse(read('/local-models/heavy-model.json'));
  const {arm,wheels,armor}=spec;
  state.profile='heavy';
  state.chassis={...spec.chassis,arm,wheels,armor,gimbal:{yaw_pivot:[0,0,.05813981443],pitch_pivot:[-.025,0,.23813981443]}};
  const joints=Object.fromEntries(arm.joints.map(({name},i)=>[name,arm.standby_rad[i]]));
  for(const car of state.cars)car.drive.arm={joints,head_pose_local:arm.stow_m,clamp:0};
  await arena.load('ul3','heavy');
  arena.update(state);
  const draw=()=>arena.draw(state,0,.016);
  draw();
  assert.equal(loads.filter(n=>n.includes('heavy.glb')).length,1);
  const asset=arena.heavy,car=arena.cars[0];
  const costs=['full','mid','lite'].map(level=>asset[level+'Cost']);
  t.diagnostic('Heavy cost full, mid, lite '+costs.join(', '));
  assert.ok(costs[0]>costs[1]&&costs[1]>costs[2]);
  assert.ok(costs[0]+5*costs[2]<=129000);
  assert.equal(car.getObjectByName('Team').material.color.getHexString(),teams[0].slice(1));
  assert.equal(arena.cars[3].getObjectByName('Team').material.color.getHexString(),teams[1].slice(1));
  const drive=state.cars[0].drive;
  const eye=car.wristCamera,gripper=car.getObjectByName('Gripper').parent;
  assert.equal(eye.parent,gripper);
  vec(eye.position,new V(...arm.workspace.wrist_camera.position_m));
  assert.equal(arm.joints.length,8);
  near(spec.chassis.mass_kg,22.82588624541);
  near(spec.groups.DetachHead.mass_kg,1.86243141834);
  const rocker=car.getObjectByName('ArmWrist').parent;
  const coupler=car.getObjectByName('WristCoupler').parent;
  vec(rocker.localToWorld(new V(0,arm.four_bar.rocker_m,0)),
    coupler.localToWorld(new V(arm.four_bar.coupler_m,0,0)));
  const before=eye.getWorldDirection(new V());
  const rotated={...drive,arm:{...drive.arm,joints:{...joints,arm_j6:1.2,arm_j7:-1.2}}};
  car.syncDrive(spec.chassis.hubs,rotated);
  const direction=eye.getWorldDirection(new V());
  assert.ok(direction.distanceTo(before)>.1);
  vec(direction,gripper.localToWorld(new V(...arm.tcp_m)).sub(eye.getWorldPosition(new V())).normalize());
  const draws=[],scissors=[],viewports=[];
  Object.assign(arena.render,{
    domElement:{clientWidth:1200,clientHeight:700},
    render(scene,camera){draws.push(camera)},
    setScissor(){},setScissorTest(on){scissors.push(on)},setViewport(...rect){viewports.push(rect)}
  });
  arena.wristPip=true;draw();
  assert.deepEqual(draws,[arena.camera,eye]);
  assert.deepEqual(scissors,[true,false]);
  assert.deepEqual(viewports.at(-1),[0,0,1200,700]);
  arena.setView(3);draw();
  assert.equal(draws.at(-1),eye);
  assert.ok(car.getObjectByName('JawA').visible&&car.getObjectByName('JawB').visible);
  arena.setView(0);arena.wristPip=false;
  const head=car.getObjectByName('DetachHead').parent;
  vec(head.position,new V(...arm.stow_m));
  const pose={...drive,angle:[1,0,0,0],travel:[.01,0,0,0],arm:{
    joints:{...joints,arm_base_yaw:.1},clamp:1,head_pose_local:arm.dock_m}};
  car.syncDrive(spec.chassis.hubs,pose,.5,drive);
  vec(head.position,new V(...arm.stow_m).lerp(new V(...arm.dock_m),.5));
  near(car.getObjectByName('ArmBase').parent.rotation.z,(.1+joints.arm_base_yaw)/2);
  near(car.getObjectByName('JawB').parent.rotation.x,-arm.finger_angle_rad/2);
  near(car.getObjectByName('Wheel0').parent.position.z,wheels[0].hub_m[2]+.005);
  near(car.getObjectByName('Wheel0').rotation.y,.5);
  // Inverting an interpolated, tilted chassis must leave the bench pose
  // stationary. A latched module instead follows the two gimbal axes.
  car.position.set(-4.1,1.7,.13);
  car.rotation.set(.04,.02,-1.5);
  const stage=[-5.4,3.64,.403];
  pose.arm={...pose.arm,stage_world:stage,stage_quat:[Math.SQRT1_2,0,0,-Math.SQRT1_2]};
  car.syncDrive(spec.chassis.hubs,pose,.3,drive);
  vec(head.getWorldPosition(new V()),new V(...stage));
  vec(new V(1,0,0).applyQuaternion(head.getWorldQuaternion(new T.Quaternion())),new V(0,-1,0));
  pose.arm.head_mounted=true;
  pose.gimbal={joints:{yaw:.4,pitch:.25}};
  car.syncDrive(spec.chassis.hubs,pose,1,drive);
  car.syncLauncher(pose,.016,false);
  const pitch=car.getObjectByName('PitchCradle').parent;
  const yaw=car.getObjectByName('YawCradle').parent;
  near(yaw.rotation.z,.4);
  near(pitch.rotation.y,-.25);
  const pp=new V(...state.chassis.gimbal.pitch_pivot);
  vec(head.position,new V(...arm.dock_m).sub(pp).applyQuaternion(pitch.quaternion)
    .add(pp).applyQuaternion(yaw.quaternion));
  vec(new V(1,0,0).applyQuaternion(head.quaternion),
    new V(1,0,0).applyQuaternion(pitch.quaternion).applyQuaternion(yaw.quaternion));
  // Follow ignores the service angle before latch, then follows yaw without pitch.
  state.paused=true;
  for(const mounted of [false,true]){
    drive.arm.head_mounted=mounted;
    drive.gimbal={joints:{yaw:mounted?Math.PI/2:arm.service_yaw_rad,pitch:.25}};
    arena.update(state);draw();
    const direction=arena.camera.getWorldDirection(new V());
    direction.z=0;
    vec(direction.normalize(),mounted?new V(0,1,0):new V(1,0,0));
  }
  arena.setView(2);draw();
  for(const part of asset.parts)for(const other of arena.cars)
    assert.equal(other.getObjectByName(part.part).geometry,part.lite);
  const resources=new Set([asset.shadowMap,...asset.parts.flatMap(p=>[p.full,p.mid,p.lite])]);
  const disposed=new Set();
  for(const resource of resources)resource.addEventListener('dispose',()=>{
    assert.ok(!disposed.has(resource));disposed.add(resource);
  });
  await arena.load('ul3','sample');
  assert.equal(arena.heavy,null);
  assert.equal(disposed.size,resources.size);
});
