import {sideOf,displayTime,numberText,phase,result,metric,roundStatus} from './match.js';
import {Arena,fields,teams} from './arena.js';
import {updateCross,matchStatus} from './cross.js';
import {mountMatchShop,updateTeamUI} from './team-ui.js';
import {mountLab,startControlLoop} from './lab.js';
import {dockSummary,heavyHint,profileNames,profileName,customProfile,vehicleName,seatProfile,seatChassis,roomKey,roomQuery} from './vehicles.js';
import {mountRooms,roomLink} from './rooms.js';
import {mountNavigation} from './navigation.js';
import {mountOperator} from './operator.js';
import {cameraProfiles} from './camera.js';
import {mountRuneView} from './rune-view.js';
let runeView;
let lab,opHud,operating=false,lastCamera=0,latency=null,rateFPS=0,activePing=null;
const $=id=>document.getElementById(id), all=selector=>document.querySelectorAll(selector);
const timecode=value=>[Math.floor(value/60),Math.floor(value%60)].map(n=>String(n).padStart(2,'0')).join(':');
const key=roomKey();
const query=roomQuery();
const roomId=new URLSearchParams(query).get('room')||'default';
function roomUrl(path){
  const url=new URL(path,location.href);
  for(const [name,value] of new URLSearchParams(query))url.searchParams.set(name,value);
  return url.href;
}
if(key&&new URLSearchParams(location.search).has('key')){
  const clean=new URL(location.href);
  clean.searchParams.delete('key');clean.hash='key='+encodeURIComponent(key);
  history.replaceState(history.state,'',clean);
}
// Pasting a corrected invitation in this tab may only change the fragment.
window.addEventListener('hashchange',()=>{
  if(roomKey()!==key)location.reload();
});
$('download').href='/api/replay'+query;
let newest=null,arena,socket,id,debugToken,admin=false,state,mine=-1,focus=0,loaded=false,autoseat=true,roster='',toastTimer;
let waitingSeat=-1,seatTimer,failed=false,inSeq=0;
let lastState=0,lastPong=0,jitter=0,previousRTT=null,congested=false;
let retry=0,retryTimer,attempt=0;
let mouseYawStep=0,mousePitchStep=0,mouseLeft=false,mouseRight=false,mouseDrag=false;
const clamp=(v,lo,hi)=>Math.max(lo,Math.min(hi,v));
const held=new Set(), motionKeys=['KeyW','KeyS','KeyA','KeyD','KeyQ','KeyE','ShiftLeft','ShiftRight','Space'];
const axes=[...motionKeys,'KeyG',
  'ArrowLeft','ArrowRight','ArrowUp','ArrowDown','KeyZ','KeyX'];
const coarse=matchMedia('(pointer: coarse)');
const label=car=>(car.team?'蓝':'红')+'方 '+String(1+car.i%(state.cars.length/2)).padStart(2,'0');
const online=()=>socket?.readyState===WebSocket.OPEN&&id!=null;
const watching=()=>state?.mode==='replay';
const active=()=>online()&&state?.ready&&loaded&&!state.loading&&!state.paused&&!state.error&&!state.ended&&!watching()&&mine!==-1&&waitingSeat===-1&&!document.hidden;
function send(type,props={}){
  if(!online())return false;
  // Avoid queuing a seat switch behind stale input. Keep room for release.
  if(socket.bufferedAmount>=32768&&['input','ping','seat','vr_arm','heavy_arm_manual'].includes(type))return false;
  if(type==='input')props={...props,inSeq:++inSeq};
  try{socket.send(JSON.stringify({type,...props}));return true}
  catch{return false}
}
const set=(key,text)=>{if($(key).textContent!==String(text))$(key).textContent=text};
const blocked=()=>!!document.querySelector('dialog[open],.menu:not([hidden])');
function banner(title,detail=''){
  $('banner').hidden=!title;set('loading',title||'');set('detail',detail);
}
function toast(text){
  set('notice',text);$('notice').classList.add('on');clearTimeout(toastTimer);
  toastTimer=setTimeout(()=>$('notice').classList.remove('on'),2800);
}
const operatorArmed=()=>seatProfile(state,mine)==='cross'||!!seatChassis(state,mine)?.launcher;
// A tap lasts through spin-up for one round. Release the request on
// first debit, loss of control, interlock, reset or timeout.
let shotRequest=null;
// J can be acknowledged between render frames. Check the latest same-round
// ledger for both the mouse-down edge and the spin-up request.
function triggerSeat(){
  return (newest?.roundId===state?.roundId&&newest?.cars?newest:state)?.cars?.[mine];
}
function triggerHeavy(){
  const car=triggerSeat();
  if(!car?.drive?.arm||!active())return;
  const hint=heavyHint(car);
  if(hint){toast(hint);return}
  if(car.referee?.ammo>0&&!car.referee.locked){
    shotRequest={seat:mine,round:state.roundId,ammo:car.referee.ammo,until:performance.now()+1100};
  }
}
function control(force=false){
  if(!active()&&!force)return;
  const k=code=>Number(held.has(code));
  const motion={f:k('KeyW')-k('KeyS'),l:k('KeyA')-k('KeyD'),r:k('KeyQ')-k('KeyE'),
    boost:held.has('ShiftLeft')||held.has('ShiftRight'),brake:held.has('Space')};
  const armed=operatorArmed();
  if(!armed){send('input',lab?.control(motion,force)??motion);return}
  const yaw=k('ArrowLeft')-k('ArrowRight');
  const pitch=k('ArrowUp')-k('ArrowDown');
  const yaw_step=mouseYawStep,pitch_step=mousePitchStep;
  const own=triggerSeat();
  if(shotRequest&&(shotRequest.seat!==mine||shotRequest.round!==state.roundId||
      !own?.drive?.arm?.head_mounted||own.referee.locked||own.referee.dead||
      own.referee.ammo!==shotRequest.ammo||performance.now()>shotRequest.until))shotRequest=null;
  const fireKey=k('KeyF')>0||!!shotRequest;
  const inputs={...motion,
    feed:k('KeyG')>0||fireKey||mouseLeft,fire:fireKey||mouseLeft||mouseRight,
    // Turret: yaw positive turns counter-clockwise, pitch positive raises the muzzle.
    // Z and X are the posture keys of the firmware (C and V are taken by the room).
    yaw,pitch,yaw_step,pitch_step,
    frame:'turret',
    posture:seatProfile(state,mine)==='cross'?(held.has('KeyZ')?'retract':held.has('KeyX')?'extend':null):null};
  if(send('input',lab?.control(inputs,force)??inputs)){mouseYawStep=0;mousePitchStep=0}
}
function keyPaint(){
  for(const k of all('[data-code]'))k.classList.toggle('pressed',held.has(k.dataset.code)||k.dataset.code==='ShiftLeft'&&held.has('ShiftRight'));
}
function releasePointer(){
  mouseYawStep=mousePitchStep=0;mouseLeft=mouseRight=mouseDrag=false;
  if(document.pointerLockElement)document.exitPointerLock?.();
}
function release(keepModule=false){
  shotRequest=null;
  stopJog();
  if(keepModule!==true)lab?.release();
  releasePointer();
  held.clear();keyPaint();if(mine>=0)control(true);
}
function press(code,down){
  if(down&&(active()||waitingSeat>=0))held.add(code);else held.delete(code);
  keyPaint();control();
}
const navigation=mountNavigation(send,()=>menus());
startControlLoop(control);
function loseFocus(){
  if(mine===0&&!state?.navigation?.hosted&&!(admin&&seatProfile(state,0)==='sentry'))navigation.stop();
  release();
}
window.addEventListener('blur',loseFocus);
document.addEventListener('visibilitychange',()=>{if(document.hidden)loseFocus()});
window.addEventListener('pagehide',()=>{attempt++;clearTimeout(retryTimer);clearSeat();release();if(socket){socket.onclose=null;socket.close()}});
window.addEventListener('pageshow',e=>{if(e.persisted){disconnect();connect()}});
function menus(id){
  for(const [m,b] of [['fieldList','field'],['seats','seatBtn']]){
    const expand=m===id&&$(m).hidden;
    $(m).hidden=!expand;$(b).setAttribute('aria-expanded',expand);
    if(expand){
      release();
      $(m).style.left=Math.max(5,Math.min(innerWidth-$(m).offsetWidth-6,$(b).getBoundingClientRect().left))+'px';
    }
  }
}
$('field').onclick=()=>menus('fieldList');
$('seatBtn').onclick=()=>menus('seats');
document.addEventListener('pointerdown',e=>{if(!e.target.closest('.menu,#field,#seatBtn'))menus()});
function confirmAction(title,description,fn){
  menus();release();set('confirmTitle',title);set('confirmText',description);
  $('apply').onclick=()=>{
    if(fn()===false){set('confirmText','请求未发送，请检查连接后重试。');return}
    $('confirm').close();
  };
  $('confirm').showModal();
}
all('[data-close]').forEach(el=>el.onclick=()=>el.closest('dialog').close());
for(const el of all('[data-field]'))el.onclick=()=>{
  const field=el.dataset.field;if(state?.field===field&&!failed)return menus();
  confirmAction('切换到 '+fields[field][2]+'？','全场将重新开始。当前驾驶席会释放，其他选手需重新选车。',()=>send('field',{field}));
};
for(const el of all('[data-profile]'))el.onclick=()=>{
  const profile=el.dataset.profile;
  if(state?.profile===profile&&(profile!=='mixed'||isPreset(state)))return menus();
  confirmAction('切换到'+profileNames[profile]+'？','本局将重新开始。当前驾驶席会释放，其他选手需重新选车。',()=>send('profile',{profile}));
};
const installed=s=>['sentry','cross','heavy','sample'].filter(p=>s.profiles?.includes(p));
function isPreset(s){
  const cycle=installed(s).slice(0,3),seats=s.seatProfiles;
  return seats?.every((p,i)=>p===cycle[(i%(seats.length/2))%cycle.length]);
}
let lineupKey;
function mirrorSlots(){
  const labels=[...$('slots').children],half=labels.length/2;
  labels.forEach((label,i)=>{
    const blue=i>=half,mirror=$('mirror').checked;
    label.hidden=mirror&&blue;
    label.dataset.team=mirror?'':Number(blue);
    label.firstChild.textContent=(mirror?'车位 ':blue?'蓝方 ':'红方 ')+String(i%half+1).padStart(2,'0');
  });
}
$('mirror').onchange=mirrorSlots;
function updateLineup(s,canManage){
  const seats=s.seatProfiles??[],half=seats.length/2,choices=installed(s).concat(s.profiles?.filter(customProfile)??[]);
  $('lineup').hidden=!s.ready||!s.profiles?.includes('mixed')||!half;
  $('lineup').disabled=!canManage;
  const key=[s.field,choices,seats,s.profile,s.roundId].join('|');
  if($('lineup').hidden||key===lineupKey)return;
  lineupKey=key;
  $('mirror').checked=seats.slice(0,half).every((p,i)=>p===seats[i+half]);
  $('slots').replaceChildren(...seats.map((p,i)=>{
    const label=document.createElement('label'),select=document.createElement('select');
    select.dataset.seat=i;
    for(const value of choices)select.add(new Option(profileName(s,value),value));
    select.value=p;
    label.append(document.createTextNode(' '),select);
    return label;
  }));
  mirrorSlots();
}
$('applyLineup').onclick=()=>{
  const seats=[...all('#slots select')].map(el=>el.value);
  const lineup=$('mirror').checked?{teamProfiles:seats.slice(0,seats.length/2)}:{seatProfiles:seats};
  if(send('lineup',lineup))menus();
};
function clearSeat(){
  clearTimeout(seatTimer);waitingSeat=-1;
}
function requestSeat(i){
  if(i===mine||waitingSeat!==-1)return;
  if(!send('seat',{i})){
    if(mine>=0)focus=mine;
    toast('选席请求未发送，请稍后重试');return;
  }
  waitingSeat=i;
  seatTimer=setTimeout(()=>{
    clearSeat();
    // Only the published roster can grant a seat. Discard keys held while waiting.
    release();if(mine>=0)focus=mine;
    toast('选席未确认，请查看席位后重试');
  },2000);
}
function leave(i){
  release();autoseat=false;focus=i;clearSeat();
  if(!send('seat',{i:-1}))toast('离席请求未发送，请稍后重试');
  menus();arena.resetEye();
}
$('spectate').onclick=()=>leave(focus);
function seats(s){
  const signature=s.cars.map(c=>c.i+'-'+c.driver+'-'+c.profile).join(',')+':'+mine+':'+s.mode+':'+focus+':'+s.field+':'+!!s.navigation?.enabled;
  if(signature===roster)return;roster=signature;
  $('cars').replaceChildren();
  for(const c of s.cars){
    const row=document.createElement('div');row.className='row'+(focus===c.i?' active':'');row.style.setProperty('--team',teams[c.team]);
    const btn=document.createElement('button');btn.textContent=label(c)+' · '+profileName(s,seatProfile(s,c.i));
    const status=document.createElement('small');
    const nav=s.navigation?.enabled&&c.i===s.navigation.seat;
    status.textContent=watching()?'回放':nav?(c.driver?'导航中':'导航中 · 可接管'):c.i===mine?'驾驶中':c.driver?'已占用':'空闲';
    btn.append(status);btn.disabled=!!c.driver&&mine!==c.i&&!watching();
    btn.onclick=()=>{
      release();menus();arena.resetEye();focus=c.i;
      if(!watching()){autoseat=false;requestSeat(c.i)}
    };
    const watch=document.createElement('button');watch.innerHTML='<svg><use href="#eye"/></svg>';watch.title='观战 '+label(c);
    watch.onclick=()=>{if(watching()){focus=c.i;menus();arena.resetEye()}else leave(c.i)};
    row.append(btn,watch);$('cars').append(row);
  }
  $('spectate').hidden=watching()||mine<0;
  set('seatNote',watching()?'选择一台车切换录像视角。':'点击空闲席位驾驶。点击眼睛图标离席并观战指定车辆。');
}
const hasWrist=()=>!!state?.cars[focus]?.drive?.arm?.stow_tip;
function wristControls(){
  const enabled=hasWrist();
  $('wristView').hidden=!enabled;
  $('wristPip').hidden=!enabled||arena.view!==0;
  $('wristPip').setAttribute('aria-pressed',String(!!arena.wristPip));
  $('wristInset').hidden=$('wristPip').hidden||!arena.wristPip;
}
$('wristPip').onclick=()=>{arena.wristPip=!arena.wristPip;wristControls()};
function camera(n){
  if(n===3&&!hasWrist())n=0;
  runeView?.close(false);arena.setView(n);
  all('[data-camera]').forEach(el=>el.classList.toggle('selected',+el.dataset.camera===n));
  wristControls();
}
all('[data-camera]').forEach(el=>el.onclick=()=>camera(+el.dataset.camera));
function cockpit(on){
  if(on===operating||on&&(!loaded||!state?.ready||state.loading||!online()))return;
  menus();releasePointer();
  if(on){
    runeView.close();
    lastCamera=arena.view;
    if(!$('instruments').hidden)$('closeLab').click();
    if(mine>=0&&!watching())focus=mine;
  }
  operating=on;
  document.body.classList.remove('teamLayer');
  document.body.classList.toggle('operating',on);
  camera(on?1:lastCamera);arena.setOperator(on?cameraProfiles[0]:null);
  opHud.show(on);
  if(mine>=0&&active())control();
  if(state?.cars?.length)hud(state);
}
$('operatorBtn').onclick=()=>cockpit(true);
$('relief').onclick=()=>confirmAction(state.relief?'关闭地垫浮雕接触？':'启用地垫浮雕接触？',
  '仅适用于 UL 3V3。重新构建地垫碰撞会重启本局并清除席位和本席车辆。',()=>send('relief',{value:!state.relief}));
$('sourceMesh').onclick=async()=>{
  if(!loaded||state.field!=='uc')return;
  menus();release();loaded=false;
  arena.sourceMesh=!arena.sourceMesh;
  const detail=arena.sourceMesh;
  banner(detail?'加载 UC 原始网格':'恢复自适应显示',detail?'约 63 MiB，仅切换本机画面':'物理场地保持不变');
  try{
    if(!await arena.load('uc',state?.profile,state?.seatProfiles,!!state?.chassisByProfile?.heavy))return;
  }catch{
    if(!detail||state?.field!=='uc'){banner('显示模型读取失败','可刷新网页后重试');return}
    arena.sourceMesh=false;toast('原始网格加载失败，已切回自适应显示');
    try{if(!await arena.load('uc',state?.profile,state?.seatProfiles,!!state?.chassisByProfile?.heavy))return}catch{banner('显示模型读取失败','可刷新网页后重试');return}
  }
  if(!online()||state?.loading||state?.field!=='uc')return;
  arena.update(state);loaded=true;banner('');
};
for(const button of all('[data-timing]'))button.onclick=()=>{
  const timing=button.dataset.timing;
  if(state.free===(timing==='free')){menus();return}
  confirmAction(timing==='free'?'进入自由训练？':'切换正赛计时？',
    '本局计时和控区进度将重置。保留驾驶席及本席底盘，车辆回到出发位。',()=>send('timing',{timing}));
};
$('practiceBall').onclick=()=>confirmAction(state.ball?'移除荧光运动球？':'添加荧光运动球？',
  '保留驾驶席和底盘，重新开始自由训练。荧光运动球在红方 01 前方自然落地，可用车推动。在传感器的控区页查看接触记录。',
  ()=>send('practiceBall',{value:!state.ball}));
for(const button of all('[data-target-mode]'))button.onclick=()=>{
  if(button.dataset.targetMode!==state?.targetMode)send('targetMode',{value:button.dataset.targetMode});
};
for(const button of all('[data-heat-mode]'))button.onclick=()=>{
  if(button.dataset.heatMode!==state?.heatMode)send('heatMode',{value:button.dataset.heatMode});
};
$('revive').onclick=()=>{send('revive');menus()};
$('resetBtn').onclick=()=>confirmAction('重置本局？','保留驾驶席，关闭导航。车辆将回到出发位，控区状态和计时将重置。',()=>send('reset'));
$('pauseBtn').onclick=$('resume').onclick=()=>{release();send('pause',{value:!state.paused})};
$('record').onclick=()=>send('record',{value:state.mode!=='record'});
$('replay').onclick=$('exit').onclick=()=>{release();send('replay',{value:!watching()})};
$('seek').oninput=e=>send('seek',{t:+e.target.value});
$('seek').onchange=e=>e.target.blur();
$('helpBtn').onclick=()=>{menus();release();$('guide').showModal()};
$('fullscreen').onclick=async()=>{
  try{if(document.fullscreenElement)await document.exitFullscreen();else await document.documentElement.requestFullscreen()}
  catch{toast('浏览器暂不支持全屏')}
};
$('exchange').onclick=()=>send('exchange',{seat:mine,lots:1});
const updateShop=mountMatchShop(type=>{
  if(!active()||blocked()||$('matchShop').hidden||$(type).disabled)return;
  send(type,{seat:mine});
});
for(const button of all('[data-choice]'))button.onclick=()=>{
  const [chassis,launcher]=button.dataset.choice.split(' ');
  send('performance',{seat:mine,chassis,launcher});
};
// A virtual RFU hand shares the VR clutch, watchdog, IK and latch path.
let jog=null,showArm=false,pendingJog=false;
const jogKeys=['ArrowUp','ArrowDown','ArrowLeft','ArrowRight','PageUp','PageDown','BracketRight','BracketLeft','Comma','Period'];
function stopJog(){
  pendingJog=false;
  if(jog)send('vr_arm',{enabled:false});
  jog=null;
}
function jogPacket(){
  const [x,y,z]=jog.delta;
  const [p,a]=jog.angles,c=Math.cos(a),s=Math.sin(a),u=Math.cos(p),v=Math.sin(p);
  const rotation=jog.centre?undefined:[[c,-s*u,s*v],[s,c*u,-c*v],[0,v,u]];
  send('vr_arm',{position:[-y,x,z],rotation,clutch:true,gripper:jog.closed,tracking_valid:true});
}
function startJog(arm){
  pendingJog=false;
  showArm=true;
  jog={keys:new Set(),angles:[0,0],delta:[0,0,0],origin:arm.reference_m??arm.ee_m,closed:arm.gripper_closed};
  send('vr_arm',{clutch:false});jogPacket();
}
function armKey(e){
  if(!active()||blocked()||operating||focus!==mine)return false;
  const arm=state.cars[mine]?.drive?.arm;
  if(!arm||state.cars[mine].referee?.dead)return false;
  if(e.code==='KeyI'){
    if(!e.repeat)showArm=!showArm;
    return true;
  }
  if(e.code==='KeyL'){
    if(e.repeat)return true;
    if(jog||pendingJog)stopJog();
    else if(arm.manual){
      armCommand('exit');pendingJog=true;toast('机械臂归位后进入点动');
    }else startJog(arm);
    return true;
  }
  if(!jog)return false;
  if(jogKeys.includes(e.code))jog.keys.add(e.code);
  else if(e.code==='Enter'){
    if(!e.repeat){jog.closed=!jog.closed;jogPacket()}
  }else if(e.code==='Digit0'){
    if(arm.holding_head){toast('请先放稳模块并松爪');return true}
    const park=(state.chassisByProfile?.heavy??state.chassis).arm.park_grip_m;
    jog.closed=false;jog.centre=true;jog.angles.fill(0);
    jog.delta=park.map((v,i)=>v-jog.origin[i]);
  }else if(e.code==='Digit1'||e.code==='Digit2'){
    if(!arm.at_stage){toast('请先开到己方装配区取放位置');return true}
    const tip=e.code==='Digit1'?(arm.stow_reference??arm.stow_tip):arm.dock_tip;
    jog.delta=tip.map((v,i)=>v-jog.origin[i]);
  }else return false;
  return true;
}
setInterval(()=>{
  if(!jog)return;
  if(!active()||blocked()||operating||focus!==mine||!state.cars[mine]?.drive?.arm||state.cars[mine].referee?.dead){
    stopJog();return;
  }
  for(const key of jog.keys){
    const i=jogKeys.indexOf(key);
    if(i<6)jog.delta[i>>1]+=i%2?-.004:.004;
    else{
      if(jog.centre){jog.centre=false;jogPacket()}
      const axis=(i-6)>>1,limit=axis ? .28 : .15;
      jog.angles[axis]=Math.max(-limit,Math.min(limit,jog.angles[axis]+(i%2?-.025:.025)));
    }
  }
  jogPacket();
},40);
window.addEventListener('keyup',e=>jog?.keys.delete(e.code));

window.addEventListener('keydown',e=>{
  if(e.code==='Space'&&state?.navigation?.enabled&&mine===state.navigation.seat&&document.querySelector('.menu:not([hidden])')){
    e.preventDefault();navigation.stop();return;
  }
  if(e.code==='Escape'){if(operating)cockpit(false);menus();return}
  if(e.ctrlKey||e.metaKey||e.altKey||document.querySelector('dialog[open]'))return;
  if(e.target.closest?.('#armAxes')&&/^Key/.test(e.code))e.target.blur();
  else if(e.target.closest?.('input,select,textarea'))return;
  if(armKey(e)){e.preventDefault();return}
  const armed=operatorArmed();
  if((armed?axes:motionKeys).includes(e.code)&&
     (!['KeyZ','KeyX'].includes(e.code)||seatProfile(state,mine)==='cross')&&!blocked()){
    e.preventDefault();if(!e.repeat)press(e.code,true);return;
  }
  // Driving an armed profile takes F for the launcher in every view; otherwise F stays fullscreen.
  if(e.code==='KeyF'&&!blocked()&&armed&&(operating||(mine>=0&&!watching()))){
    e.preventDefault();if(!e.repeat){triggerHeavy();press(e.code,true)}return;
  }
  if(e.repeat)return;
  if(e.code==='KeyH'&&!blocked()&&active()&&state.cars[mine]?.drive?.arm&&!state.cars[mine].referee?.dead){
    e.preventDefault();stopJog();send('heavy_head',{action:'toggle'});return;
  }
  if((e.code==='KeyT'||e.code==='KeyH')&&!blocked()&&active()&&!$('matchShop').hidden){
    e.preventDefault();$(e.code==='KeyT'?'buyAmmo':'buyRevive').click();return;
  }
  if(e.code==='KeyJ'&&!blocked()&&active()&&state.cars[mine]?.drive?.arm&&state.field==='ul3'&&!state.free){
    e.preventDefault();
    if(state.cars[mine].referee?.can_exchange)send('exchange',{seat:mine,lots:1});
    else toast('请在己方补给区兑换，每发需 10 金币');
    return;
  }
  if(operating&&!blocked()&&opHud.key(e.code)){e.preventDefault();return}
  if(e.code==='KeyJ'&&!blocked()&&active()&&state.cars[mine]?.referee?.can_exchange){
    e.preventDefault();$('exchange').click();return;
  }
  if(e.code==='KeyB'&&!operating&&!blocked()&&loaded)runeView.toggle();
  if(e.code==='KeyU'&&!blocked()&&loaded&&runeView.toggleVision()){e.preventDefault();return}
  if(e.code==='KeyO'&&!blocked()){e.preventDefault();cockpit(!operating);return}
  if(operating&&['KeyC','KeyV','Slash'].includes(e.code))return;
  switch(e.code){
    case 'KeyV':camera((arena.view+1)%(hasWrist()?4:3));break;
    case 'KeyC':$('seatBtn').click();break;
    case 'KeyF':$('fullscreen').click();break;
    case 'KeyP':(e.shiftKey&&!$('wristPip').hidden?$('wristPip'):$('pauseBtn')).click();break;
    case 'KeyR':$('record').click();break;
    case 'Slash':$('helpBtn').click();break;
  }
});
window.addEventListener('keyup',e=>{if(held.has(e.code))press(e.code,false)});
const trackEl=$('track');
function lockRefused(){
  if(operating&&document.pointerLockElement!==trackEl)toast('鼠标未锁定，可按住左键拖动或使用方向键');
}
document.addEventListener('pointerlockerror',lockRefused);
trackEl.addEventListener('mousedown',e=>{
  if(!operating||!operatorArmed()||!active()||blocked())return;
  if(e.button===0&&state.cars[mine]?.drive?.arm){
    triggerHeavy();mouseLeft=true;control();
  }
  if(document.pointerLockElement!==trackEl){
    try{
      if(trackEl.requestPointerLock)trackEl.requestPointerLock()?.catch(lockRefused);
      else lockRefused();
    }catch{lockRefused()}
    if(e.button===0)mouseDrag=true;
    return;
  }
  if(e.button===0){mouseLeft=true;control()}
  else if(e.button===2){mouseRight=true;control()}
});
window.addEventListener('mouseup',e=>{
  if(e.button===0){mouseDrag=false;if(mouseLeft){mouseLeft=false;control()}}
  else if(e.button===2&&mouseRight){mouseRight=false;control()}
});
window.addEventListener('mousemove',e=>{
  if(!operating||!operatorArmed()||!active())return;
  if(document.pointerLockElement!==trackEl&&!mouseDrag)return;
  mouseYawStep=clamp(mouseYawStep-e.movementX*.0028,-.5,.5);
  mousePitchStep=clamp(mousePitchStep-e.movementY*.0028,-.5,.5);
});
trackEl.addEventListener('contextmenu',e=>{if(operating&&operatorArmed())e.preventDefault()});
document.addEventListener('pointerlockchange',()=>{
  if(document.pointerLockElement!==trackEl){
    const hadInput=mouseLeft||mouseRight||mouseYawStep!==0||mousePitchStep!==0;
    mouseLeft=false;mouseRight=false;mouseDrag=false;mouseYawStep=0;mousePitchStep=0;
    if(hadInput)control();
  }
});
for(const b of all('#touch button')){
  b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);press(b.dataset.code,true)};
  b.onlostpointercapture=()=>press(b.dataset.code,false);
  b.oncontextmenu=e=>e.preventDefault();
}
function map(s){
  const canvas=$('mini'),ctx=canvas.getContext('2d'),[w,h]=fields[s.field];
  const k=Math.min(450/w,270/h);
  ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,480,300);
  ctx.translate(240,150);ctx.scale(k,-k);
  ctx.fillStyle='#314254';ctx.strokeStyle='#8497a8';ctx.lineWidth=2/k;
  ctx.fillRect(-w/2,-h/2,w,h);ctx.strokeRect(-w/2,-h/2,w,h);
  ctx.fillStyle='#607285';
  if(s.field==='ul3'){
    for(const a of [-1,1])ctx.fillRect(-3.5*a,-a,2*a,4.06*a);
  }else if(s.field==='ul1'){
    for(const a of [-1,1]){ctx.save();ctx.translate(-.89*a,.06*a);ctx.rotate(Math.PI/4);ctx.fillRect(-.51,-.10,1.02,.2);ctx.restore()}
  }
  ctx.strokeStyle='#8096a765';ctx.setLineDash([6/k,6/k]);ctx.beginPath();ctx.moveTo(0,-h/2);ctx.lineTo(0,h/2);ctx.stroke();ctx.setLineDash([]);
  for(const {x,y,w,h,owner} of s.zones){
    const color=teams[sideOf(owner)]||'#a9d9df';ctx.fillStyle=color+'44';ctx.strokeStyle=color;
    ctx.beginPath();ctx.rect(x-w/2,y-h/2,w,h);ctx.fill();ctx.stroke();
  }
  if(s.ball){
    ctx.fillStyle='#c5ff21';ctx.beginPath();
    ctx.arc(s.ball.p[0],s.ball.p[1],Math.max(s.ball.r,4/k),0,2*Math.PI);ctx.fill();
  }
  for(const car of s.cars){
    const [w,x,y,z]=car.q, angle=Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
    ctx.save();ctx.translate(car.p[0],car.p[1]);ctx.rotate(angle);ctx.scale(1/k,1/k);
    ctx.beginPath();ctx.moveTo(15,0);ctx.lineTo(-9,10);ctx.lineTo(-5,0);ctx.lineTo(-9,-10);ctx.closePath();
    ctx.fillStyle=teams[car.team];ctx.fill();ctx.strokeStyle=car.i===focus?'#fff':'#112132';ctx.lineWidth=car.i===focus?3:1;ctx.stroke();ctx.restore();
  }
}
function icon(id,href,text){
  const el=$(id),u=el.querySelector('use');if(u.getAttribute('href')!=='#'+href)u.setAttribute('href','#'+href);
  if(text&&el.querySelector('span').textContent!==text)el.querySelector('span').textContent=text;
}
const armLabels={CARRYING:'夹持中',STOWED:'未装头',PICKING:'抓取中',LIFTING:'举升对位中',DOCKING:'举升对位中',
  MOUNTED:'已锁紧装头',DETACHING:'拆卸归位中'};
$('headButton').onclick=()=>{stopJog();send('heavy_head',{action:'toggle'})};
const manualLabels={joint:'关节调节',demo:'巡检中',standby:'待机位',exported:'CAD 导出位',
  pick:'抓取预览',dock:'对接预览',exit:'归位中'};
const axisNames=['J0 底座回转','J1 肩俯仰','J2 肘俯仰','J3 大臂滚转','J4 肘摆','J5 前臂滚转','J6 四连杆','J7 腕俯仰','夹爪闭合'];
const degrees=v=>Number.isFinite(v)?(v*180/Math.PI).toFixed(1)+'°':'—';
const xyz=(v,k)=>v?.map(n=>(n*k).toFixed(1)).join(' / ')+' mm';
function armCommand(action,props={}){
  if(!active()||focus!==mine||!state.cars[mine]?.drive?.arm||state.cars[mine].referee?.dead)return;
  stopJog();
  if(!send('heavy_arm_manual',{seat:mine,action,...props}))toast('连接繁忙，请重试');
}
const armSliders=axisNames.map((name,axis)=>{
  const row=document.createElement('label'),slider=document.createElement('input'),out=document.createElement('output');
  slider.type='range';slider.step='any';slider.setAttribute('aria-label',name);
  slider.id='armAxis'+axis;out.htmlFor.add(slider.id);
  row.append(name,slider,out);$('armAxes').append(row);
  let last=-Infinity;
  const submit=()=>armCommand('joint',{axis,value:slider.valueAsNumber/(axis===8?100:1)});
  slider.oninput=()=>{
    const now=performance.now();
    if(now-last>=32){last=now;submit()}
  };
  slider.onchange=submit;
  slider.onpointerup=()=>slider.blur();
  return {slider,out};
});
function expandArm(on){
  $('armPanel').hidden=!on;
  $('armToggle').setAttribute('aria-expanded',String(on));
  if(on){
    if(!$('sentryPanel').hidden)$('sentryToggle').click();
    updateArmPanel(state.cars[focus]);
  }
}
$('armToggle').onclick=()=>expandArm($('armPanel').hidden);
$('armClose').onclick=()=>expandArm(false);
$('armHead').onclick=()=>$('headButton').click();
$('armWire').onclick=()=>{showArm=!showArm};
$('armWrist').onclick=()=>camera(arena.view===3?0:3);
$('armPip').onclick=()=>{
  if(arena.view!==0){camera(0);arena.wristPip=true;wristControls()}
  else $('wristPip').click();
};
for(const b of all('[data-arm]'))b.onclick=()=>armCommand(b.dataset.arm);
function updateArmPanel(car){
  const arm=car?.drive?.arm;
  if(!arm||focus!==mine||watching()||!$('sentryPanel').hidden){
    if(!$('armPanel').hidden)expandArm(false);
    return;
  }
  if($('armPanel').hidden)return;
  const joints=seatChassis(state,focus).arm.joints;
  const reason=!active()||car.referee?.dead?'驾驶席不可用':
    arm.holding_head?'夹持中，请先按 H 完成装拆':
    arm.manual_mode==='exit'?'正在归位，请稍候':
    !['STOWED','MOUNTED'].includes(arm.state)?'自动装拆中，请等待完成':
    arm.head_mounted?'模块已锁紧，请先按 H 拆头后调试':
    arm.vr?.clutch?'请先松开 VR 离合器或按 L 结束点动':'';
  set('armMode',manualLabels[arm.manual_mode]??(arm.vr?.clutch?'点动':armLabels[arm.state]));
  set('armStatus',[armLabels[arm.state],arm.head_mounted?'已锁紧':'未锁紧',arm.holding_head?'夹持中':'空爪',
    arm.at_stage?'在装配区':'离开装配区'].join(' · '));
  set('armTCP',xyz(arm.ee_m,1000));
  set('armError',xyz(arm.grip_error_mm,1));
  set('armLinkage','连杆 '+degrees(arm.coupler_rad)+' / 摇杆 '+degrees(arm.rocker_rad));
  set('armLoad',dockSummary(car.drive.dock_load));
  set('armHint',reason||arm.hint||(arm.manual?'手动驻车 · 预览不取件，归位后可驾驶':'拖动即驻车调试 · 夹爪 0% 张开，100% 闭合'));
  armSliders.forEach(({slider,out},i)=>{
    const j=joints[i],v=j?arm.joints[j.name]:arm.clamp;
    if(slider.min===''){
      slider.min=j?.range_rad[0]??0;
      slider.max=j?.range_rad[1]??100;
    }
    slider.disabled=!!reason;
    if(!slider.matches(':active')&&document.activeElement!==slider)slider.value=j?v:v*100;
    out.value=j?degrees(v):Math.round(v*100)+'%';
    slider.setAttribute('aria-valuetext',out.value);
  });
  for(const b of all('[data-arm]')){
    b.disabled=!!reason||(b.dataset.arm==='exit'&&!arm.manual);
    b.setAttribute('aria-pressed',String(b.dataset.arm===arm.manual_mode));
  }
  $('armHead').disabled=$('headButton').disabled;
  $('armWire').setAttribute('aria-pressed',String(showArm));
  $('armWrist').setAttribute('aria-pressed',String(arena.view===3));
  $('armPip').setAttribute('aria-pressed',String(arena.view===0&&arena.wristPip));
}
function hud(s){
  const car=s.cars[focus]||s.cars[0], replay=watching(),rec=s.mode==='record',end=s.ended;
  const navLabel=navigation.update(s,mine,admin);
  $('navHint').hidden=seatProfile(s,0)!=='sentry'||$('navigation').hidden;
  const own=s.cars[mine]?.referee;
  const arm=car.drive?.arm;
  if(arena.view===3&&!hasWrist())camera(0);
  else wristControls();
  $('headControl').hidden=!arm;
  if(arm){
    $('armToggle').hidden=focus!==mine||replay;
    set('headState',manualLabels[arm.manual_mode]??armLabels[arm.state]);
    $('headButton').disabled=focus!==mine||!active()||own?.dead||!['STOWED','MOUNTED','CARRYING'].includes(arm.state);
  }
  if(pendingJog&&active()&&focus===mine&&arm&&!own?.dead&&!arm.manual)startJog(arm);
  updateArmPanel(car);
  updateShop(!replay&&!s.free&&s.field==='ul3'?own:null,active());
  $('track').classList.toggle('videoBlocked',!!(arena.view===1&&car.referee?.video_blocked));
  $('roundOptions').hidden=replay||own?.coins==null||own.role==='sentry';
  if(!$('roundOptions').hidden){
    $('exchange').disabled=!own.can_exchange||s.paused||end;
    set('exchangeLabel','J · 10 金币 / '+(own.role==='heavy'?1:10)+' 发');
    $('performance').hidden=own.role!=='infantry';
    const choice=s.nextPerformance?.[mine]?.join(' ')??'hp cooling';
    for(const button of all('[data-choice]'))button.setAttribute('aria-pressed',String(choice===button.dataset.choice));
  }
  $('roundStatus').hidden=!car.referee?.role;
  if(car.referee?.role)set('roundStatus',[roundStatus(car.referee),matchStatus(car.referee)].filter(Boolean).join(' · '));
  if(operating){
    opHud.update(s,car,{mine,held,online:online(),fps:rateFPS,navLabel,
      controller:lab?.controller?.()||'标准驾驶'});
    updateTeamUI(s,car,arena.view,mine);
    return;
  }
  for(const [i,key] of ['red','blue'].entries()){
    const value=numberText(s,i);set(key,value);
    $(key).classList.toggle('long',String(value).length>4);
  }
  set('clock',timecode(displayTime(s)));set('phase',phase(s));
  set('scoreMetric',metric(s));
  set('host',admin?'房主':'成员');set('rate',Math.round(s.hz)+' Hz');
  set('count',s.cars.filter(c=>c.driver).length+' / '+s.cars.length+' 席');
  updateCross(s,car);
  const name=vehicleName(s,car.i);
  set('vehicleName',name);
  const badge=$('flashBadge'),flash=s.flash?.[car.i];
  badge.hidden=replay||!(flash?.revision||flash?.controller||flash?.cad);
  if(!badge.hidden){
    const status=mine===car.i&&flash.controller?lab.flashState():'';
    const prefix={ready:'已启用',loading:'加载中',failed:'制动',local:'本机覆盖'}[status];
    const text=[prefix,'r'+flash.revision,flash.name].filter(Boolean).join(' · ');
    if(badge.dataset.state!==status)badge.dataset.state=status;
    if(badge.textContent!==text){
      badge.title=[text,flash.controller,flash.cad].filter(Boolean).join('\n');
      badge.textContent=text;
    }
  }
  set('seatLabel',(replay?'回放 · ':mine<0?'观战 · ':'')+label(car));set('carTag',label(car)+' · '+name);
  $('carTag').style.setProperty('--team',teams[car.team]);
  set('speed',car.v.toFixed(2));set('yaw',car.w.toFixed(2));
  const power=Math.round(car.power*100);set('pct',power+'%');$('power').style.width=power+'%';
  set('carMode',navLabel||(replay?'录像':mine<0?'观战':s.paused?'待命':held.has('Space')?'制动':own?.limp_home?'低速返航':held.has('ShiftLeft')||held.has('ShiftRight')?'加速':'驾驶中'));
  $('stop').hidden=!s.paused&&!s.error;set('stop',s.error||(replay&&s.replayTime>=s.replayDuration?'回放结束':end&&!replay?result(s)+' · 可重置本局':'已暂停'));
  $('pauseBtn').disabled=!!s.error||end&&!replay;
  $('record').disabled=replay||end;$('replay').disabled=(!s.hasReplay&&!replay)||rec;
  $('record').classList.toggle('active',rec);icon('record','rec',rec?'停止录制':'录制');
  icon('replay','film',replay?'返回现场':'回放');
  icon('pauseBtn',s.paused?'play':'pause',s.paused?'继续':'暂停');
  $('timeline').hidden=!replay;$('keys').hidden=replay||mine<0;$('touch').hidden=!coarse.matches||replay||mine<0;
  if(replay){
    icon('resume',s.paused?'play':'pause');
    $('resume').disabled=false;
    $('seek').max=s.replayDuration;
    if(document.activeElement!==$('seek'))$('seek').value=s.replayTime;
    set('elapsed',timecode(s.replayTime));set('length',timecode(s.replayDuration));
  }
  seats(s);map(s);updateTeamUI(s,car,arena.view,mine);
}
function updateMenus(s){
  const canManage=online()&&!s.loading;
  const profile=seatProfile(s,focus),sentry=profile==='sentry';
  updateLineup(s,canManage);
  for(const el of all('.cross-only'))el.hidden=profile!=='cross';
  for(const el of all('.sentry-only'))el.hidden=!sentry;
  for(const el of all('.nav-only'))el.hidden=!s.navigation||watching();
  $('controlsEntry').firstChild.textContent=customProfile(profile)?'更换 CAD 车辆 ':seatChassis(s,focus)?'刷写与调参 ':'导入运动定义 ';
  $('controlsEntry').title='按 K 直接进入，保留当前控制程序';
  set('regulation',({ul3:5,ul1:2,uc:7})[s.field]+' 分钟');
  for(const b of all('[data-timing]')){
    b.disabled=!canManage;
    const on=s.free===(b.dataset.timing==='free');
    b.classList.toggle('active',on);b.setAttribute('aria-pressed',String(on));
  }
  $('practiceBall').hidden=!s.free;
  $('practiceBall').disabled=!canManage||watching();
  $('practiceBall').classList.toggle('active',!!s.ball);
  set('ballState',s.ball?'开启':'关闭');
  $('crossTraining').hidden=!(s.free&&s.referee);
  for(const b of all('#crossTraining button')){
    b.disabled=!canManage||!s.ready||watching();
    if(b.dataset.targetMode)b.setAttribute('aria-pressed',String(s.targetMode===b.dataset.targetMode));
    if(b.dataset.heatMode)b.setAttribute('aria-pressed',String((s.heatMode??'standard')===b.dataset.heatMode));
  }
  $('relief').hidden=s.field!=='ul3';$('relief').disabled=!canManage;
  $('sourceMesh').hidden=s.field!=='uc';
  set('sourceLabel',arena.sourceMesh?'开启 · 349 万面':'自适应');
  set('reliefLabel',s.relief?'开启':'关闭');
  $('relief').classList.toggle('active',s.relief===true);
  $('sourceMesh').classList.toggle('active',arena.sourceMesh);
  for(const b of all('[data-field],[data-profile]')){
    if(['cross','sentry','mixed'].includes(b.dataset.profile))b.hidden=!s.profiles?.includes(b.dataset.profile);
    const current=b.dataset.field?b.dataset.field===s.field:b.dataset.profile===(s.profile??'sample');
    if(b.dataset.profile==='mixed')b.querySelector('small').textContent=current&&!isPreset(s)?'自定义 · 恢复默认':'默认阵容';
    if(b.disabled!==!canManage)b.disabled=!canManage;
    b.classList.toggle('active',current);
  }
  for(const b of ['seatBtn','resume','pauseBtn','record','replay']){
    if(!s.ready||s.loading||!loaded)$(b).disabled=true;
  }
}
const sameLineup=(a,b)=>a?.field===b.field&&a.profile===b.profile&&a.seatProfiles?.join()===b.seatProfiles?.join();
let menuState;
async function accept(s){
  const old=state,changed=!state?.ready||!sameLineup(state,s)||state.relief!==s.relief;
  state=s;
  rooms.update(s);
  // Recovery depends on the room connection, even if the renderer failed.
  $('resetBtn').disabled=!online()||!!s.loading||!(s.ready||s.error);
  if(old&&old.roundId!==s.roundId){
    release();
    toast('本局已重置');
  }
  const updates=old?.ready&&s.ready&&!s.loading&&s.flash?
    Object.entries(s.flash).filter(([i,f])=>f.revision&&f.revision!==old.flash?.[i]?.revision):[];
  if(updates.length)toast(updates.map(([i,f])=>label(s.cars[i])+' 已刷写 r'+f.revision+' · '+f.name).join(' / '));
  const signature=[loaded,s.ready,s.loading,s.field,s.profile,s.profiles,s.seatProfiles,focus,s.roundId,s.free,!!s.ball,!!s.navigation,
    s.targetMode,s.heatMode??'standard',s.relief,arena.sourceMesh,watching()].join('|');
  if(signature!==menuState){
    menuState=signature;
    updateMenus(s);
  }
  if(!s.ready||s.loading){
    runeView.update(null);
    if(operating)cockpit(false);
    if(!old?.loading&&old?.ready)release();
    banner(s.loading?'正在载入场地':'场地不可用',s.error||fields[s.loading]?.[2]||'请稍候');return;
  }
  if(changed||arena.field!==s.field||old?.loading){
    runeView.update(null);
    if(operating)cockpit(false);
    lab?.disconnect();
    // A topology flash preserves the roster, including spectators' focus.
    if(!updates.length){autoseat=true;focus=0}
    loaded=false;failed=false;clearSeat();mine=-1;release();menus();set('fieldName',fields[s.field][2]);
    banner('正在加载赛场模型',fields[s.field][2]);
    try{
      if((!arena.ready||arena.field!==s.field||arena.profile!==s.profile||arena.lineup!==(s.seatProfiles?.join()??''))&&
         !await arena.load(s.field,s.profile,s.seatProfiles,!!s.chassisByProfile?.heavy))return;
    }catch(error){
      if(!sameLineup(state,s))return;
      failed=true;console.error(error);banner('场地模型加载失败','请重选场地，或检查场地资源后刷新页面。');return;
    }
    if(!online()||state.loading||!sameLineup(state,s))return;
    loaded=true;banner('');if(arena.lite)toast('已自动启用轻量场景');
  }
  if(!loaded)return;
  if(!$('banner').hidden)banner('');
  s=state;
  if($('seatBtn').disabled)$('seatBtn').disabled=false;
  if(autoseat){
    autoseat=false;
    if(admin&&!watching()&&s.cars[0]?.driver==null&&!s.cars.some(c=>c.driver===id))requestSeat(0);
  }
  const seat=s.cars.find(c=>c.driver===id)?.i??-1;
  const granted=seat>=0&&seat===waitingSeat;
  if(seat!==mine||(!changed&&(old?.paused!==s.paused||(old?.mode==='replay')!==watching()))){
    if(!granted)release();
    clearSeat();mine=seat;
    if(mine>=0&&!watching())focus=mine;
  }
  lab?.syncFlash();
  if(granted)control();
  if(focus>=s.cars.length)focus=0;
  arena.armSeat=showArm&&focus===mine?mine:-1;
  arena.update(s);runeView.update(s,focus);lab?.vehicleTick();hud(s);
}
function lock(){
  updateShop(null,false);
  runeView.update(null);
  for(const b of ['field','seatBtn','resume','pauseBtn','resetBtn','record','replay'])$(b).disabled=true;
}
function inviteOptions(auth){
  const local=['localhost','[::1]'].includes(location.hostname)||location.hostname.startsWith('127.');
  const origin=auth.publicOrigin||(!local&&location.origin);
  const available=auth.access==='keyed'&&key&&origin;
  $('copyInvite').hidden=!available;
  $('inviteNote').hidden=!!available;
  if(!available){
    set('inviteNote',auth.access==='peer'?'仅允许指定 IP 加入，无法生成多人邀请。':
      auth.access==='keyed'?'请用局域网地址打开完整链接，再复制邀请。':'仅限本机，未开启多人邀请。');
    return;
  }
  const url=roomLink(origin,roomId,key);
  $('copyInvite').onclick=async()=>{
    menus();release();
    if(window.isSecureContext&&navigator.clipboard?.writeText){
      try{await navigator.clipboard.writeText(url);toast('邀请链接已复制，请仅分享给队员');return}
      catch{/* Browser denied clipboard access. */}
    }
    $('inviteURL').value=url;$('invite').showModal();$('inviteURL').select();
  };
}
$('invite').onclose=()=>{$('inviteURL').value=''};
setInterval(()=>{
  if(online()&&!document.hidden){
    const nonce=Math.floor(performance.now());
    if(send('ping',{nonce}))activePing=nonce;
  }
},1200);
// Refresh independently of state delivery so a stalled stream stays visible.
setInterval(()=>{
  if(!operating||!online())return;
  const now=performance.now();
  congested=socket.bufferedAmount>=(congested?4096:8192);
  opHud.network(latency,jitter,now-lastState,congested,now-lastPong>4000);
},200);
function unauthorized(reason){
  const hints={missing_key:'缺少房间密钥，请打开房主提供的完整邀请链接。',
    invalid_key:'房间密钥无效，请向房主索取新链接。',
    peer_restricted:'仅允许指定 IP 加入，请联系房主。',
    invalid_host:'房间地址不受信任，请检查邀请链接。',
    invalid_origin:'网页来源不受信任，请检查邀请链接。'};
  $('conn').querySelector('span').textContent='未授权';
  banner('连接未获授权',hints[reason]||'请打开房主提供的完整邀请链接。');
  $('bar').hidden=true;
}
function reconnect(full=false){
  const delay=Math.min(15000,750*2**Math.min(retry++,5))*(.75+.25*Math.random());
  banner(full?'房间已满':'正在重新连接',full?'有空位后将自动连接。':'请检查网络和服务器状态。');
  retryTimer=setTimeout(connect,delay);
}
function disconnect(){
  $('confirm').close();$('invite').close();$('copyInvite').hidden=true;
  if(operating)cockpit(false);
  latency=previousRTT=activePing=null;jitter=0;congested=false;
  lab.error('连接断开，重新连接后请检查配置。');
  lab.disconnect();
  newest=null;id=null;debugToken=null;admin=false;state=null;loaded=false;mine=-1;clearSeat();release();menus();lock();
  rooms.update(null);
  $('conn').classList.remove('online');$('conn').querySelector('span').textContent='已断开';
}
async function connect(){
  lock();$('bar').hidden=false;
  const ticket=++attempt;
  const proto=location.protocol==='https:'?'wss':'ws';
  try{
    const res=await fetch('/api/auth'+query,{cache:'no-store',redirect:'error',signal:AbortSignal.timeout(8000)});
    const auth=await res.json().catch(()=>({}));
    if(ticket!==attempt)return;
    if(res.status===403||res.status===401)return unauthorized(auth.reason);
    if(res.status===404&&roomId!=='default'){
      banner('房间不存在','请点击顶部的房间名称，选择其他房间。');$('bar').hidden=true;return;
    }
    if(!res.ok||!auth.ok)return reconnect(auth.reason==='room_full');
    inviteOptions(auth);
    socket=new WebSocket(proto+'://'+location.host+'/ws'+query);
  }catch{if(ticket===attempt)reconnect();return}
  socket.onmessage=e=>{
    if(ticket!==attempt)return;
    const msg=JSON.parse(e.data);
    if(msg.type==='pong'){
      if(msg.nonce===activePing){
        lastPong=performance.now();
        const sample=lastPong-activePing;
        if(previousRTT!=null)jitter+=.2*(Math.abs(sample-previousRTT)-jitter);
        latency=latency==null?sample:latency+.2*(sample-latency);
        previousRTT=sample;activePing=null;
      }
      return;
    }
    if(msg.type==='hello'){
      if(id&&!admin&&msg.admin)toast('你已接任房主');
      id=msg.id;debugToken=msg.debugToken;admin=msg.admin;lastPong=performance.now();
      rooms.refresh();
      $('field').disabled=false;$('conn').classList.add('online');$('conn').querySelector('span').textContent='已连接';
    }else if(msg.type==='state'){
      lastState=performance.now();retry=0;newest=msg;
    }else if(msg.type==='notice')toast(msg.message);
    else if(msg.type==='error'){clearSeat();if(!lab.error(msg.message)){release();toast(msg.message)}}
  };
  socket.onclose=e=>{
    if(ticket!==attempt)return;
    disconnect();
    if(e.code===1008||e.code===4403)return unauthorized();
    reconnect();
  };
}
let last=performance.now(),interval=last,frames=0;
function animate(now){
  requestAnimationFrame(animate);
  // Drop obsolete interpolation frames instead of replaying a slow GPU's backlog.
  if(newest){const packet=newest;newest=null;accept(packet)}
  try{
    if(loaded&&state?.ready&&!state.loading&&!document.querySelector('dialog[open]')){
      arena.draw(state,focus,(now-last)/1000);
      if(operating)opHud.drawVision();
      runeView.draw();lab.draw(now);frames++;
    }
  }catch(error){console.error('render frame error',error)}
  if(now-interval>=800){rateFPS=Math.round(frames*1000/(now-interval));set('fps',rateFPS+' FPS');interval=now;frames=0}
  last=now;
}
const rooms=mountRooms({roomId,key,roomUrl,menus,release,online,getFocus:()=>focus,getState:()=>state,
  getId:()=>id,getToken:()=>debugToken});
try{
  arena=new Arena($('track'));
  runeView=mountRuneView(arena,camera,{send,getSeat:()=>mine});
  opHud=mountOperator({arena,send,onExit:()=>cockpit(false)});
  lab=mountLab({arena,getState:()=>state,getSeat:()=>mine,getFocus:()=>focus,roomUrl,
    request:rooms.request,acquire:rooms.acquire,isActive:active,release,toast,send,menus});
  connect();requestAnimationFrame(animate);
}catch(error){
  console.error(error);banner('图形环境不可用','请使用支持 WebGL 2 的浏览器，开启硬件加速后刷新。');
}
