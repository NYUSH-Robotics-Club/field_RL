import {Matrix4,Vector3} from 'three';
import {sideOf,teamOf,displayTime,numberText,phase,result,metric,progress,padName,roundStatus} from './match.js';
import {fields} from './arena.js';
import {heavyHint,heavyStatus,vehicleName} from './vehicles.js';
import {carLabel,hitLabel,matchStatus,powerReadings,postureLabel} from './cross.js';

const pad = n => String(n).padStart(2,'0');
const clock = t => pad(Math.floor(t/60)) + ':' + pad(Math.floor(t%60));
const teamNames = ['红方','蓝方'];
const colors = ['#ff606b','#55abff'];
const wrapDegrees = angle => (angle%360+540)%360-180;
const drivingKeys = [
  ['KeyQ','Q'],['KeyW','W'],['KeyE','E'],['ShiftLeft','Shift','加速'],
  ['KeyA','A'],['KeyS','S'],['KeyD','D'],['Space','空格','制动']
];
const region = (side,id) => `
  <div class="op-wing op-wing-${side}">
    <span>${teamNames[side]}</span>
    <div class="op-seats" data-ref="${id}Seats"></div>
    <strong data-ref="${id}">0</strong>
  </div>`;

// Static field geometry in metres, with +Y up. Only the live overlay changes.
function terrainMap(field,w,h,width,height){
  const map=document.createElement('canvas');
  map.width=width;map.height=height;
  const ctx=map.getContext('2d',{alpha:false});
  ctx.fillStyle='#1b3041';ctx.fillRect(0,0,width,height);
  ctx.fillStyle='#93c4db23';
  const step=field==='uc'?2:1;
  for(let x=step;x<w;x+=step)ctx.fillRect(Math.round(width*x/w),0,1,height);
  for(let y=step;y<h;y+=step)ctx.fillRect(0,Math.round(height*y/h),width,1);

  // Mirror the red half about the origin to get the blue half.
  for(const side of [1,-1]){
    ctx.setTransform(side*width/w,0,0,-side*height/h,width/2,height/2);
    ctx.fillStyle=colors[side===1?0:1]+'33';
    ctx.strokeStyle='#a2bfce';ctx.lineWidth=2*w/width;
    if(field==='ul3'){
      ctx.fillRect(-6,2,2.5,2);
      ctx.fillStyle='#526f83';
      ctx.fillRect(-3.5,-1,2,4.06);
      ctx.strokeRect(-3.5,-1,2,4.06);
      ctx.fillRect(-3.5,3.86,2,.14);
      ctx.fillStyle='#bed4de';
      ctx.fillRect(-6,3.55,.75,.45);
      ctx.fillRect(-1.65,-.1,.15,1.8);
      // Keep the 0.8 m passage visible under the bridge.
      ctx.fillStyle='#9ebed35e';ctx.fillRect(-2.675,3.06,.35,.8);
      ctx.strokeRect(-2.675,3.06,.35,.8);
      ctx.setLineDash([.14,.1]);
      ctx.beginPath();ctx.moveTo(-3.5,3.46);ctx.lineTo(-1.5,3.46);ctx.stroke();
      ctx.setLineDash([]);
    }else if(field==='ul1'){
      ctx.fillRect(-2.5,1.5,1,1);
      ctx.fillStyle='#7994a7';
      ctx.beginPath();
      ctx.moveTo(-1.353,-.328);ctx.lineTo(-1.176,-.328);
      ctx.lineTo(-.611,.238);ctx.lineTo(-.434,.238);
      ctx.lineTo(-.434,.45);ctx.lineTo(-.611,.45);
      ctx.lineTo(-1.176,-.116);ctx.lineTo(-1.353,-.116);
      ctx.closePath();ctx.fill();ctx.stroke();
    }
  }
  ctx.resetTransform();
  ctx.lineWidth=4;ctx.strokeStyle='#9eb8c9';ctx.strokeRect(2,2,width-4,height-4);
  return map;
}

function localMap(canvas){
  const ctx=canvas.getContext('2d');
  const backgrounds=new Map();
  let field,last=-Infinity;
  return (s,car,now)=>{
    const [w,h]=fields[s.field];
    if(field!==s.field){
      field=s.field;
      const scale=Math.min(500/w,310/h);
      canvas.width=Math.round(w*scale);
      canvas.height=Math.round(h*scale);
      if(!backgrounds.has(field))backgrounds.set(field,terrainMap(field,w,h,canvas.width,canvas.height));
      last=now;
    }else{
      const interval=1000/15;
      if(now-last<interval)return;
      last=now-(now-last)%interval;
    }
    const unit=canvas.width/w;
    const X=x=>canvas.width/2+x*unit,Y=y=>canvas.height/2-y*unit;
    ctx.drawImage(backgrounds.get(field),0,0);
    ctx.lineWidth=3;ctx.font='bold 23px "Noto Sans CJK SC","Microsoft YaHei",sans-serif';
    ctx.textAlign='center';ctx.textBaseline='middle';
    for(const z of s.zones){
      const color=colors[sideOf(z.owner)]||'#c3efff';
      ctx.beginPath();ctx.rect(X(z.x-z.w/2),Y(z.y+z.h/2),unit*z.w,unit*z.h);
      ctx.fillStyle=color+'26';ctx.fill();ctx.strokeStyle=color;ctx.stroke();
      ctx.fillStyle='#0b162fc9';ctx.fillRect(X(z.x)-24,Y(z.y)-13,48,26);
      ctx.fillStyle=color;ctx.fillText(padName(z),X(z.x),Y(z.y)+1,46);
    }
    if(s.ball){
      ctx.fillStyle='#c5ff21';ctx.beginPath();
      ctx.arc(X(s.ball.p[0]),Y(s.ball.p[1]),Math.max(unit*s.ball.r,5),0,Math.PI*2);ctx.fill();
    }
    const [a,b,c,d]=car.q;
    ctx.save();
    ctx.translate(X(car.p[0]),Y(car.p[1]));
    ctx.rotate(-Math.atan2(2*(a*d+b*c),1-2*(c*c+d*d)));
    ctx.lineJoin='round';
    const yaw=car.drive?.gimbal?.joints?.yaw;
    if(Number.isFinite(yaw)){
      // On the north-up map, positive turret yaw turns left from the chassis.
      ctx.save();ctx.rotate(-yaw);
      ctx.beginPath();ctx.moveTo(0,0);ctx.arc(0,0,53,-.45,.45);ctx.closePath();
      ctx.fillStyle='#7df4ff48';ctx.fill();
      ctx.strokeStyle='#99f7ff';ctx.lineWidth=2;ctx.stroke();
      ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(59,0);
      ctx.strokeStyle='#eaffff';ctx.lineWidth=3;ctx.stroke();
      ctx.restore();
    }
    ctx.beginPath();ctx.moveTo(17,0);ctx.lineTo(-11,11);ctx.lineTo(-7,0);ctx.lineTo(-11,-11);ctx.closePath();
    ctx.fillStyle=colors[car.team];ctx.fill();ctx.strokeStyle='#fff';ctx.stroke();
    ctx.restore();
  };
}

// Compare consecutive published states. A seek, reset or field change starts
// a fresh history so a replay jump never looks like a real-time decision.
function notification(s,old){
  if(!old||s.field!==old.field||s.profile!==old.profile)return s.free?'自由训练 · 不限时':s.legacy?'旧版录像':s.zones.length?'三区控制度 · 初始各 600':'正赛计时 · '+s.duration/60+' 分钟';
  if(s.mode!==old.mode)return s.mode==='record'?'已开始录制':s.mode==='replay'?'正在回放本局':old.mode==='replay'?'已返回现场':'录制已结束';
  if(s.t<old.t||s.t-old.t>1.5)return s.mode==='replay'?'已切换回放进度':s.t<old.t?'本局已重置':'';
  if(s.paused!==old.paused)return s.paused?'计时暂停':'计时继续';
  const changes=[];
  s.zones.forEach((z,i)=>{
    const before=old.zones[i];
    if(z.owner!==before?.owner)
      changes.push(z.name+(z.owner?'由'+teamOf(z.owner)+'占领':'恢复中立'));
    else if(z.active.length===2&&before?.active.length!==2)changes.push(z.name+'争夺中');
  });
  const event=s.ball?.events.at(-1);
  if(!changes.length&&event&&event.t!==old.ball?.events.at(-1)?.t)return '荧光运动球接触 · '+event.other;
  if(changes.length)return changes.join('　');
  if(s.duration==null)return '';
  for(const seconds of [30,10]){
    if(old.t<s.duration-seconds&&s.t>=s.duration-seconds)return '距本局结束还有 '+seconds+' 秒';
  }
  return '';
}

// Transform only the measured camera points. The display camera is interpolated,
// horizon-level and typically much wider than the offscreen RGB sensor.
export function operatorProjector(camera,eye,width,height){
  const view=new Matrix4().set(...eye,0,0,0,1).premultiply(camera.matrixWorldInverse);
  const point=new Vector3();
  return ([x,y,z])=>{
    point.set(x,y,z).applyMatrix4(view);
    if(point.z>=-camera.near)return null;
    point.applyMatrix4(camera.projectionMatrix);
    return [(1+point.x)*width/2,(1-point.y)*height/2];
  };
}

function mountVision(ref,arena,send,set,hide){
  const boxes=[...ref.overlay.querySelectorAll('.op-detection')];
  let seat=null,driver=null,round=null,enabled=false,assist=false,frame=null;
  function subscribe(value){
    if(seat!==null&&enabled!==value)send('armorVision',{seat,enabled:value});
    enabled=value;
    if(!value){
      frame=null;
      ref.overlay.style.display='none';
    }
  }
  function leave(){
    subscribe(false);
    seat=null;
  }
  ref.vision.onclick=()=>subscribe(!enabled);
  ref.assist.onclick=()=>send('armorAssist',{enabled:!assist});
  function key(code){
    if(seat===null)return false;
    if(code==='KeyN')ref.vision.click();
    else if(code==='KeyJ'&&!ref.assist.hidden)ref.assist.click();
    else return false;
    return true;
  }
  function update(s,car,mine){
    const replay=s.mode==='replay';
    hide('visionBar',replay);
    if(replay){leave();return}
    if(seat!==car.i||driver!==mine||round!==s.roundId){
      leave();
      seat=car.i;driver=mine;round=s.roundId;
      subscribe(true);
    }
    const hud=car.armorVision,meta=hud?.meta;
    const blocked=car.referee?.video_blocked;
    frame=enabled&&meta?.ready&&!blocked?hud:null;
    assist=!!hud?.assist;
    hide('assist',mine!==seat||!['sentry','cross'].includes(car.profile)||!car.drive?.gimbal);
    for(const [button,on] of [[ref.vision,enabled],[ref.assist,assist]]){
      button.setAttribute('aria-pressed',String(on));
      set(button.dataset.ref+'State',on?'ON':'OFF');
    }
    hide('visionInfo',!enabled);
    if(!enabled)return;
    set('cameraName',meta?.camera_model??'Hikvision');
    set('weights',meta?.failed?'模型不可用':meta?.weights_loaded?'权重已加载':'载入中…');
    ref.weights.title=meta?.weights_name??'';
    set('timing',meta?.ready?meta.fps+' FPS · '+meta.latency_ms+' ms':'');
    const track=frame?.track;
    set('detected',blocked?'图传中断':'检测 '+(frame?.detections.length??0));
    set('range',track?.valid?track.distance_m.toFixed(2)+' m':'— m');
    set('velocity',track?.valid?track.speed_mps.toFixed(2)+' m/s':'— m/s');
  }
  function place(node,xy){
    node.style.display=xy?'':'none';
    if(xy)node.setAttribute('transform',`translate(${xy[0]} ${xy[1]})`);
  }
  function draw(){
    const eye=frame?.meta.eye;
    ref.overlay.style.display=eye?'':'none';
    if(!eye)return;
    const w=ref.overlay.clientWidth,h=ref.overlay.clientHeight;
    const project=operatorProjector(arena.camera,eye,w,h);
    boxes.forEach((box,i)=>{
      const d=frame.detections[i],center=d&&project(d.pos_cam);
      place(box,center);
      if(!center)return;
      const [x,y,z]=d.pos_cam;
      const dx=-z*Math.tan(d.half_w_rad),dy=-z*Math.tan(d.half_h_rad);
      const a=project([x+dx,y+dy,z]),b=project([x+dx,y-dy,z]);
      if(!a||!b){place(box,null);return}
      const X=Math.max(Math.abs(a[0]-center[0]),Math.abs(b[0]-center[0]))+3;
      const Y=Math.max(Math.abs(a[1]-center[1]),Math.abs(b[1]-center[1]))+3;
      const corners=[];
      for(const u of [-1,1])for(const v of [-1,1]){
        const l=Math.min(X*.55,10),k=Math.min(Y*.72,8);
        corners.push(`M${u*(X-l)} ${v*Y}H${u*X}V${v*(Y-k)}`);
      }
      box.querySelector('path').setAttribute('d',corners.join(''));
      const label=box.querySelector('g');
      label.setAttribute('transform',`translate(0 ${-Y-16})`);
      label.querySelector('text').textContent=Math.round(100*d.confidence)+'% · '+d.distance_m.toFixed(2)+' m';
    });
    const t=frame.track;
    const current=t.valid&&project(t.pos_cam),future=current&&project(t.pred_cam);
    place(ref.kalman,current);
    place(ref.prediction,future);
    ref.vector.style.display=future?'':'none';
    if(future)ref.vector.setAttribute('d',`M${current.join(' ')}L${future.join(' ')}`);
  }
  return {update,leave,key,draw};
}

export function mountOperator({onExit,arena,send}){
  const hud=document.createElement('div');
  hud.id='operatorHud';
  hud.hidden=true;
  hud.setAttribute('aria-label','操作手训练界面');
  hud.innerHTML=`
    <svg class="op-vision-overlay" data-ref="overlay" aria-hidden="true" style="display:none">
      ${Array.from({length:4},()=>`
        <g class="op-detection">
          <path/><g><rect x="-50" y="-10" width="100" height="20" rx="3"/>
          <text y="4" text-anchor="middle"></text></g>
        </g>`).join('')}
      <path class="op-vector" data-ref="vector"/>
      <g class="op-kalman" data-ref="kalman">
        <path d="M-8 0H-2M2 0H8M0 -8V-2M0 2V8"/>
        <circle r="1.3"/>
      </g>
      <g class="op-prediction" data-ref="prediction">
        <path d="M0 -9L9 0 0 9 -9 0Z"/>
        <text y="31" text-anchor="middle">+200 ms</text>
      </g>
    </svg>
    <div class="op-vision-bar" data-ref="visionBar">
      <div class="op-vision-info" data-ref="visionInfo">
        <div><b data-ref="cameraName"></b><span data-ref="weights"></span><span data-ref="timing"></span></div>
        <div><b data-ref="detected"></b><span>距离 <b data-ref="range"></b></span><span>目标速度 <b data-ref="velocity"></b></span></div>
      </div>
      <div class="op-vision-switches">
        <button type="button" data-ref="vision" aria-keyshortcuts="N">视觉模型 <b data-ref="visionState"></b><kbd>N</kbd></button>
        <button type="button" data-ref="assist" aria-keyshortcuts="J" title="切换本席视觉辅瞄 (J)" hidden>视觉辅瞄 <b data-ref="assistState"></b><kbd>J</kbd></button>
      </div>
    </div>
    <div class="op-strip">
      ${region(0,'red')}
      <div class="op-clock"><strong data-ref="time">--:--</strong><span data-ref="phase">准备中</span></div>
      ${region(1,'blue')}
    </div>
    <div class="op-source">
      <div class="op-field">
        <svg viewBox="0 0 36 26" aria-hidden="true"><path d="M0 24 13 2h7L7 24zm12 0L25 2h7L19 24zm12 0 6-10 6 10Z"/></svg>
        <b data-ref="field"></b><span data-ref="metric"></span>
      </div>
      <div class="op-net"><i data-ref="dot"></i><span data-ref="link"></span>
        <span data-ref="fps"></span><span data-ref="rate"></span></div>
    </div>
    <div class="op-actions">
      <span class="op-record" data-ref="record" hidden>录制中</span>
      <button type="button" data-ref="exit" id="operatorExit" title="退出操作手视角（O 或 Esc）">
        <svg viewBox="0 0 24 24"><path d="M10 4H4v16h6m-1-8h12m-5-5 5 5-5 5"/></svg>退出视角 <kbd>Esc</kbd>
      </button>
    </div>
    <div class="op-map">
      <div class="op-map-title"><span>场地定位</span><span data-ref="size"></span></div>
      <canvas data-ref="map" aria-label="底盘朝向与控制区归属"></canvas>
      <div class="op-zones" data-ref="zones"></div>
    </div>
    <div class="op-summary" data-ref="summary" hidden>
      <div class="op-health" aria-label="双方血量">
        <span data-ref="redHp"></span><span data-ref="blueHp"></span>
      </div>
      <div class="op-feed" data-ref="feed" aria-label="近期命中记录"></div>
    </div>
    <div class="op-event" data-ref="event" role="status" hidden>
      <div><b>训练裁判</b><time data-ref="at"></time></div>
      <strong data-ref="message"></strong>
    </div>
    <div class="op-alert" data-ref="alert" hidden></div>
    <div class="op-reticle" data-ref="reticle" aria-hidden="true" hidden>
      <svg viewBox="-24 -24 48 48">
        <path id="opTicks" d="M-19 0h10M9 0h10M0 -19v10M0 9v10M-15 -2v4M15 -2v4M-2 15h4"/>
        <use href="#opTicks" stroke="#c5ff41"/>
        <circle r="2.5" fill="white" stroke-width="1.5"/>
        <g class="op-marker">
          <path id="opDiagonals" d="M-16 -16l8 8M16 -16l-8 8M-16 16l8 -8M16 16l-8 -8"/>
          <use href="#opDiagonals" stroke="#ff735e"/>
        </g>
      </svg>
    </div>
    <div class="op-identity">
      <div class="op-vitals" data-ref="vitals" hidden>
        <div class="op-count" data-ref="round" hidden></div>
        <div class="op-warning" data-ref="warning" hidden></div>
        <div class="op-count" data-ref="heavyArm" hidden><b data-ref="latch"></b><span data-ref="vr"></span></div>
        <div class="op-gauge"><span>血量</span><i><span data-ref="hpBar"></span></i><b data-ref="hp"></b></div>
        <div class="op-gauge" data-ref="heatGauge"><span>热量</span><i><span data-ref="heatBar"></span></i><b data-ref="heat"></b></div>
        <div class="op-count" data-ref="ammoRow"><span>弹量 <b data-ref="ammo"></b></span><span data-ref="posture"></span></div>
      </div>
      <div class="op-id"><strong data-ref="number">01</strong><div><b data-ref="seat"></b><span data-ref="model"></span></div></div>
      <div class="op-device"><span>CTRL</span><b data-ref="ctrl"></b></div>
      <div class="op-device"><span>CHASSIS</span><b data-ref="chassis"></b></div>
    </div>
    <div class="op-meters">
      <div class="op-compass" data-ref="compass" hidden>
        <svg viewBox="0 0 76 76" role="img" aria-label="云台朝上，黄色箭头指向底盘前方">
          <circle cx="38" cy="32" r="29" fill="#061523e6" stroke="#89b0c39c"/>
          <path d="M10 32h4m48 0h4M38 56v4" stroke="#aac3d2"/>
          <path d="M31 8l7 -6 7 6M38 3v7" stroke="var(--op-ice)" stroke-width="3"/>
          <g data-ref="chassisDial" style="visibility:hidden">
            <rect x="27" y="19" width="22" height="26" rx="5" fill="#385168" stroke="#d8edf7"/>
            <g fill="#d8edf7" stroke="#08182b" stroke-width="1">
              <rect x="22" y="19" width="6" height="11" rx="2"/>
              <rect x="48" y="19" width="6" height="11" rx="2"/>
              <rect x="22" y="34" width="6" height="11" rx="2"/>
              <rect x="48" y="34" width="6" height="11" rx="2"/>
            </g>
            <path d="M38 12l9 12 -9 -3 -9 3Z" fill="#ffda65" stroke="#172535" stroke-width="1"/>
          </g>
          <circle cx="38" cy="32" r="3" fill="var(--op-ice)" stroke="none"/>
        </svg>
        <b data-ref="degrees">—</b>
        <span data-ref="spin" hidden>小陀螺</span>
      </div>
      <div class="op-motion">
        <div><span>车速</span><b data-ref="speed"></b><small>m/s</small></div>
        <i></i>
        <div><span>转速</span><b data-ref="turn"></b><small>rad/s</small></div>
      </div>
      <div class="op-energy" data-ref="energy" hidden>
        <span>功率 <b data-ref="watts"></b></span><span>缓冲 <b data-ref="buffer"></b></span>
      </div>
      <div class="op-power" data-ref="simPower">
        <span>POWER</span><small>SIM</small>
        <div class="op-track"><div data-ref="power"></div></div>
        <b data-ref="percent"></b>
      </div>
    </div>
    <div class="op-controls">
      <div class="op-keyset" data-ref="keys">${drivingKeys.map(([code,key,desc])=>`<kbd data-key="${code}">${key}${desc?'<small>'+desc+'</small>':''}</kbd>`).join('')}</div>
      <div class="op-readonly" data-ref="readonly" hidden></div>
      <span class="op-help" data-ref="crossHelp"><span><b>WASD</b> 视角移动</span> · <span><b>Q/E</b> 底盘/小陀螺</span> · <span><b>鼠标</b> 控云台/左键连发</span> · <span><b>Z/X</b> 缩伸头</span> · <span><b>O</b> 退出</span></span>
      <span class="op-help" data-ref="heavyHelp" hidden><span><b>H</b> 装拆 · <b>J</b> 换弹</span> · <span><b>鼠标</b> 控云台</span> · <span><b>左键 / F</b> 发射</span> · <span><b>O</b> 退出</span></span>
      <span class="op-help" data-ref="driveHelp" hidden><span><b>WASD</b> 移动</span> · <span><b>Q/E</b> 转向</span> · <span><b>空格</b> 制动</span> · <span><b>O</b> 退出</span></span>
    </div>`;
  document.body.append(hud);
  const ref=Object.fromEntries([...hud.querySelectorAll('[data-ref]')].map(e=>[e.dataset.ref,e]));
  const set=(key,str)=>{if(ref[key].textContent!==str)ref[key].textContent=str};
  const hide=(key,value)=>{if(ref[key].hidden!==value)ref[key].hidden=value};
  const keys=[...ref.keys.children];
  const drawMap=localMap(ref.map);
  const vision=mountVision(ref,arena,send,set,hide);
  ref.exit.onclick=()=>onExit();
  let old=null,until=0,zones='',seats='',lastHitAt=null,hitFlashUntil=0;
  function show(active){
    if(!active)vision.leave();
    const container=active?ref.visionBar:document.getElementById('surface');
    container.append(document.getElementById('matchShop'));
    hud.hidden=!active;
    ref.event.hidden=true;until=0;old=null;lastHitAt=null;hitFlashUntil=0;
    ref.reticle.classList.remove('op-hit');
  }
  let dialAngle=null;
  function updateCompass(car){
    hide('spin',!(Math.abs(car.w)>1.8));
    const yaw=car.drive?.gimbal?.joints?.yaw;
    if(!Number.isFinite(yaw)){
      if(dialAngle===null)return;
      dialAngle=null;
      ref.chassisDial.style.visibility='hidden';
      set('degrees','—');
      return;
    }
    // Turret is fixed up here, so +π/2 puts the chassis to the right (SVG clockwise).
    const angle=yaw*180/Math.PI;
    if(dialAngle===null||Math.abs(wrapDegrees(angle-dialAngle))>=.25){
      if(dialAngle===null)ref.chassisDial.style.visibility='';
      ref.chassisDial.setAttribute('transform',`rotate(${angle} 38 32)`);
      dialAngle=angle;
    }
    const degrees=Math.round(wrapDegrees(angle));
    set('degrees',Math.abs(degrees)===180?'180°':(degrees>0?'+':'')+degrees+'°');
  }
  function updateCrossHud(s,car,mine){
    const r=car.referee,profile=car.profile??s.profile;
    const heavy=profile==='heavy'&&car.drive?.arm?heavyStatus(car):null;
    hide('heavyArm',!heavy);
    if(heavy){set('latch',heavy.latch);set('vr',heavy.vr)}
    const cross=profile==='cross'||(profile==='sentry'&&!!r)||!!(heavy&&car.drive.launcher&&r);
    hide('vitals',!r);hide('summary',!r);
    hide('heatGauge',!cross);hide('ammoRow',!cross);
    hide('reticle',!cross||!!car.drive?.arm?.drive_locked);
    hide('compass',!cross);
    if(cross)updateCompass(car);
    hud.classList.toggle('op-cross',cross);
    const hits=s.referee?.hits||[];
    const latestT=hits.length?hits[hits.length-1].t:-1;
    if(lastHitAt===null||s.t<lastHitAt||s.paused||s.mode==='replay'){
      lastHitAt=latestT;
    }else if(latestT>lastHitAt){
      if(hits.some(h=>h.t>lastHitAt&&h.shooter===mine))hitFlashUntil=performance.now()+220;
      lastHitAt=latestT;
    }
    ref.reticle.classList.toggle('op-hit',performance.now()<hitFlashUntil);
    hide('energy',!Number.isFinite(car.power_w??car.drive?.power_w));
    hide('simPower',!ref.energy.hidden);
    if(!ref.energy.hidden){
      const power=powerReadings(car);
      set('watts',power.watts);set('buffer',power.buffer);
      ref.watts.classList.toggle('op-low',power.limited);
    }
    if(ref.vitals.hidden)return;
    for(const [key,max] of [['hp',r.max],['heat',r.heat_max]]){
      const value=r[key];
      set(key,`${value??'—'} / ${max??'—'}`);
      const fraction=max>0&&Number.isFinite(value)?Math.min(1,Math.max(0,value/max)):0;
      const style=ref[key+'Bar'].style,transform=`scaleX(${fraction})`;
      if(style.transform!==transform)style.transform=transform;
    }
    set('ammo',`${r.ammo??'—'} / ${r.ammo_max??'—'}`);
    set('posture',heavy?.module??postureLabel(car.drive?.gimbal));
    hide('round',!r.role);set('round',roundStatus(r));
    const warning=heavyHint(car)||matchStatus(r);
    hide('warning',!warning);set('warning',warning);
    for(const [i,key] of ['redHp','blueHp'].entries()){
      set(key,s.cars.filter(c=>c.team===i).map(c=>
        `${carLabel(s.cars,c.i)} ${c.referee?.hp??'—'}`).join('　'));
    }
    set('feed',(s.referee?.hits||[]).slice(-3).reverse().map(hit=>hitLabel(s.cars,hit)).join('\n'));
  }
  function network(rtt,jitter,age,congested,stale){
    const delay=Number.isFinite(rtt)?Math.round(rtt)+' ± '+Math.round(jitter)+' ms':'已连接';
    const warning=age>150?'状态 '+Math.round(age)+' ms':congested?'发送拥堵':stale?'探测超时':'';
    set('link',warning||delay);
    ref.link.title='往返延迟 ± 抖动 · '+delay;
    ref.dot.classList.toggle('op-offline',!!warning||rtt>200||jitter>40);
  }
  function update(s,car,{mine,held,online,fps,controller,navLabel}){
    if(hud.hidden||!s?.ready||!car)return;
    const now=performance.now(), replay=s.mode==='replay',rec=s.mode==='record';
    const spectator=mine!==car.i, end=s.ended;
    const [w,h,label]=fields[s.field];
    const color=colors[car.team];
    const def=s.vehicles?.[String(car.i)];
    if(!old||hud.dataset.team!==String(car.team)){
      hud.dataset.team=car.team;hud.style.setProperty('--op-team',color);
    }
    const remaining=displayTime(s);
    for(const [i,key] of ['red','blue'].entries()){
      const value=String(numberText(s,i));set(key,value);ref[key].classList.toggle('long',value.length>4);
    }
    set('metric',metric(s));set('time',clock(remaining));
    ref.time.classList.toggle('op-low',s.duration!=null&&remaining<=10);
    set('phase',phase(s));
    const signature=s.cars.map(c=>[c.team,!!c.driver].join('')).join('/')+replay;
    if(seats!==signature){
      seats=signature;
      for(const [team,node] of [ref.redSeats,ref.blueSeats].entries()){
        const group=s.cars.filter(c=>c.team===team);
        node.replaceChildren(...group.map(c=>{
          const cell=document.createElement('i');cell.classList.toggle('op-seated',!!c.driver&&!replay);return cell;
        }));
        node.hidden=replay;
        node.setAttribute('aria-label',group.filter(c=>c.driver).length+' / '+group.length+' 席已占用');
      }
    }
    set('field',label);set('size',w+' × '+h+' m');
    set('fps',fps>0?Math.round(fps)+' FPS':'');
    set('rate',s.hz>0&&!s.paused&&!replay?Math.round(s.hz)+' Hz':'');
    hide('record',!rec);
    set('number',pad(car.i%(s.cars.length/2)+1));
    set('seat',teamNames[car.team]+' · '+(replay?'回放':spectator?'观战':'操作手'));
    set('model',vehicleName(s,car.i));
    hide('crossHelp',(car.profile??s.profile)!=='cross');
    hide('heavyHelp',car.drive?.arm?.drive_locked||!car.drive?.arm||!car.drive?.launcher);
    hide('driveHelp',(car.profile??s.profile)==='cross'||!ref.heavyHelp.hidden);
    updateCrossHud(s,car,mine);
    vision.update(s,car,mine);
    set('ctrl',replay?'回放':spectator?'观战':navLabel?'Odin1 地面导航':controller||'标准驾驶');
    const brake=held?.has('Space'),fast=held?.has('ShiftLeft')||held?.has('ShiftRight');
    const chassis=replay?'回放':s.paused?'待命':spectator?'观战':brake?'制动':car.referee?.limp_home?'低速返航':fast?'加速':'常规';
    const limits=def?' · 上限 '+Number(def.max_linear_mps.toFixed(2))+' m/s　'+Number(def.max_angular_radps.toFixed(2))+' rad/s':'';
    set('chassis',navLabel||chassis+limits);
    set('speed',car.v.toFixed(2));set('turn',Math.abs(car.w)<.005?'0.00':car.w.toFixed(2));
    const power=Math.max(0,Math.min(100,Math.round(100*car.power)));
    set('percent',power+'%');
    if(!ref.simPower.hidden&&ref.power.style.width!==power+'%'){
      ref.power.style.width=power+'%';
      ref.power.style.backgroundColor=power>=90?'#ff89bd':power>=70?'#ffbe53':'#70f5b2';
    }
    hide('keys',spectator||replay);hide('readonly',!ref.keys.hidden);
    if(ref.keys.hidden)set('readonly',replay?clock(s.replayTime||0)+' / '+clock(s.replayDuration||0):'观战模式');
    else for(const k of keys)k.classList.toggle('op-pressed',k.dataset.key==='ShiftLeft'?fast:!!held?.has(k.dataset.key));
    const state=s.zones.map(z=>z.owner+progress(z)).join(',');
    if(state!==zones){
      zones=state;
      ref.zones.replaceChildren(...s.zones.map((z,i)=>{
        const span=document.createElement('span');
        span.style.color=colors[sideOf(z.owner)]||'#c3efff';
        span.textContent=padName(z)+'\n'+progress(z);span.title=z.name+' · '+teamOf(z.owner);return span;
      }));
    }
    const info=notification(s,old);
    if(info){
      until=now+3500;set('at',clock(s.t));set('message',info);
    }
    hide('event',now>=until);
    const alert=!online?'连接断开':replay&&s.replayTime>=s.replayDuration?'回放结束':
      end&&!replay?result(s):s.paused?'已暂停　按 P 继续':'';
    hide('alert',!alert);set('alert',alert);
    drawMap(s,car,now);
    old=s;
  }
  return {show,update,network,key:vision.key,drawVision:vision.draw};
}
