import {sideOf,teamOf,displayTime,numberText,phase,result,metric,progress,padName} from './match.js';
import {OrthographicCamera, WebGLRenderTarget, SRGBColorSpace} from 'three';
import {fields} from './arena.js';

const pad = n => String(n).padStart(2,'0');
const clock = t => pad(Math.floor(t/60)) + ':' + pad(Math.floor(t%60));
const teamNames = ['红方','蓝方'];
const colors = ['#ff606b','#55abff'];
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

// One orthographic terrain pass per loaded scene. Never sample the chase camera
// or display another vehicle's position on the driver's practice map.
function terrainMap(arena,w,h,width,height){
  const map=document.createElement('canvas');
  map.width=width;map.height=height;
  const ctx=map.getContext('2d');
  ctx.fillStyle='#213949';ctx.fillRect(0,0,width,height);
  if(arena?.ready){
    const {scene, render}=arena;
    const top=new OrthographicCamera(-w/2,w/2,h/2,-h/2,.1,50);
    top.position.set(0,0,20);top.lookAt(0,0,0);
    const target=new WebGLRenderTarget(width,height);
    target.texture.colorSpace=SRGBColorSpace;
    const prior=render.getRenderTarget(),fog=scene.fog;
    const hidden=[arena.hall,arena.ball,...arena.cars].filter(Boolean);
    const visibility=hidden.map(o=>o.visible);
    try{
      scene.fog=null;
      hidden.forEach(o=>o.visible=false);
      render.setRenderTarget(target);
      render.render(scene,top);
      const pixels=new Uint8Array(4*width*height);
      render.readRenderTargetPixels(target,0,0,width,height,pixels);
      const frame=ctx.createImageData(width,height);
      for(let i=0;i<height;i++)
        frame.data.set(pixels.subarray(i*4*width,(i+1)*4*width),(height-i-1)*4*width);
      ctx.putImageData(frame,0,0);
      ctx.fillStyle='#162c4263';ctx.fillRect(0,0,width,height);
    }catch(error){
      console.warn('场地俯视图不可用，保留场地示意图',error);
    }finally{
      hidden.forEach((obj,i)=>obj.visible=visibility[i]);
      scene.fog=fog;
      render.setRenderTarget(prior);
      target.dispose();
    }
  }
  ctx.beginPath();
  for(let i=1;i<8;i++){
    const x=width*i/8;ctx.moveTo(x,0);ctx.lineTo(x,height);
  }
  for(let i=1;i<6;i++){
    const y=height*i/6;ctx.moveTo(0,y);ctx.lineTo(width,y);
  }
  ctx.strokeStyle='#a9d8fa24';ctx.stroke();
  return map;
}

function localMap(canvas,arena){
  const ctx=canvas.getContext('2d');
  let map,field,ticket,last=-Infinity;
  return (s,car,now)=>{
    const [w,h]=fields[s.field];
    if(!map||field!==s.field||ticket!==arena?.ticket){
      const scale=Math.min(500/w,310/h);
      canvas.width=Math.round(w*scale);
      canvas.height=Math.round(h*scale);
      map=terrainMap(arena,w,h,canvas.width,canvas.height);
      field=s.field;ticket=arena?.ticket;
    }else if(now-last<60)return;
    last=now;
    const unit=canvas.width/w;
    const X=x=>canvas.width/2+x*unit,Y=y=>canvas.height/2-y*unit;
    ctx.drawImage(map,0,0);
    ctx.lineWidth=3;ctx.font='bold 23px Arial';ctx.textAlign='center';ctx.textBaseline='middle';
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

export function mountOperator({onExit,arena}){
  const hud=document.createElement('div');
  hud.id='operatorHud';
  hud.hidden=true;
  hud.setAttribute('aria-label','操作手训练界面');
  hud.innerHTML=`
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
      <canvas data-ref="map" aria-label="本车方位与控制区归属"></canvas>
      <div class="op-zones" data-ref="zones"></div>
    </div>
    <div class="op-event" data-ref="event" role="status" hidden>
      <div><b>训练裁判</b><time data-ref="at"></time></div>
      <strong data-ref="message"></strong>
    </div>
    <div class="op-alert" data-ref="alert" hidden></div>
    <div class="op-identity">
      <div class="op-id"><strong data-ref="number">01</strong><div><b data-ref="seat"></b><span data-ref="model"></span></div></div>
      <div class="op-device"><span>CTRL</span><b data-ref="ctrl"></b></div>
      <div class="op-device"><span>CHASSIS</span><b data-ref="chassis"></b></div>
    </div>
    <div class="op-meters">
      <div class="op-motion">
        <div><span>车速</span><b data-ref="speed"></b><small>m/s</small></div>
        <i></i>
        <div><span>转速</span><b data-ref="turn"></b><small>rad/s</small></div>
      </div>
      <div class="op-power">
        <span>POWER</span><small>SIM</small>
        <div class="op-track"><div data-ref="power"></div></div>
        <b data-ref="percent"></b>
      </div>
    </div>
    <div class="op-controls">
      <div class="op-keyset" data-ref="keys">${drivingKeys.map(([code,key,desc])=>`<kbd data-key="${code}">${key}${desc?'<small>'+desc+'</small>':''}</kbd>`).join('')}</div>
      <div class="op-readonly" data-ref="readonly" hidden></div>
      <span class="op-help"><b>U</b> 队内图层　 <b>O</b> 切换视角</span>
    </div>`;
  document.body.append(hud);
  const ref=Object.fromEntries([...hud.querySelectorAll('[data-ref]')].map(e=>[e.dataset.ref,e]));
  const set=(key,str)=>{if(ref[key].textContent!==str)ref[key].textContent=str};
  const keys=[...ref.keys.children];
  const drawMap=localMap(ref.map,arena);
  ref.exit.onclick=()=>onExit();
  let old=null,until=0,zones='',seats='';
  function show(active){
    hud.hidden=!active;
    ref.event.hidden=true;until=0;old=null;
  }
  function update(s,car,{mine,admin,held,online,fps,latency,controller}){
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
    set('link',!online?'断开':Number.isFinite(latency)?Math.round(latency)+' ms':'已连接');
    ref.dot.classList.toggle('op-offline',!online);
    set('fps',fps>0?Math.round(fps)+' FPS':'');
    set('rate',s.hz>0&&!s.paused&&!replay?Math.round(s.hz)+' Hz':'');
    ref.record.hidden=!rec;
    set('number',pad(car.i%(s.cars.length/2)+1));
    set('seat',teamNames[car.team]+' · '+(replay?'回放':spectator?'观战':'操作手'));
    set('model',def?.name||(s.profile==='heavy'?'重载样车':'标准样车'));
    set('ctrl',replay?'回放':spectator?'观战':controller||'标准驾驶');
    const brake=held?.has('Space'),fast=held?.has('ShiftLeft')||held?.has('ShiftRight');
    const chassis=replay?'回放':s.paused?'待命':spectator?'观战':brake?'制动':fast?'加速':'常规';
    const limits=def?' · 上限 '+Number(def.max_linear_mps.toFixed(2))+' m/s　'+Number(def.max_angular_radps.toFixed(2))+' rad/s':'';
    set('chassis',chassis+limits);
    set('speed',car.v.toFixed(2));set('turn',Math.abs(car.w)<.005?'0.00':car.w.toFixed(2));
    const power=Math.max(0,Math.min(100,Math.round(100*car.power)));
    set('percent',power+'%');
    ref.power.style.width=power+'%';
    ref.power.style.backgroundColor=power>=90?'#ff89bd':power>=70?'#ffbe53':'#70f5b2';
    ref.keys.hidden=spectator||replay;ref.readonly.hidden=!ref.keys.hidden;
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
    ref.event.hidden=now>=until;
    const alert=!online?'连接断开':replay&&s.replayTime>=s.replayDuration?'回放结束':
      end&&!replay?result(s):s.paused?(admin?'已暂停　按 P 继续':'已暂停　等待房主继续'):'';
    ref.alert.hidden=!alert;set('alert',alert);
    drawMap(s,car,now);
    old=s;
  }
  return {show,update};
}
