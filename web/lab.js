import {teamOf,numberText,progress,metric} from './match.js';
import {mountVehicles,vehicleName,seatChassis,seatProfile,modelKey} from './vehicles.js';
import {comparePanel} from './comparison.js';
import {cameraProfiles,CameraLab} from './camera.js';
const inputIntervalMs=16;
export function startControlLoop(control){
  return setInterval(control,inputIntervalMs);
}
const $=id=>document.getElementById(id);
const halt={f:0,l:0,r:0,boost:false,brake:true};
const blank={...halt,brake:false};
const closeIcon='<svg><use href="#close"/></svg>';
const options=($select,list)=>$select.replaceChildren(...list.map(p=>new Option(p.name,p.id)));
function save(url,name){
  const a=document.createElement('a');a.href=url;a.download=name;document.body.append(a);
  a.click();a.remove();if(url.startsWith('blob:'))setTimeout(()=>URL.revokeObjectURL(url),30000);
}
function panel(id,title,contents){
  const dialog=document.createElement('dialog');dialog.className='lab-modal';dialog.id=id;
  dialog.innerHTML='<div><h2>'+title+'</h2><button aria-label="关闭">'+closeIcon+'</button></div>'+contents;
  dialog.querySelector('button').onclick=()=>dialog.close();document.body.append(dialog);
  return dialog;
}
function programs(api,url){
  const dialog=panel('driveDialog','底盘控制程序',`
    <p>选择本席的运动控制器。计算在本机浏览器内完成。</p>
    <button id="driveVehicle">本席车辆<span id="driveVehicleName"></span></button>
    <p>导入运动定义、C/C++ 组合包，或使用当前底盘选择下方控制器。</p>
    <label>控制器<select id="driveModule">
      <option value="manual">标准驾驶 · 内置</option>
      <option value="room" hidden>本席刷写程序</option>
      <option value="team">队内移动逻辑 · C++</option>
      <option value="comfort">低速精细驾驶 · C++</option>
      <option value="custom">导入自己的 .wasm 文件</option></select></label>
    <input id="driveFile" type="file" accept=".wasm,application/wasm" hidden>
    <p id="driveInfo">仅接受 RM Drive v1 无外部依赖模块，最大 256 KiB。失焦和换座后会回到手动驾驶。</p>
    <button class="primary" id="driveApply">应用到本席</button>`);
  let worker=null,ready=false,busy=false,output=null,timer=null,last=0,signature='',epoch=0;
  let controllerName='标准驾驶',abort=null,remote=null,subscription=null;
  const mode=$('driveModule'),apply=$('driveApply'),info=$('driveInfo');
  function stopWorker(){
    controllerName='标准驾驶';abort?.();abort=null;
    ++epoch;worker?.terminate();worker=null;clearTimeout(timer);
    ready=busy=false;output=null;signature='';last=0;
    $('programBtn').removeAttribute('data-on');apply.disabled=false;
    $('programBtn').title='控制程序';
  }
  function stop(){
    remote?.request.abort();
    remote=null;
    stopWorker();
  }
  function disconnect(){subscription=null;stop()}
  function release(){
    // Local programs expire on blur. A room binding follows its seat, but
    // held keys and output from before the release must not drive the car.
    if(!remote)stop();
    else{signature='';output=null}
  }
  function safeStop(){
    const nav=api.getState()?.navigation;
    // A synthetic brake during a reload would cancel the driver's Odin1 lease.
    return nav?.enabled&&nav.seat===api.getSeat()?blank:halt;
  }
  function fail(t){
    stopWorker();
    if(remote){
      remote.failed=true;
      t='刷写程序未运行，已制动。请回滚或重新刷写。';
    }
    api.send('input',safeStop());if(dialog.open)info.textContent=t;else api.toast(t);
  }
  $('programBtn').onclick=()=>{
    api.release();
    const state=api.getState();
    const chassis=seatChassis(state,api.getSeat());
    $('driveVehicleName').textContent=vehicleName(state,api.getSeat())+' ›';
    const flash=state.flash?.[api.getSeat()],room=mode.querySelector('[value="room"]');
    room.hidden=!flash?.controller;
    room.textContent=room.hidden?'本席刷写程序':'r'+flash.revision+' · '+flash.name;
    mode.value=remote?'room':'manual';mode.onchange();
    dialog.showModal();
    info.textContent=remote?'本机可切换到标准驾驶。要清除房间程序并恢复默认参数，请点「本席车辆」并重新刷写当前车型。':
      chassis?.controller?'当前底盘由 '+chassis.controller+' 驱动四轮。这里的程序可以调整键盘输入。按 M 查看轮端数据。':'C++ 模块只处理本席的移动指令。打开选座或场地菜单、失焦或换座会退出本机程序。';
  };
  mode.onchange=()=>{$('driveFile').hidden=mode.value!=='custom'};
  dialog.onclose=()=>{if(!ready&&!remote)stop()};
  function prepare(bytes,label,fromRoom=false){
    if(fromRoom)stopWorker();else stop();
    const w=new Worker('/drive-worker.js');worker=w;
    const ticket=epoch;
    return new Promise((resolve,reject)=>{
      abort=()=>reject(Error('程序已停止，请重新应用。'));
      const bad=text=>{
        if(w!==worker)return;
        if(ready){fail(text);return}
        abort=null;stopWorker();reject(Error(text));
      };
      timer=setTimeout(()=>bad('程序初始化超时，已回到手动驾驶'),2500);
      w.onerror=()=>bad('控制程序未能启动，已回到手动驾驶');
      w.onmessage=({data})=>{
        if(worker!==w)return;
        clearTimeout(timer);busy=false;
        if(data.error){bad('模块接口或输出无效，已回到手动驾驶');return}
        if(data.ready){
          abort=null;
          resolve(()=>{
            if(ticket!==epoch||worker!==w)return false;
            ready=true;controllerName=label;apply.disabled=false;
            $('programBtn').dataset.on='1';$('programBtn').title=label;return true;
          });
        }else if(signature===data.signature)output=data.output;
      };
      w.postMessage({module:bytes},[bytes]);
    });
  }
  async function loadFlash(seat,flash){
    const token=remote={request:new AbortController(),failed:false};
    const path='/api/flash/controller/'+seat+'?revision='+flash.revision;
    const timer=setTimeout(()=>token.request.abort(),8000);
    try{
      const res=await fetch(url(path),{cache:'no-store',redirect:'error',signal:token.request.signal});
      if(!res.ok)throw Error();
      const bytes=await res.arrayBuffer();
      if(bytes.byteLength>262144)throw Error();
      // Plain HTTP LAN origins may lack Web Crypto. The server also checks
      // the exact revision on the authenticated controller request.
      if(crypto.subtle){
        const hash=new Uint8Array(await crypto.subtle.digest('SHA-256',bytes));
        if(Array.from(hash,n=>n.toString(16).padStart(2,'0')).join('')!==flash.controller)throw Error();
      }
      if(remote!==token)return;
      const activate=await prepare(bytes,'r'+flash.revision+' · '+flash.name,true);
      if(remote===token&&!activate())throw Error();
    }catch{if(remote===token)fail()}
    finally{clearTimeout(timer)}
  }
  function syncFlash(){
    const state=api.getState(),seat=api.getSeat();
    const flash=state.mode==='replay'?null:state.flash?.[seat];
    const next=flash?[seat,flash.revision,flash.controller].join('/'):null;
    if(subscription===next)return;
    subscription=next;
    // A local vehicle edit clears the old binding while its new local
    // Worker may already be waiting for this packet's acknowledgement.
    if(!flash&&!remote)return;
    stop();
    if(seat>=0)api.send('input',safeStop());
    if(flash?.controller)loadFlash(seat,flash);
  }
  function flashState(){
    return !remote?'local':remote.failed?'failed':ready?'ready':'loading';
  }
  apply.onclick=async()=>{
    if(mode.value==='room'){
      subscription=null;syncFlash();dialog.close();return;
    }
    if(mode.value==='manual'){stop();dialog.close();api.toast('已切换到标准驾驶');return}
    if(!api.isActive()){info.textContent='请先选择驾驶席并开始训练。';return}
    const file=$('driveFile').files[0],which=mode.value,ticket=epoch;
    const seat=api.getSeat(),key=modelKey(seatProfile(api.getState(),seat));
    if(which==='custom'&&(!file||file.size>262144)){info.textContent='请选择不超过 256 KiB 的 .wasm 文件。';return}
    apply.disabled=true;info.textContent='正在验证并加载控制程序…';
    try{
      // Local overrides also compete with other tabs and engineering tools.
      // Preserve the active room binding if someone else owns the model.
      await api.acquire(key);
    }catch(e){info.textContent=e.message;apply.disabled=false;return}
    try{
      const bytes=which==='custom'?await file.arrayBuffer():await (await fetch('/'+which+'.wasm')).arrayBuffer();
      if(ticket!==epoch||!dialog.open||seat!==api.getSeat()){apply.disabled=false;return}
      const label=({team:'队内 C++',comfort:'低速 C++',custom:'自定义 C++'})[which];
      const activate=await prepare(bytes,label);
      if(!dialog.open||!api.isActive()||!activate()){stop();return}
      dialog.close();api.toast('已启用 '+label);
    }catch(e){if(dialog.open&&!remote)fail(e.message||'无法读取模块。')}
  };
  function control(raw,force){
    if(remote&&!ready)return raw.brake?halt:safeStop();
    if(!ready||force)return raw;
    // The turret fields are not part of the drive program, so they pass through.
    const turret={frame:raw.frame,yaw:raw.yaw||0,pitch:raw.pitch||0,
      yaw_step:raw.yaw_step,pitch_step:raw.pitch_step,posture:raw.posture??null};
    const car=api.getState()?.cars[api.getSeat()];if(!car)return {...halt,...turret};
    const state=api.getState(),seat=api.getSeat(),profile=state.vehicles?.[seat];
    const type=seatProfile(state,seat),velocity=type==='cross'||type==='sentry'||!!car.drive?.arm;
    const limits=state.flash?.[seat]?.limits??(profile?[profile.max_linear_mps,profile.max_angular_radps]:
      type==='sentry'?[1.8,2.4]:car.drive?.arm?[1.6,2.2]:[.9,1.2]);
    const now=performance.now(),dt=last?Math.max(.001,Math.min(.12,(now-last)/1000)):inputIntervalMs/1000;
    const idle=!(raw.f||raw.l||raw.r),sig=[Math.sign(raw.f),Math.sign(raw.l),Math.sign(raw.r),raw.brake].join('/');
    if(sig!==signature){signature=sig;output=null}
    if(!busy){
      busy=true;last=now;
      worker.postMessage({signature,limits,velocity,args:[dt,car.v,car.w,raw.f,raw.l,raw.r,+raw.boost,+(raw.brake||idle)]});
      timer=setTimeout(()=>fail('程序响应超时，已回到手动驾驶'),240);
    }
    const shot={feed:!!raw.feed,fire:!!raw.fire,...turret};
    if(velocity)shot.velocity=true;
    if(raw.brake)return {...halt,...shot};
    return {...(idle?blank:output||blank),...shot};
  }
  return {stop,disconnect,release,syncFlash,flashState,control,prepare,controller:()=>controllerName};
}
async function depthFrame(r){
  const packet=JSON.parse(r.headers.get('X-RM-Depth'));
  if(packet?.schema!=='rm.depth.v1'||packet.width!==240||packet.height!==180)throw Error('bad dimensions');
  const data=new DataView(await r.arrayBuffer());
  if(data.byteLength!==2*packet.rays)throw Error('incomplete depth grid');
  const range=new Uint16Array(packet.rays);
  for(let i=0;i<range.length;i++)range[i]=data.getUint16(2*i,true);
  packet.range_mm=range;
  return packet;
}
function points(s,step=1){
  if(s.xyz)return s.xyz;
  const xyz=[],radians=Math.PI/180;
  for(let y=0;y<s.height;y+=step){
    const el=(s.bottom_deg+s.vfov*(1-(y+.5)/s.height))*radians;
    const ce=Math.cos(el),se=Math.sin(el);
    for(let x=0;x<s.width;x+=step){
      const d=s.range_mm[y*s.width+x]/1000;if(!d)continue;
      const az=s.hfov*(.5-(x+.5)/s.width)*radians;
      xyz.push(d*ce*Math.cos(az),d*ce*Math.sin(az),d*se);
    }
  }
  return xyz;
}
function cloudPlot(canvas,cloud){
  const c=canvas.getContext('2d'),w=canvas.width,h=canvas.height;
  const full=cloud.profile==='mid360',ox=w/2,oy=h*(full ? .5 : .91),u=h/(full?18:10);
  c.fillStyle='#071521';c.fillRect(0,0,w,h);
  c.strokeStyle='#214459';c.lineWidth=1;c.font='14px monospace';c.fillStyle='#8ab2c3';
  for(let d=2;d<=16;d+=2){
    c.beginPath();c.arc(ox,oy,u*d,0,2*Math.PI);c.stroke();
    if(oy-u*d>14)c.fillText(d+' m',ox+7,oy-u*d-4);
  }
  c.beginPath();c.moveTo(ox,0);c.lineTo(ox,h);c.moveTo(0,oy);c.lineTo(w,oy);c.stroke();
  const xyz=points(cloud,3);
  for(let i=0;i<xyz.length;i+=3){
    const x=xyz[i],y=xyz[i+1],z=xyz[i+2];
    c.fillStyle=z<-.17?'#359bc2':z<.5?'#56ebda':'#ffc875';
    c.fillRect(ox-y*u-1.6,oy-x*u-1.6,3.3,3.3);
  }
  c.fillStyle='#fff';c.beginPath();c.moveTo(ox,oy-10);c.lineTo(ox-7,oy+8);c.lineTo(ox+7,oy+8);c.fill();
}
function sensors(api,url){
  const card=document.createElement('aside');card.id='instruments';card.hidden=true;
  card.innerHTML=`<div class="instrument-head">
    <button data-page="cloud" aria-pressed="true">点云</button>
    <button data-page="vision">相机</button>
    <button data-page="score">控区</button>
    <button id="closeLab" aria-label="关闭面板">${closeIcon}</button>
  </div>
  <section id="cloud">
    <select id="laser" aria-label="激光雷达"></select>
    <label id="fineChoice">完整网格 · 240 × 180 <input id="fullDepth" type="checkbox" checked></label>
    <canvas id="scan" width="480" height="248" aria-label="传感器俯视，前方朝上"></canvas>
    <div class="fine" id="scanMount" hidden></div>
    <div id="cloudInfo" class="readout">等待场地点云</div>
    <div class="fine" id="inertial"></div>
    <button class="export" id="cloudFile" disabled>导出本帧 JSON</button>
  </section>
  <section id="vision" hidden>
    <select id="lens" aria-label="相机"></select>
    <canvas id="pixels" aria-label="相机原始预览"></canvas>
    <div class="readout" id="visionInfo">等待图像</div>
    <select id="chart" aria-label="标定方式"><option value="test">自检 · 随车标定板</option><option value="fixed">在此处固定标定板</option><option value="none">仅场地画面</option></select>
    <label>曝光<input id="exposure" type="range" min="0" max="3" step=".1" value="1"></label>
    <label>噪声<input id="noise" type="range" min="0" max="10" step=".2" value="1"></label>
    <div class="pair"><button class="export" id="pixelFile">预览 PNG</button>
    <button class="export" id="fullFile">原尺寸 PNG</button></div>
  </section>
  <section id="score" hidden>
    <div class="readout" id="pointsType"></div>
    <div class="adjust">红方 <b id="team0">—</b>蓝方 <b id="team1">—</b></div>
    <p class="fine" id="pointsRule"></p>
    <div id="history"></div>
    <div id="contactLog" class="readout" hidden style="white-space:pre-wrap"></div>
    <div class="audit">
      <div class="readout">判分记录对照</div>
      <div class="fine" id="auditText"></div><div id="auditNow"></div>
      <input type="file" id="auditFile" accept=".json,application/json" hidden>
      <div class="pair"><button class="export" id="auditPick">导入 JSON</button><button disabled class="export" id="auditOut">导出差异</button></div>
    </div>
  </section>`;
  document.body.append(card);
  const compare=comparePanel(api,url,save);
  const head=$('sensorsBtn'),chart=$('chart'),laser=$('laser'),lens=$('lens');
  let current='cloud',camera=null,last=0,pending=false,cloud=null,signature='',version=0;
  const full=$('fullDepth');
  let nextScan=0,measure=0,total=0,rate='',packs=[];
  const pack=()=>packs.find(p=>p.id===laser.value);
  const selectPack=()=>{$('fineChoice').hidden=!pack()?.native_grid};
  options(lens,cameraProfiles);
  let external=null, lensRequest=0;
  const preset=()=>external && lens.value===external.id ? external : lens.value;
  async function refreshLens(seat){
    const ticket=++lensRequest;
    let next=null;
    try{
      const response=await fetch(url('/api/camera-profile?seat='+seat),{cache:'no-store'});
      if(response.ok)next=await response.json();
    }catch{ /* The bundled presets still work offline. */ }
    if(ticket!==lensRequest)return;
    const selected=lens.value;
    external=next;
    const presets=next?[...cameraProfiles,next]:cameraProfiles;
    options(lens,presets);
    if(presets.some(p=>p.id===selected))lens.value=selected;
    else if(selected==='hikvision')api.toast('外部相机配置不可用，已恢复默认预览');
  }
  function reset(){
    version++;last=nextScan=measure=total=0;rate='';cloud=null;
    selectPack();$('cloudFile').disabled=true;$('scanMount').hidden=true;
    $('cloudInfo').textContent='等待场地点云';$('inertial').textContent='';
    $('scan').getContext('2d').clearRect(0,0,480,248);
    camera?.dispose();camera=null;
  }
  function close(){
    reset();signature='';card.hidden=true;document.body.classList.remove('inspecting');
    head.setAttribute('aria-expanded','false');
  }
  $('closeLab').onclick=close;
  head.onclick=async()=>{
    if(!card.hidden){close();return}
    card.hidden=false;document.body.classList.add('inspecting');
    head.setAttribute('aria-expanded','true');
    if(!laser.options.length){
      try{
        const res=await fetch(url('/api/profiles'));
        if(!res.ok)throw Error();
        packs=await res.json();options(laser,packs);laser.value='odin1';selectPack();
      }catch{$('cloudInfo').textContent='雷达配置获取失败，关闭后重试'}
    }
  };
  document.addEventListener('keydown',e=>{if(e.code==='Escape'&&!document.querySelector('dialog[open]'))close()});
  for(const b of card.querySelectorAll('button[data-page]'))b.onclick=()=>{
    current=b.dataset.page;reset();
    for(const item of card.querySelectorAll('[data-page]'))item.setAttribute('aria-pressed',item===b);
    for(const el of card.querySelectorAll('section'))el.hidden=el.id!==current;
    card.scrollTop=0;b.blur();
  };
  for(const el of [laser,lens,chart,full])el.onchange=()=>{reset();el.blur()};
  for(const el of card.querySelectorAll('input[type=range]'))el.onchange=()=>el.blur();
  $('cloudFile').onclick=()=>{
    if(!cloud)return;
    const frame=cloud.range_mm?{...cloud,range_mm:Array.from(cloud.range_mm),xyz:points(cloud).map(v=>Math.round(v*1e5)/1e5)}:cloud;
    save(URL.createObjectURL(new Blob([JSON.stringify(frame)],{type:'application/json'})),cloud.profile+'-'+cloud.t+'.json');
  };
  $('pixelFile').onclick=()=>$('pixels').toBlob(b=>{if(b)save(URL.createObjectURL(b),lens.value+'.png')});
  $('fullFile').onclick=()=>{
    if(!camera)return;
    api.release();
    const active=camera, seat=api.getFocus(), name=lens.value;
    const btn=$('fullFile');btn.disabled=true;
    try{
      const result=active.frame(seat,preset(),chart.value==='test'?true:chart.value==='fixed'?'fixed':false,
        {exposure:+$('exposure').value,noise:+$('noise').value,distortion:1,native:true});
      if(!result)throw Error();
      $('pixels').toBlob(b=>{
        btn.disabled=false;
        if(b)save(URL.createObjectURL(b),name+'-'+result.width+'x'+result.height+'.png');
        else api.toast('图像导出失败');
      });
    }catch{btn.disabled=false;api.toast('设备无法导出原尺寸图像');reset()}
  };
  async function scan(seat,ticket){
    pending=true;
    try{
      const native=!!pack()?.native_grid&&full.checked;
      const endpoint=native?'/api/depth':'/api/lidar';
      const r=await fetch(url(endpoint+'?seat='+seat+'&profile='+encodeURIComponent(laser.value)));
      if(!r.ok)throw Error();
      const sample=native?await depthFrame(r):await r.json();
      if(ticket!==version||sample.field!==api.getState()?.field||seat!==api.getFocus())return;
      cloud=sample;cloudPlot($('scan'),sample);
      const yaw=seatChassis(api.getState(),seat)?.odin1?.rpy_deg?.[2];
      $('scanMount').hidden=sample.profile!=='odin1'||!Number.isFinite(yaw);
      if(!$('scanMount').hidden)$('scanMount').textContent=
        '静态场地预览 · 雷达前方朝上，安装偏航 '+yaw.toFixed(1)+'°（相对车头）';
      const now=performance.now();
      if(!measure)measure=now;else total++;
      if(now-measure>=1000){rate=' · '+(total*1000/(now-measure)).toFixed(1)+' Hz';measure=now;total=0}
      $('cloudInfo').textContent=sample.count+' / '+sample.rays+' 点 · '+sample.t.toFixed(2)+' s'+rate;
      $('cloudFile').disabled=false;
      const imu=sample.imu;
      $('inertial').textContent=imu?'IMU · '+Math.hypot(...imu.accel).toFixed(2)+' m/s²  ·  '+imu.gyro[2].toFixed(2)+' rad/s':'旧录像没有惯性数据';
    }catch{if(version===ticket)$('cloudInfo').textContent='采样中断，重试中…'}
    finally{pending=false}
  }
  function draw(now){
    if(card.hidden||document.hidden)return;
    const s=api.getState(),seat=api.getFocus(),key=[s.field,seatProfile(s,seat),s.mode,seat].join('/');
    if(signature!==key){reset();signature=key;refreshLens(seat)}
    if(current==='cloud'){
      if(laser.value&&!pending&&now>=nextScan){
        const dt=1000/(pack()?.hz||10);
        nextScan=Math.max(nextScan+dt,now+dt*.72);
        scan(seat,version);
      }
      return;
    }
    if(now-last<(current==='vision'?220:130))return;
    last=now;
    if(current==='vision'){
      try{
        camera??=new CameraLab(api.arena,$('pixels'));
        const board=chart.value==='test'?true:chart.value==='fixed'?'fixed':false;
        const result=camera.frame(seat,preset(),board,{exposure:+$('exposure').value,noise:+$('noise').value,distortion:1});
        if(result)$('visionInfo').textContent=result.width+'×'+result.height+' · '+(result.id==null?'未检出标记':'标记 ID '+result.id);
      }catch(e){close();api.toast('相机预览不可用');console.error(e)}
    }else{
      compare(s);
      for(const i of [0,1])$('team'+i).textContent=numberText(s,i);
      $('pointsType').textContent=metric(s);
      const match=s.referee?.attack;
      $('pointsRule').textContent=s.legacy?'旧版录像仅展示行驶轨迹。':
        match&&s.field==='ul1'?'首次扣血时间用于同血量判定。双方满血时比较总发弹量及首次发弹时间。':
        !s.zones.length?'本场地暂无控制度结算。':
        s.free?'自由训练不扣控制度。多区同时控制时，分别累加各区持有时间。':
        '进度满 5 占领。每控制一区，每秒扣对方 1 点控制度。双方争夺时进度暂停。'+
          (match?'每次战亡扣己方 10 点。':'仅模拟控区。');
      if(match)$('pointsRule').textContent+=' 红 / 蓝攻击伤害 '+match.join(' / ')+
        '，剩余血量 '+s.referee.hp.join(' / ')+(s.field==='ul1'?'，发弹量 '+s.referee.shots.join(' / '):'');
      $('history').textContent=s.zones.map(z=>z.name+'　'+teamOf(z.owner)+'　'+progress(z)).join('\n');
      card.querySelector('.audit').hidden=s.scores[0]==null;
      $('contactLog').hidden=!s.ball;
      if(s.ball)$('contactLog').textContent='荧光运动球接触记录\n'+
        (s.ball.events.slice(-5).reverse().map(e=>e.t.toFixed(2)+' s　'+e.other).join('\n')||'等待接触');
    }
  }
  return {draw};
}
export function mountLab(api){
  const url=api.roomUrl;
  const driving=programs(api,url);
  const vehicles=mountVehicles(api,driving,panel);
  return {...sensors(api,url),...driving,vehicleTick:vehicles.tick,error:vehicles.error};
}
