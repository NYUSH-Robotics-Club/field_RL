// Local vehicle files stay on this desktop. Room-wide CAD upload is an
// explicit, separate action that includes the optional controller.
const $=id=>document.getElementById(id);
export function roomKey(loc=location){
  const hash=loc.hash.slice(1);
  return new URLSearchParams(hash).get('key')||new URLSearchParams(loc.search).get('key')||
    (hash&&!hash.includes('=')?hash:null);
}
// Only route the room selector and key. Never propagate arbitrary page parameters.
export function roomQuery(loc=location){
  const result=new URLSearchParams(),room=new URLSearchParams(loc.search).get('room'),key=roomKey(loc);
  if(room)result.set('room',room);
  if(key)result.set('key',key);
  return result.toString()?'?'+result:'';
}
export const modelKey=profile=>profile.startsWith('custom:')?profile:'profile:'+profile;
export const profileNames={sample:'标准样车',heavy:'重装',cross:'过洞步兵',sentry:'哨兵',mixed:'混编战队'};
export const customProfile=profile=>profile?.startsWith('custom:')??false;
export function profileName(s,profile){
  return profileNames[profile]||s?.chassisByProfile?.[profile]?.name||profile;
}
export function seatProfile(s,seat){
  return s?.cars?.[seat]?.profile??s?.seatProfiles?.[seat]??s?.profile;
}
export function seatChassis(s,seat){
  const profile=seatProfile(s,seat);
  if(customProfile(profile))return s?.chassisByProfile?.[profile]??null;
  if(profile==='heavy')return s?.chassisByProfile?.heavy??(s?.profile==='heavy'?s.chassis:null);
  if(profile!=='sentry'&&profile!=='cross')return null;
  return s?.chassisByProfile?.[profile]??s?.chassis;
}
export function vehicleMass(s,seat){
  const chassis=seatChassis(s,seat),frame=s.vehicles?.[seat]?.chassis_mass_kg;
  if(chassis?.arm&&frame!=null)return frame;
  const delta=frame!=null&&chassis?.frame_mass_kg!=null?frame-chassis.frame_mass_kg:0;
  return chassis?.total_mass_kg!=null?chassis.total_mass_kg+delta:chassis?.mass_kg;
}
export function vehicleName(s,seat){
  const profile=seatProfile(s,seat);
  if(customProfile(profile))return profileName(s,profile);
  return s?.vehicles?.[seat]?.name||seatChassis(s,seat)?.name||profileNames[profile]||profileNames.sample;
}

// Keep the CAD order. Steering is displacement from each tire's own rest angle.
const corners=['右前','左前','左后','右后'];
export function wheelReadings(drive,i,steer=i%2){
  const read=(key,scale)=>{
    const v=drive?.[key]?.[i];
    if(!Number.isFinite(v))return '—';
    const text=(v*scale).toFixed(1);
    return text==='-0.0'?'0.0':text;
  };
  return [read('rpm',1),steer?read('steer',180/Math.PI):'固定',read('travel',1000)];
}
const clampLabels={workbench:'刚性工作台',wrist:'腕部净空或限位',floor:'地面',chassis:'车体',transfer_clearance:'搬运净空',
  stow_approach:'装配区',dock_approach:'安装面',reach:'臂展'};
export function heavyHint(car){
  const arm=car?.drive?.arm,r=car?.referee;
  if(!arm||r?.dead)return '';
  if(arm.drive_locked)return arm.arm_homing?'机械臂归位中':arm.control_mode==='vr_arm'?'VR 控臂模式 · 发射已锁定':'自动装拆中';
  if(!arm.head_mounted)return arm.hint||'未装头：请先在装配区按 H 装头';
  if(r?.ammo===0&&r.role==='heavy')return '弹量 0：在补给区按 J 兑换 42 mm 弹丸，或切换自由训练';
  return '';
}
export function heavyStatus(car){
  const {arm,launcher,gimbal}=car.drive,vr=arm.vr;
  const link=vr?.tracking_lost?'追踪丢失保护':vr?.clutch?'离合器激活':vr?.connected?'已连接':'未连接';
  const workspace=arm.workspace_clamped?'越界限幅 · '+(clampLabels[arm.clamp_reason]??'工作区'):'工作区内';
  const latch=arm.head_mounted?'已锁紧装头':arm.holding_head?'夹持中':'未锁紧';
  const r=car.referee;
  const gate=!arm.head_mounted?'未装头禁射':!gimbal?.shooter_allowed||r?.dead?'禁射':
    r?.locked?'裁判锁定':!launcher?.ammo?'无弹':'已解锁';
  return {vr:(arm.control_mode==='vr_arm'?'VR 控臂':'键鼠控车')+' · '+link+' · '+workspace,latch,module:launcher?'42 mm · '+gate:'未安装发射机构'};
}

export function dockSummary(load){
  if(!load||load.status==='UNMOUNTED')return '结合部 · 未接合';
  if(load.status==='MISALIGNED')return '结合部 · 对位超差，保持夹持';
  const n=v=>v.toFixed(1);
  if(load.status==='CARRYING')return '夹持 '+n(load.grip_n)+' N · 力矩 '+n(load.grip_nm)+' N·m';
  const state=load.status==='HIGH_LOAD'?'结合部高载':'结合部';
  return state+' 轴向'+n(load.axial_n)+'N 剪切'+n(load.shear_n)+'N 弯矩'+
    n(load.bending_nm)+'N·m 峰值'+n(load.peak_bending_nm);
}

function sentryTelemetry(api){
  const root=$('sentryDrive'),panel=$('sentryPanel'),toggle=$('sentryToggle');
  const rows=corners.map((corner,i)=>{
    const row=$('sentryWheels').tBodies[0].insertRow();
    row.innerHTML='<th scope="row">'+corner+' <small>'+(i%2?'舵轮':'全向')+'</small></th>';
    return [row.insertCell(),row.insertCell(),row.insertCell()];
  });
  let combatLine=document.getElementById('sentryCombat');
  if(!combatLine){
    combatLine=document.createElement('p');
    combatLine.id='sentryCombat';
    combatLine.style.cssText='margin:6px 0 0;font-size:12px;color:#b8c7d9;line-height:1.45;white-space:pre-line';
    panel.append(combatLine);
  }
  function update(s){
    const profile=seatProfile(s,api.getFocus()),custom=customProfile(profile);
    const heavy=profile==='heavy'&&!!seatChassis(s,api.getFocus())?.arm;
    root.hidden=profile!=='sentry'&&!custom&&!heavy;
    if(root.hidden&&!panel.hidden)expand(false);
    if(root.hidden||panel.hidden)return;
    const car=s.cars[api.getFocus()],chassis=seatChassis(s,api.getFocus());
    const tuning=s.vehicles?.[api.getFocus()];
    const mass=custom&&tuning?chassis.wheels.reduce((kg,w)=>kg+w.mass_kg,tuning.chassis_mass_kg):
      vehicleMass(s,api.getFocus());
    const text=Number.isFinite(mass)?'整车 '+mass.toFixed(2)+' kg':'';
    if($('sentryMass').textContent!==text)$('sentryMass').textContent=text;
    rows.forEach((cells,i)=>{
      const steer=heavy?false:custom?chassis.wheels[i].steer:i%2;
      const type=heavy?'麦轮':steer?'舵轮':custom?'固定':'全向';
      const label=cells[0].parentElement.querySelector('small');
      if(label.textContent!==type)label.textContent=type;
      wheelReadings(car?.drive,i,steer).forEach((value,j)=>{
        if(cells[j].textContent!==value)cells[j].textContent=value;
      });
    });
    const r=car?.referee,l=car?.drive?.launcher,j=car?.drive?.gimbal?.joints;
    const angle=v=>Number.isFinite(v)?(v*180/Math.PI).toFixed(1).replace(/^-0\.0$/,'0.0')+'°':'—';
    if(heavy&&car?.drive?.arm){
      const arm=car.drive.arm;
      const deg=Object.values(arm.joints).map(v=>Math.round(v*180/Math.PI)+'°');
      const status=heavyStatus(car);
      const pos=arm.ee_m?.map(v=>v.toFixed(3)).join('  ')??'—';
      const lines=[
        status.vr,
        '末端 XYZ  '+pos+' m',
        '基座 '+angle(arm.turntable_rad)+' · J1–J7  '+deg.join(' / '),
        (arm.gripper_closed?'夹爪闭合':'夹爪张开')+' · '+status.latch+(arm.dock_aligned?' · 已对准':''),
        dockSummary(car.drive.dock_load),
        status.module+(l?' · 弹量 '+l.ammo+'/'+l.ammo_max+' · 热量 '+r?.heat+'/'+r?.heat_max:''),
        ...(j?['云台 Y '+angle(j.yaw)+' / P '+angle(j.pitch)+' · 初速 '+Number(l?.launch_speed??0).toFixed(1)+' m/s']:[]),
        ...(arm.vr?.orientation?["滚转 ; ' "+angle(arm.wrist_roll_offset)+' · 腕俯仰 [ ] '+angle(arm.wrist_pitch_offset)+' · 偏航 , . '+angle(arm.tool_yaw_offset)]:[]),
        ...(arm.control_mode==='vr_arm'?['I 工作区 · L 点动 · 方向键 XY · PgUp/Dn Z',
          '1 取放点 · 2 安装面 · Enter 夹爪 · 0 归位']:['Y 切换 VR 控臂 · H 自动装拆'])
      ];
      const text=lines.join('\n');
      if(combatLine.textContent!==text)combatLine.textContent=text;
      combatLine.hidden=false;
    }else if(r&&l){
      const summary=`血量 ${r.hp}/${r.max} · 弹量 ${r.ammo}/${r.ammo_max} · 热量 ${r.heat}/${r.heat_max}\n`+
        `初速 ${Number(l.launch_speed||0).toFixed(1)} m/s · 云台 Y ${angle(j?.yaw)} / P ${angle(j?.pitch)}`;
      if(combatLine.textContent!==summary)combatLine.textContent=summary;
      combatLine.hidden=false;
    }else combatLine.hidden=true;
  }
  function expand(on){
    panel.hidden=!on;
    toggle.setAttribute('aria-expanded',String(on));
    if(on)update(api.getState());
  }
  toggle.onclick=()=>expand(panel.hidden);
  window.addEventListener('keydown',e=>{
    if(e.code!=='KeyM'||e.repeat||e.altKey||e.ctrlKey||e.metaKey||root.hidden||
       e.target.closest?.('input,textarea,select')||document.querySelector('dialog[open],body.operating,.menu:not([hidden])'))return;
    e.preventDefault();toggle.click();
  });
  return {update,expand};
}

function glbData(file){
  return new Promise((resolve,reject)=>{
    const reader=new FileReader();
    reader.onload=()=>resolve(reader.result.split(',')[1]);
    reader.onerror=()=>reject(Error('无法读取 model.glb'));
    reader.readAsDataURL(file);
  });
}

async function robotPackage(files){
  const parts=new Map([...files].map(f=>[f.name,f]));
  if(parts.size!==files.length||[...parts.keys()].some(name=>
    !['model.json','model.glb','controller.rmcar.json','validation.json'].includes(name)))
    throw Error('请只选一个导入目录里的模型和程序文件。');
  const glb=parts.get('model.glb'),model=parts.get('model.json'),program=parts.get('controller.rmcar.json');
  if(!glb||!model)throw Error('请同时选择 model.json 和 model.glb。');
  if(glb.size>16*1024*1024||model.size>1024*1024||program?.size>400*1024)
    throw Error('文件过大，请简化模型后重新导入。GLB 上限 16 MiB。');
  const robot={model:JSON.parse(await model.text()),glb:await glbData(glb)};
  if(program)robot.controller=JSON.parse(await program.text());
  return robot;
}

function mountRobots(api,panel){
  const dialog=panel('robotDialog','刷写、调参与回滚',`
    <label>目标席位<select id="robotTarget"></select></label>
    <details><summary>机械调参</summary>
      <form id="robotTuning">
        <label>车身质量 kg<input name="chassis_mass_kg"></label>
        <label>单角刚度 N/m<input name="spring_n_per_m"></label>
        <label>单角阻尼 N·s/m<input name="damping_ns_per_m"></label>
        <label>限速 m/s<input name="max_linear_mps"></label>
        <label>角速度上限 rad/s<input name="max_angular_radps"></label>
        <label>线加速度 m/s²<input name="linear_accel_mps2"></label>
        <label>角加速度 rad/s²<input name="angular_accel_radps2"></label>
        <label>单轮力矩上限 N·m<input name="wheel_torque_nm"></label>
        <button class="primary" id="robotTune">应用调参</button>
      </form>
    </details>
    <p id="robotCurrent"></p>
    <label>车型或程序<select id="robotSelect"></select></label>
    <section id="robotUpload">
      <p>选择一个 .rmcar.json 组合包，或同时选中导入器生成的 model.json、model.glb 和绑定的 controller.rmcar.json（如有）。</p>
      <input id="robotFiles" type="file" multiple accept=".json,.glb" aria-label="CAD 模型和程序文件">
    </section>
    <p>上传的模型会保存在服务器。更换车型将重开本局并保留驾驶席。刷写和调参将锁定目标车型。</p>
    <output id="robotStatus" role="status"></output>
    <div class="pair"><button id="robotRollback">回滚</button><button class="primary" id="robotApply">刷写到目标席位</button></div>`);
  const select=$('robotSelect'),files=$('robotFiles'),status=$('robotStatus');
  const target=$('robotTarget'),form=$('robotTuning'),inputs=[...form.querySelectorAll('input')];
  for(const el of inputs){el.type='number';el.step='any';el.required=true}
  let seat,turn=0,busy=false,revision,round,snapshot;
  select.onchange=()=>{$('robotUpload').hidden=!!select.value;status.textContent=''};
  const editable=s=>s?.ready&&s.mode==='drive'&&!s.loading;
  function lock(value){
    busy=value;
    for(const el of dialog.querySelectorAll('button,input,select'))el.disabled=value;
    $('robotTune').disabled=value||!snapshot?.[seat];
  }
  function showTarget(){
    seat=Number(target.value);
    const s=api.getState(),profile=seatProfile(s,seat);
    const key=profile&&modelKey(profile),lease=s?.debugLocks?.find(item=>item.model_key===key);
    $('robotCurrent').textContent=(key||'')+' · r'+(s?.flash?.[seat]?.revision??0)+
      (lease?' · 调试中 '+lease.debugger_id:'');
    for(const el of inputs)el.value=snapshot?.[seat]?.tuning[el.name]??'';
    lock(false);
  }
  target.onchange=()=>{status.textContent='';showTarget()};
  async function open(){
    api.menus();api.release();
    const s=api.getState();
    if(!editable(s)){api.toast('请等待房间就绪，并先结束录制或回放。');return}
    const ticket=++turn;
    round=s.roundId;revision=s.vehicleRev??{};snapshot=null;
    target.replaceChildren(...s.cars.map(c=>new Option(
      (c.team?'蓝':'红')+'方 '+String(c.i%(s.cars.length/2)+1).padStart(2,'0')+' · '+vehicleName(s,c.i)+' · 席位 '+c.i,c.i)));
    target.value=api.getSeat()>=0?api.getSeat():api.getFocus();
    dialog.querySelector('details').open=false;
    files.value='';select.replaceChildren(new Option('上传模型或组合包',''));
    select.onchange();showTarget();dialog.showModal();
    try{
      const [catalog,flash]=await Promise.all([api.request('/api/robots'),api.request('/api/flash/status')]);
      if(turn!==ticket||busy)return;
      for(const item of catalog.robots)select.add(new Option(item.name+' · '+item.profile,item.profile));
      snapshot=flash.seats;showTarget();
    }catch{if(turn===ticket&&!busy)status.textContent='暂时无法读取目录与调参值，可直接上传。'}
  }
  async function change(){
    if(select.value)return {profile:select.value};
    const file=files.files[0];
    if(files.files.length===1&&file.name.endsWith('.rmcar.json')){
      if(file.size>400*1024)throw Error('控制包过大');
      return {bundle:JSON.parse(await file.text()),run_check:true};
    }
    return {robot:await robotPackage(files.files),run_check:true};
  }
  async function submit(action){
    if(busy)return;
    lock(true);status.textContent='正在校验并提交…';
    try{
      let data={};
      if(action==='flash')data=await change();
      if(action==='tune'){
        const tune={};
        for(const el of inputs){
          if(el.valueAsNumber!==snapshot[seat].tuning[el.name])tune[el.name]=el.valueAsNumber;
        }
        if(!Object.keys(tune).length)throw Error('请先修改至少一项参数。');
        data={tune};
      }
      const s=api.getState();
      if(!editable(s)||s.roundId!==round||s.vehicleRev?.[seat]!==revision[seat])
        throw Error('房间或席位版本已变更，请关闭后重新选择。');
      const targetProfile=data.profile??(data.robot?'custom:'+data.robot.model.id:seatProfile(s,seat));
      await api.request(action==='rollback'?'/api/flash/rollback':'/api/flash',
        {seat,model_key:modelKey(targetProfile),...data});
      dialog.close();
    }catch(e){status.textContent=e instanceof SyntaxError?'模型或控制包 JSON 无效。':e.message}
    finally{lock(false)}
  }
  dialog.oncancel=e=>{if(busy)e.preventDefault()};
  dialog.onclose=()=>{++turn;files.value=''};
  $('robotApply').onclick=()=>submit('flash');
  $('robotRollback').onclick=()=>submit('rollback');
  form.onsubmit=e=>{e.preventDefault();submit('tune')};
  $('robotEntry').onclick=open;
  return open;
}

export function mountVehicles(api,program,panel){
  const telemetry=sentryTelemetry(api);
  const robots=mountRobots(api,panel);
  const ui=panel('vehicleDialog','本席车辆',`
    <p>保持当前位置，更换本席底盘。其他车辆和本局计时不变。</p>
    <div class="choices">
      <button id="motionSample">轻型底盘</button>
      <button id="combinedSample">轻型车 + 队内 C++</button>
      <button id="cboardSample">C 板 · 离线示例</button>
      <button id="ethercatSample">EtherCAT · 离线示例</button>
      <button id="fileChoice">选择本地文件</button>
      <button id="defaultChoice">恢复全场默认车</button>
    </div>
    <input type="file" id="vehicleFile" accept=".json,application/json" hidden>
    <div id="vehicleStats"><b id="vehicleTitle"></b><span id="vehicleDetails"></span></div>
    <section id="controllerTest" hidden>
      <div><button id="controllerCheck">离线自检</button>
        <button id="exportCheck" disabled>下载 JSON 报告</button></div>
      <output id="checkResult" role="status"></output>
    </section>
    <p id="vehicleStatus" role="status"></p>
    <button class="primary" id="applyVehicle">应用到本席</button>
    <div class="choices" style="margin-top:9px"><a href="/profiles/import-example.json" download>下载参数示例</a>
    <a href="/profiles/demo.rmcar.json" download>下载组合包</a></div>`);
  const status=$('vehicleStatus'),apply=$('applyVehicle'),file=$('vehicleFile');
  let programName='',seat=-1, config, wasm, pending=null, run=0, busy=false;
  const check=$('controllerCheck'),download=$('exportCheck'),result=$('checkResult');
  let tester=null,timer,report;
  const buttons=Array.from(ui.querySelectorAll('.choices button'));
  const message=(txt,err=false)=>{status.textContent=txt;status.classList.toggle('error',err)};
  function select(btn){for(const b of buttons)b.setAttribute('aria-pressed',b===btn)}
  function lock(value){
    busy=value;
    const locked=busy||!!tester;
    for(const b of buttons)b.disabled=locked;
    file.disabled=locked;apply.disabled=locked||config===undefined;
    $('controllerTest').hidden=!wasm;
    check.disabled=locked||!wasm;download.disabled=locked||!report;
  }
  function clearCheck(){
    clearTimeout(timer);tester?.terminate();tester=null;report=null;
    result.textContent='128 组键位与制动测试，使用合成反馈，不接入场地。';
    delete result.dataset.status;
  }
  check.onclick=()=>{
    if(busy||tester||!wasm)return;
    clearCheck();
    result.textContent='正在独立运行控制器…';
    const limits=[config.max_linear_mps??.9,config.max_angular_radps??1.2];
    const info={schema:'rm.drive-check.v1',vehicle:config.name||'自定义底盘',
      max_linear_mps:limits[0],max_angular_radps:limits[1]};
    const errors={limits:'速度上限无效',imports:'拒绝含外部依赖的模块',module:'模块格式无效',
      abi:'接口不符合 RM Drive v1',exception:'初始化异常',timeout:'运行超时，已终止自检',worker:'无法运行自检线程'};
    function finish(data){
      clearCheck();report={...info,...data};lock(false);
      message(data.status==='passed'?'自检完成，尚未更换车辆或程序。':'建议先查看报告，检查组合包后再应用。',data.status!=='passed');
      result.dataset.status=data.status;
      const c=data.counts;
      result.textContent=c?
        (data.failed?'发现异常 · '+data.failed+' / 256 项':'通过 · 128 组键位和 128 组制动')+
        '\n制动未归零 '+c.brake+'　非有限值 '+c.nonFinite+'　执行异常 '+c.exceptions+
        '\n平移超限 '+c.overLinear+'　转向超限 '+c.overAngular:
        errors[data.status];
    }
    try{
      const worker=tester=new Worker('/drive-worker.js');
      const complete=data=>{if(worker===tester)finish(data)};
      worker.onmessage=({data})=>complete(data);
      worker.onerror=worker.onmessageerror=()=>complete({status:'worker'});
      timer=setTimeout(()=>complete({status:'timeout'}),3500);
      lock(false);
      const module=wasm.slice(0);
      worker.postMessage({check:true,module,limits},[module]);
    }catch{finish({status:'worker'})}
  };
  download.onclick=()=>{
    if(!report)return;
    const a=document.createElement('a');
    a.href=URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'}));
    a.download='controller-check.json';document.body.append(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(a.href),30000);
  };
  function describe(value,programName){
    const label=seatProfile(api.getState(),seat)==='heavy'?'重装':'标准样车';
    $('vehicleTitle').textContent=value?.name||(value?'自定义底盘':label);
    $('vehicleDetails').textContent=value?
      '车身 '+value.chassis_mass_kg+' kg　弹簧 '+value.spring_n_per_m+' N/m　阻尼 '+value.damping_ns_per_m+' N·s/m\n'+
      '平移上限 '+(value.max_linear_mps??.9)+' m/s　转向上限 '+(value.max_angular_radps??1.2)+' rad/s\n'+programName:
      '沿用场地的基础底盘与标准键盘驾驶。';
  }
  function invalidate(err){
    config=undefined;wasm=null;lock(false);message(err,true);
    $('vehicleTitle').textContent='无法载入';$('vehicleDetails').textContent='请检查文件后重新选择。';
  }
  function decode(data){
    const combined=data?.schema==='rm.car.v1', def=combined?data.vehicle:data;
    if(!def||typeof def!=='object'||Array.isArray(def)||!['chassis_mass_kg','spring_n_per_m','damping_ns_per_m'].every(k=>Number.isFinite(def[k])))
      throw Error('需要底盘运动 JSON 或含有车辆与控制器的 .rmcar.json。');
    if(def.name!=null&&typeof def.name!=='string')throw Error('名称需要为文字');
    if(JSON.stringify(def).length>960)throw Error('运动参数过大，请使用示例中的字段。');
    wasm=null;
    if(combined){
      if(typeof data.wasm!=='string')throw Error('缺少控制程序');
      const bytes=atob(data.wasm);
      if(bytes.length>262144||bytes.length<9)throw Error('模块大小无效');
      wasm=Uint8Array.from(bytes,c=>c.charCodeAt(0)).buffer;
    }
    config=def;
    const id=buttons.find(b=>b.getAttribute('aria-pressed')==='true')?.id;
    programName=({cboardSample:'C 板 · 离线',ethercatSample:'EtherCAT · 离线',combinedSample:'队内 C++'})[id]||'导入 C/C++';
    describe(def,combined?programName+' · WASM':'使用标准键盘驾驶');
    message('按「应用到本席」确认，成功后可直接用 W A S D、Q E 驾驶。');
    lock(false);
  }
  async function read(source){
    const ticket=++run;clearCheck();config=undefined;wasm=null;lock(true);
    try{
      const data=await source();
      if(ui.open&&ticket===run)decode(data);
    }catch(e){if(ticket===run)invalidate(e instanceof SyntaxError?'不是有效的 JSON 文件。':e.message)}
  }
  function open(local=false){
    api.menus();api.release(true);const s=api.getState();seat=api.getSeat();
    if(seatChassis(s,seat)&&!(local===true&&seatProfile(s,seat)==='heavy')){robots();return}
    if(!s||seat<0||s.mode!=='drive'||s.loading){
      api.toast('请先选车，结束录制并退出回放后再导入');return;
    }
    run++;clearCheck();config=undefined;wasm=null;file.hidden=true;file.value='';
    select(null);lock(false);describe(s.vehicles?.[seat],'当前席位');
    message('按 K 可直接打开此窗口。切换场地、样车或地垫模式时会恢复默认车辆。');
    ui.showModal();
  }
  $('controlsEntry').onclick=open;
  $('controlsEntry').title='按 K 直接进入，保留当前控制程序';
  window.addEventListener('keydown',e=>{
    const importKey=e.code==='KeyM'&&$('sentryDrive').hidden&&['sample','heavy'].includes(seatProfile(api.getState(),api.getFocus()))
      &&!document.querySelector('.menu:not([hidden])');
    if((e.code!=='KeyK'&&!importKey)||e.repeat||e.altKey||e.ctrlKey||e.metaKey||
       e.target.closest?.('input,textarea,select')||document.querySelector('dialog[open],body.operating'))return;
    e.preventDefault();open();
  });
  $('driveVehicle').onclick=()=>{$('driveDialog').close();open(true)};
  for(const [id,path] of [['motionSample','import-example.json'],['combinedSample','demo.rmcar.json'],
                         ['cboardSample','cboard.rmcar.json'],['ethercatSample','ethercat.rmcar.json']]){
    $(id).onclick=()=>{
      select($(id));file.hidden=true;
      read(async()=>{const res=await fetch('/profiles/'+path);if(!res.ok)throw Error('样例不可用');return res.json()});
    };
  }
  $('defaultChoice').onclick=()=>{
    clearCheck();select($('defaultChoice'));file.hidden=true;config=null;wasm=null;
    describe(null);message('将移除本席运动定义。');lock(false);
  };
  $('fileChoice').onclick=()=>{
    clearCheck();select($('fileChoice'));file.hidden=false;file.value='';config=undefined;wasm=null;lock(false);file.click();
  };
  file.onchange=()=>{
    const f=file.files[0];if(!f)return;
    if(f.size>400*1024){invalidate('文件超过 400 KiB。');return}
    read(async()=>JSON.parse(await f.text()));
  };
  ui.oncancel=e=>{if(pending)e.preventDefault()};
  ui.querySelector('button').onclick=()=>{if(!pending)ui.close()};
  ui.onclose=()=>{run++;clearCheck();if(busy&&config!==undefined)program.stop();pending=null;lock(false)};
  function error(text){
    if(!busy||!ui.open)return false;
    pending=null;if(config!==undefined)program.stop();lock(false);message(text,true);return true;
  }
  apply.onclick=async()=>{
    if(busy||tester||config===undefined)return;
    const s=api.getState(),ticket=run;
    if(!s||api.getSeat()!==seat||s.mode!=='drive'||s.loading){message('驾驶席或本局状态已变更，请重新选车。',true);return}
    lock(true);message('正在校验配置…');
    try{
      const activate=wasm?await program.prepare(wasm.slice(0),programName):null;
      if(!ui.open||ticket!==run)return;
      pending={activate,old:s.vehicleRev?.[seat]||0,deadline:performance.now()+5000};
      api.send('vehicle',{seat,definition:config});
    }catch(e){if(ticket===run)error(e.message)}
  };
  function tick(){
    const s=api.getState();
    telemetry.update(s);
    if(ui.open&&(s?.loading||seat!==api.getSeat()||(seatChassis(s,seat)&&seatProfile(s,seat)!=='heavy')))ui.close();
    if(!pending)return;
    if(!s||s.loading||api.getSeat()!==seat||performance.now()>pending.deadline){error('未收到当前席位的确认，请重新检查。');return}
    if((s.vehicleRev?.[seat]||0)===pending.old)return;
    const {activate}=pending;pending=null;
    if(!activate)program.stop();
    const ok=!activate||activate();lock(false);ui.close();
    api.toast(ok?(activate?'底盘与程序已启用':'本席底盘已更新'):'底盘已更新，程序已停用，请重新加载');
  }
  return {error,tick};
}
