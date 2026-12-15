// Only the validated mechanical parameters cross the network. The controller
// stays on this desktop, in the same worker as a separately imported .wasm.
const $=id=>document.getElementById(id);
export const profileNames={sample:'标准样车',heavy:'重载样车',cross:'过洞步兵',sentry:'哨兵',mixed:'混编战队'};
export function seatProfile(s,seat){
  return s?.cars?.[seat]?.profile??s?.seatProfiles?.[seat]??s?.profile;
}
export function seatChassis(s,seat){
  const profile=seatProfile(s,seat);
  if(profile!=='sentry'&&profile!=='cross')return null;
  return s?.chassisByProfile?.[profile]??s?.chassis;
}
export function vehicleName(s,seat){
  return s?.vehicles?.[seat]?.name||seatChassis(s,seat)?.name||profileNames[seatProfile(s,seat)]||profileNames.sample;
}

// Keep the CAD order. Steering is displacement from each tire's own rest angle.
const corners=['右前','左前','左后','右后'];
export function wheelReadings(drive,i){
  const read=(key,scale)=>{
    const v=drive?.[key]?.[i];
    if(!Number.isFinite(v))return '—';
    const text=(v*scale).toFixed(1);
    return text==='-0.0'?'0.0':text;
  };
  return [read('rpm',1),i%2?read('steer',180/Math.PI):'固定',read('travel',1000)];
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
    root.hidden=seatProfile(s,api.getFocus())!=='sentry';
    if(root.hidden&&!panel.hidden)expand(false);
    if(root.hidden||panel.hidden)return;
    const car=s.cars[api.getFocus()],chassis=seatChassis(s,api.getFocus());
    const mass=chassis?.total_mass_kg??chassis?.mass_kg;
    const text=Number.isFinite(mass)?'整车 '+mass.toFixed(2)+' kg':'';
    if($('sentryMass').textContent!==text)$('sentryMass').textContent=text;
    rows.forEach((cells,i)=>wheelReadings(car?.drive,i).forEach((value,j)=>{
      if(cells[j].textContent!==value)cells[j].textContent=value;
    }));
    const r=car?.referee,l=car?.drive?.launcher,j=car?.drive?.gimbal?.joints;
    if(r&&l){
      const deg=v=>Number.isFinite(v)?(v*180/Math.PI).toFixed(1).replace(/^-0\.0$/,'0.0')+'°':'—';
      const summary=`血量 ${r.hp}/${r.max} · 弹量 ${r.ammo}/${r.ammo_max} · 热量 ${r.heat}/${r.heat_max}\n`+
        `初速 ${Number(l.launch_speed||0).toFixed(1)} m/s · 云台 Y ${deg(j?.yaw)} / P ${deg(j?.pitch)}`;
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

export function mountVehicles(api,program,panel){
  const telemetry=sentryTelemetry(api);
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
    const label=seatProfile(api.getState(),seat)==='heavy'?'重载样车':'标准样车';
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
  function open(){
    api.menus();api.release(true);const s=api.getState();seat=api.getSeat();
    if(seatProfile(s,api.getFocus())==='sentry'&&!s.loading){telemetry.expand(true);return}
    if(!s||seat<0||s.mode!=='drive'||s.loading){
      api.toast('请先选车，结束录制并退出回放后再导入');return;
    }
    if(seatProfile(s,seat)==='cross'){
      api.toast('已启用过洞步兵 · '+seatChassis(s,seat)?.controller+' 行走控制。按 M 查看四轮数据，导入样车参数前请切换车型。');return;
    }
    run++;clearCheck();config=undefined;wasm=null;file.hidden=true;file.value='';
    select(null);lock(false);describe(s.vehicles?.[seat],'当前席位');
    message('按 K 可直接打开此窗口。切换场地、样车或地垫模式时会恢复默认车辆。');
    ui.showModal();
  }
  $('controlsEntry').onclick=open;
  $('controlsEntry').title='按 K 直接进入，保留当前控制程序';
  window.addEventListener('keydown',e=>{
    const importKey=e.code==='KeyM'&&['sample','heavy'].includes(seatProfile(api.getState(),api.getFocus()))
      &&!document.querySelector('.menu:not([hidden])');
    if((e.code!=='KeyK'&&!importKey)||e.repeat||e.altKey||e.ctrlKey||e.metaKey||
       e.target.closest?.('input,textarea,select')||document.querySelector('dialog[open],body.operating'))return;
    e.preventDefault();open();
  });
  $('driveVehicle').onclick=()=>{$('driveDialog').close();open()};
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
    if(ui.open&&(s?.loading||seat!==api.getSeat()||seatChassis(s,seat)))ui.close();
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
