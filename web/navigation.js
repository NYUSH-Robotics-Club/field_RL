// Both UL3 chassis use the same observer. Only Sentry has a referee-backed BT.
const sampleModes={auto:'全自主决策',center:'占领中央',patrol:'巡航',supply:'返回补给'};
const sentryModes={patrol:'循环巡航',center:'中央驻留',supply:'返回补给',autonomous:'自主决策 (BT)'};
const branches={stop:'停车',retreat_heal:'返回补给',center:'争夺中心',patrol:'巡逻'};
const states={off:'已关闭',scanning:'扫视中',driving:'行驶中',holding:'已驻留',
  blocked:'避障等待',stopped:'已停车',inactive:'已停用',no_scan:'无回波'};
const decisions={explore:'探索',contest:'争夺中央',patrol:'中央巡航',evade:'避障',
  supply:'返回补给',recovery:'脱困',stopped:'已停车',off:'手动'};

function options(modes){
  return Object.entries(modes).map(([key,label])=>`<option value="${key}">${label}</option>`).join('');
}

function badge(nav,sentry){
  if(!nav.enabled)return states.off;
  if(!sentry)return decisions[nav.fsm]+' · '+states[nav.state];
  if(nav.mode!=='autonomous')return sentryModes[nav.mode==='hold'?'center':nav.mode]+' · '+states[nav.state];
  let label=branches[nav.bt_branch]||'决策中';
  if(nav.bt_branch==='retreat_heal'&&nav.in_supply_zone)label=nav.healing?'基地补血中':'补给等待';
  else if(nav.engagement_active)label='接敌';
  return '自主 · '+label;
}

export function mountNavigation(send,close){
  const panel=document.createElement('section');
  panel.id='navigation';
  panel.hidden=true;
  panel.innerHTML=`<h2 class="rule">红方 01 · Odin1 地面导航</h2>
    <div class="row">
      <select id="navMode" aria-label="导航模式">${options(sampleModes)}</select>
      <button id="navEnable">启用</button><button id="navOff">关闭导航</button>
    </div>
    <p id="navStatus" role="status"></p>
    <p id="navEstimate"></p>
    <p id="navHelp"></p>`;
  document.getElementById('seats').append(panel);
  const status=panel.querySelector('#navStatus'),estimate=panel.querySelector('#navEstimate');
  const mode=panel.querySelector('#navMode'),enable=panel.querySelector('#navEnable');
  const off=panel.querySelector('#navOff'),help=panel.querySelector('#navHelp');
  let seat=null,selected=null,sentry=false;
  function stop(){
    if(seat!==null)send('navigation',{seat,enabled:false});
  }
  enable.onclick=()=>{
    if(enable.disabled||seat===null)return;
    if(!Object.hasOwn(sentry?sentryModes:sampleModes,mode.value))return;
    const value=!sentry&&mode.value==='center'?'hold':mode.value;
    send('navigation',{seat,enabled:true,mode:value});
    close();
  };
  off.onclick=()=>{if(!off.disabled){stop();close()}};
  return {stop,update(s,mine,admin=false){
    const nav=s.navigation,profile=s.cars?.[0]?.profile??s.seatProfiles?.[0]??s.profile;
    if(sentry!==(profile==='sentry')){
      sentry=profile==='sentry';
      mode.innerHTML=options(sentry?sentryModes:sampleModes);
      mode.value=sentry?'patrol':'auto';
      selected=null;
    }
    const host=sentry&&admin;
    const supported=sentry?s.field==='ul3'&&(mine===0||host):
      (!profile||profile==='sample')&&(!s.field||s.field==='ul3');
    panel.hidden=!supported||nav?.seat!==0||s.mode==='replay';
    seat=!panel.hidden&&(host||mine===nav.seat)?nav.seat:null;
    mode.disabled=enable.disabled=seat===null||!!(s.paused||s.ended||s.loading||s.error);
    off.disabled=seat===null||!nav?.enabled;
    if(panel.hidden){selected=null;return ''}
    const hint=host||nav.hosted?
      '房主可换车或观战。红方 01 驾驶员按移动键或空格即可接管。':
      '空格制动，手动驾驶或离席即退出导航。';
    if(help.textContent!==hint)help.textContent=hint;
    const current=nav.mode==='hold'?'center':nav.mode;
    if(selected!==current){
      selected=current;
      if(current)mode.value=current;
    }
    enable.textContent=nav.enabled?'切换':'启用';
    const label=badge(nav,sentry);
    const motion=current==='autonomous'?' · '+states[nav.state]:'';
    const note=seat===null?' · 请先选择红方 01':!nav.enabled?'':sentry?
      ` · 回波 ${nav.returns} · 已到达 ${nav.arrivals} 次`:' · '+sampleModes[current];
    const text=label+motion+note;
    if(status.textContent!==text)status.textContent=text;
    const [x,y,yaw]=nav.pose||[];
    estimate.textContent=nav.pose?
      `估计位姿 (${x.toFixed(2)}, ${y.toFixed(2)}) m · ${Math.round(yaw*180/Math.PI)}°\n`+
      `地图 ${nav.seen} 格 · 占用 ${nav.occupied} · 回波 ${nav.returns}\n`+
      (nav.inCenterZone?'估计已进入中央区':'估计在中央区外')+' · '+
      (nav.atCenter?'已到达中央点':'未在中央点'):'定位等待中';
    return mine===nav.seat&&nav.enabled?label:'';
  }};
}
