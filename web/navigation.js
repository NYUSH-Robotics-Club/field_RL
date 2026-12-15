// The room advertises navigation only for supported UL3 chassis.
const modes={patrol:'循环巡航',center:'中央驻留',supply:'返回补给',autonomous:'自主决策 (BT)'};
const branches={stop:'停车',retreat_heal:'返回补给',center:'争夺中心',patrol:'巡逻'};
const states={off:'已关闭',planning:'规划中',driving:'行驶中',holding:'已驻留',
  blocked:'避障等待',unsafe:'区域保护',stopped:'已停车',inactive:'已停用',no_scan:'无回波'};

function badge(nav){
  if(!nav.enabled)return states.off;
  if(nav.mode!=='autonomous')return modes[nav.mode==='hold'?'center':nav.mode]+' · '+states[nav.state];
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
      <select id="navMode" aria-label="导航模式">${Object.entries(modes).map(([key,label])=>
        `<option value="${key}">${label}</option>`).join('')}</select>
      <button id="navEnable">启用</button><button id="navOff">关闭导航</button>
    </div>
    <p id="navStatus" role="status"></p>
    <p>空格制动，手动驾驶或离席即退出导航。</p>`;
  document.getElementById('seats').append(panel);
  const status=panel.querySelector('#navStatus'),mode=panel.querySelector('#navMode');
  const enable=panel.querySelector('#navEnable'),off=panel.querySelector('#navOff');
  const autonomous=panel.querySelector('option[value="autonomous"]');
  let seat=null,selected=null,sentry=false;
  function stop(){
    if(seat!==null)send('navigation',{seat,enabled:false});
  }
  enable.onclick=()=>{
    if(enable.disabled||seat===null)return;
    if(!sentry&&mode.value==='autonomous')return;
    const value=!sentry&&mode.value==='center'?'hold':mode.value;
    send('navigation',{seat,enabled:true,mode:value});
    close();
  };
  off.onclick=()=>{if(!off.disabled){stop();close()}};
  return {stop,update(s,mine){
    const nav=s.navigation;
    sentry=s.profile==='sentry';
    autonomous.hidden=autonomous.disabled=!sentry||s.field!=='ul3';
    if(autonomous.hidden&&mode.value==='autonomous')mode.value='patrol';
    const supported=sentry?s.field==='ul3'&&mine===0:
      (!s.profile||s.profile==='sample')&&(!s.field||s.field==='ul3');
    panel.hidden=!supported||nav?.seat!==0||s.mode==='replay';
    seat=!panel.hidden&&mine===nav.seat?mine:null;
    mode.disabled=enable.disabled=seat===null||!!(s.paused||s.ended||s.loading);
    off.disabled=seat===null||!nav?.enabled;
    if(panel.hidden){selected=null;return ''}
    const current=nav.mode==='hold'?'center':nav.mode;
    if(selected!==current){
      selected=current;
      if(current)mode.value=current;
    }
    enable.textContent=nav.enabled?'切换':'启用';
    const label=badge(nav);
    const motion=current==='autonomous'?' · '+states[nav.state]:'';
    const note=nav.enabled?` · 回波 ${nav.returns} · 已到达 ${nav.arrivals} 次`:'';
    const text=label+motion+note+(seat===null?'。请先选择红方 01。':'');
    if(status.textContent!==text)status.textContent=text;
    return seat!==null&&nav.enabled?label:'';
  }};
}
