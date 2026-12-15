// The room advertises navigation only for supported UL3 chassis.
const modes={patrol:'循环巡航',center:'中央驻留',supply:'返回补给'};
const states={off:'已关闭',planning:'规划中',driving:'行驶中',holding:'已驻留',
  blocked:'避障等待',unsafe:'区域保护',stopped:'已停车',no_scan:'无回波'};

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
  let seat=null,selected=null,sentry=false;
  function stop(){
    if(seat!==null)send('navigation',{seat,enabled:false});
  }
  enable.onclick=()=>{
    if(enable.disabled||seat===null)return;
    const value=!sentry&&mode.value==='center'?'hold':mode.value;
    send('navigation',{seat,enabled:true,mode:value});
    close();
  };
  off.onclick=()=>{if(!off.disabled){stop();close()}};
  return {stop,update(s,mine){
    const nav=s.navigation;
    sentry=s.profile==='sentry';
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
    const label=nav.enabled?modes[current]+' · '+states[nav.state]:states.off;
    const note=nav.enabled?` · 回波 ${nav.returns} · 已到达 ${nav.arrivals} 次`:'';
    const text=label+note+(seat===null?'。请先选择红方 01。':'');
    if(status.textContent!==text)status.textContent=text;
    return seat!==null&&nav.enabled?label:'';
  }};
}
