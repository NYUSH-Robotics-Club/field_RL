// The room advertises this only for the unarmed UL3 standard sample.
const modes={auto:'全自主决策',center:'占领中央',patrol:'巡航',supply:'返回补给'};
const states={off:'已关闭',scanning:'扫视中',driving:'行驶中',holding:'已驻留',
  blocked:'受阻',stopped:'已停车',no_scan:'无回波'};
const decisions={explore:'探索',contest:'争夺中央',patrol:'中央巡航',evade:'避障',
  supply:'返回补给',recovery:'脱困',stopped:'已停车',off:'手动'};

export function mountNavigation(send,close){
  const panel=document.createElement('section');
  panel.id='navigation';
  panel.hidden=true;
  panel.innerHTML=`<h2 class="rule">红方 01 · 地面导航</h2>
    <div class="row">
      <select id="navMode" aria-label="导航模式">${Object.entries(modes).map(([key,label])=>
        `<option value="${key}">${label}</option>`).join('')}</select>
      <button id="navEnable">启用</button><button id="navOff">关闭导航</button>
    </div>
    <p id="navStatus" role="status"></p>
    <p id="navEstimate"></p>
    <p>空格制动，手动驾驶或离席即退出导航。</p>`;
  document.getElementById('seats').append(panel);
  const status=panel.querySelector('#navStatus'),estimate=panel.querySelector('#navEstimate');
  const mode=panel.querySelector('#navMode'),enable=panel.querySelector('#navEnable');
  const off=panel.querySelector('#navOff');
  let seat=null,selected=null;
  function stop(){
    if(seat!==null)send('navigation',{seat,enabled:false});
  }
  enable.onclick=()=>{
    if(seat!==null)send('navigation',{seat,enabled:true,mode:mode.value});
    close();
  };
  off.onclick=()=>{stop();close()};
  return {stop,update(s,mine){
    const nav=s.navigation;
    panel.hidden=!nav||s.mode==='replay';
    seat=!panel.hidden&&mine===nav.seat?mine:null;
    if(panel.hidden){selected=null;return ''}
    if(selected!==nav.mode){
      selected=nav.mode;
      mode.value=selected||'auto';
    }
    mode.disabled=enable.disabled=seat===null||s.paused||s.ended||!!s.loading;
    off.disabled=seat===null||!nav.enabled;
    enable.textContent=nav.enabled?'切换':'启用';
    const label=nav.enabled?decisions[nav.fsm]+' · '+states[nav.state]:states.off;
    const note=seat===null?' · 请先选择红方 01':nav.enabled?' · '+modes[nav.mode]:'';
    const text=label+note;
    if(status.textContent!==text)status.textContent=text;
    const [x,y,yaw]=nav.pose||[];
    estimate.textContent=nav.pose?
      `估计位姿 (${x.toFixed(2)}, ${y.toFixed(2)}) m · ${Math.round(yaw*180/Math.PI)}°\n`+
      `地图 ${nav.seen} 格 · 占用 ${nav.occupied} · 回波 ${nav.returns}\n`+
      (nav.inCenterZone?'估计已进入中央区':'估计在中央区外')+' · '+
      (nav.atCenter?'已到达中央点':'未在中央点'):'定位等待中';
    return seat!==null&&nav.enabled?label:'';
  }};
}
