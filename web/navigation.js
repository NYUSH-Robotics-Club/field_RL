// The server advertises the prototype seat only for the UL3 standard sample.
const modes={patrol:'循环巡航',hold:'中央驻留',supply:'返回补给'};
const states={off:'已关闭',planning:'规划中',driving:'行驶中',holding:'已驻留',
  blocked:'避障等待',unsafe:'区域保护',stopped:'已停车',no_scan:'无回波'};

export function mountNavigation(send,close){
  const panel=document.createElement('section');
  panel.id='navigation';
  panel.hidden=true;
  panel.innerHTML=`<h2 class="rule">红方 01 · 地面导航</h2>
    <p id="navStatus" role="status"></p>
    <div class="row"><button data-nav="patrol">循环巡航</button><button data-nav="hold">中央驻留</button></div>
    <div class="row"><button data-nav="supply">返回补给</button><button data-nav="off">关闭导航</button></div>
    <p>仅限标准样车。空格制动，手动驾驶或离席即退出导航。</p>`;
  document.getElementById('seats').append(panel);
  const status=panel.querySelector('#navStatus'),buttons=panel.querySelectorAll('[data-nav]');
  let seat=null;
  function stop(){
    if(seat!==null)send('navigation',{seat,enabled:false});
  }
  for(const button of buttons)button.onclick=()=>{
    const mode=button.dataset.nav;
    if(mode==='off')stop();
    else if(seat!==null)send('navigation',{seat,enabled:true,mode});
    close();
  };
  return {stop,update(s,mine){
    const nav=s.navigation;
    panel.hidden=!nav||s.mode==='replay';
    seat=!panel.hidden&&mine===nav.seat?mine:null;
    if(panel.hidden)return '';
    const label=nav.enabled?modes[nav.mode]+' · '+states[nav.state]:states.off;
    const note=nav.enabled?` · 回波 ${nav.returns} · 已到达 ${nav.arrivals} 次`:'';
    const text=label+note+(seat===null?'。请先选择红方 01。':'');
    if(status.textContent!==text)status.textContent=text;
    for(const button of buttons){
      const mode=button.dataset.nav,off=mode==='off';
      button.disabled=seat===null||(off?!nav.enabled:s.paused||s.ended||!!s.loading);
      button.setAttribute('aria-pressed',off?!nav.enabled:mode===nav.mode);
    }
    return seat!==null&&nav.enabled?label:'';
  }};
}
