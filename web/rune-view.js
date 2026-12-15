import * as T from 'three';

// The inset is local. The separate vision switch belongs to the driver.
export function mountRuneView(arena,camera,options={}){
  const button=document.getElementById('runeBtn'),panel=document.getElementById('runePanel');
  const visionBtn=document.getElementById('visionBtn'),visionLabel=document.getElementById('visionLabel');
  const feed=document.getElementById('runeFeed'),lights=document.getElementById('runeLights');
  const clock=document.getElementById('runeClock');
  const spectator=new T.PerspectiveCamera(46,1,.1,80);
  spectator.up.set(0,0,1);
  spectator.position.set(1.76,-2.29,2.98);
  spectator.lookAt(.23,-.23,2.6);
  const viewport=new T.Vector4(),scissor=new T.Vector4();
  let previous=0,visionOn=false;
  function close(restore=true){
    if(panel.hidden)return;
    panel.hidden=true;
    button.setAttribute('aria-pressed','false');
    if(restore)camera(previous);
  }
  function toggle(){
    if(button.hidden||!arena.ready)return;
    if(!panel.hidden)return close();
    previous=arena.view;
    camera(1);
    panel.hidden=false;
    button.setAttribute('aria-pressed','true');
  }
  function toggleVision(){
    if(!visionBtn||visionBtn.hidden||visionBtn.disabled||!options.send)return false;
    options.send('vision',{enabled:!visionOn});
    return true;
  }
  button.onclick=toggle;
  if(visionBtn)visionBtn.onclick=toggleVision;
  function update(state,focus=options.getSeat?.()){
    const unavailable=!state?.powerRune;
    if(button.hidden!==unavailable)button.hidden=unavailable;
    if(visionBtn){
      const car=state?.cars?.[focus];
      // Only fitted UC seats receive a boolean from the live room. It also
      // acknowledges the Sentry switch when there is no tracker telemetry.
      const canVision=state?.field==='uc'&&state.powerRune?.interactive&&
        state.mode!=='replay'&&typeof car?.runeVision==='boolean';
      if(visionBtn.hidden!==!canVision)visionBtn.hidden=!canVision;
      visionBtn.disabled=!canVision||focus!==options.getSeat?.();
      const vis=car?.drive?.vision;
      visionOn=Boolean(canVision&&car.runeVision);
      visionBtn.setAttribute('aria-pressed',visionOn?'true':'false');
      visionBtn.classList.toggle('selected',visionOn);
      visionBtn.title=visionBtn.disabled?'仅驾驶员可切换':vis?'切换能量机关视觉 (U)':'仅切换视觉状态，当前未接入跟踪控制 (U)';
      let label='视觉打符';
      if(visionOn&&vis?.enabled){
        label='视觉:'+(vis.state==='ready'?'锁定':vis.state==='converging'?'跟踪':'搜寻');
      }else if(visionOn){
        label+=' ON';
      }
      if(visionLabel.textContent!==label)visionLabel.textContent=label;
    }
    if(unavailable)return close();
    const pr=state.powerRune;
    const lit=pr.panels.filter(Boolean).length;
    const label=pr.interactive
      ?('命中 '+pr.hits+'/5 · 激活 '+pr.activations)
      :('亮灯 '+lit+'/5');
    const time=(state.paused?'暂停 ':state.mode==='replay'?'回放 ':'')+state.t.toFixed(1)+' s';
    if(lights.textContent!==label)lights.textContent=label;
    if(clock.textContent!==time)clock.textContent=time;
  }
  function draw(){
    if(panel.hidden)return;
    const r=arena.render,box=feed.getBoundingClientRect(),canvas=r.domElement.getBoundingClientRect();
    if(!box.width||!box.height)return;
    const aspect=box.width/box.height;
    if(aspect!==spectator.aspect){spectator.aspect=aspect;spectator.updateProjectionMatrix()}
    r.getViewport(viewport);r.getScissor(scissor);
    const test=r.getScissorTest();
    try{
      r.setViewport(box.left-canvas.left,canvas.bottom-box.bottom,box.width,box.height);
      r.setScissor(box.left-canvas.left,canvas.bottom-box.bottom,box.width,box.height);
      r.setScissorTest(true);
      r.render(arena.scene,spectator);
    }finally{
      r.setScissorTest(test);r.setScissor(scissor);r.setViewport(viewport);
    }
  }
  return {close,toggle,toggleVision,update,draw};
}
