import * as T from 'three';

// Local view only. Reuse the chassis view and draw a fixed spectator inset
// into the same WebGL canvas. Neither the seat nor the simulation is changed.
export function mountRuneView(arena,camera){
  const button=document.getElementById('runeBtn'),panel=document.getElementById('runePanel');
  const feed=document.getElementById('runeFeed'),lights=document.getElementById('runeLights');
  const clock=document.getElementById('runeClock');
  const spectator=new T.PerspectiveCamera(46,1,.1,80);
  spectator.up.set(0,0,1);
  spectator.position.set(1.76,-2.29,2.98);
  spectator.lookAt(.23,-.23,2.6);
  const viewport=new T.Vector4(),scissor=new T.Vector4();
  let previous=0;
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
  button.onclick=toggle;
  function update(state){
    const unavailable=!state?.powerRune;
    if(button.hidden!==unavailable)button.hidden=unavailable;
    if(unavailable)return close();
    const lit=state.powerRune.panels.filter(Boolean).length;
    const label='亮灯 '+lit+'/5';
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
  return {close,toggle,update,draw};
}
