// Offline subset of modules/referee/referee_task.c. Values come only from
// the simulation. Firmware coordinates use the lower-left of a 1920x1080 image.
const overlay=document.createElement('canvas');
overlay.width=1920;overlay.height=1080;
overlay.id='teamUI';
overlay.setAttribute('aria-label','队内驾驶状态图层');
overlay.style.cssText='position:absolute;inset:0;pointer-events:none;width:100%;height:100%;object-fit:contain;';
overlay.hidden=true;document.querySelector('#track').after(overlay);
const ctx=overlay.getContext('2d');
const white='#fafafa',green='#56fd8c';
let enabled=true,now=-Infinity,force=false;
document.addEventListener('keydown',e=>{
  if(!document.getElementById('visionBtn')?.hidden||e.code!=='KeyU'||e.repeat||e.ctrlKey||e.altKey||e.metaKey||document.querySelector('dialog[open]'))return;
  if(document.body.classList.contains('operating')){
    document.body.classList.toggle('teamLayer');now=-Infinity;return;
  }
  enabled=overlay.hidden;force=true;now=-Infinity;
});
function field(label,x,valueX,y,text,color){
  ctx.fillStyle=white;ctx.fillText(label,x,1080-y);
  ctx.fillStyle=color;ctx.fillText(text,valueX,1080-y);
}
export function updateTeamUI(s,car,view,mine){
  overlay.hidden=document.body.classList.contains('operating') ?
    !document.body.classList.contains('teamLayer') : !enabled||(view!==1&&!force);
  if(overlay.hidden||performance.now()-now<200)return;
  now=performance.now();
  ctx.clearRect(0,0,1920,1080);
  ctx.save();
  ctx.shadowColor='#000';ctx.shadowBlur=4;ctx.shadowOffsetY=1;
  ctx.font='bold 22px monospace';ctx.textBaseline='top';
  const p=Math.min(1,Math.max(0,car.power));
  const color=p>=.9?'#ff82b1':p>=.7?'#ffab3d':green;
  const navigating=s.navigation?.enabled&&s.navigation.seat===car.i;
  field('CTRL',120,300,760,s.mode==='replay'?'REPLAY':navigating?'ODIN1':mine===car.i?'KEYBOARD':'WATCH',green);
  field('CHASSIS',120,300,670,s.paused?'PAUSE':s.vehicles?.[car.i]?'CUSTOM':(car.profile??s.profile)==='sentry'?'SENTRY':(car.profile??s.profile)==='heavy'?'HEAVY':'OMNI',green);
  field('POWER',900,1080,625,Math.round(100*p)+'% SIM',color);
  if((car.profile??s.profile)==='sentry')field('GYRO Z',900,1080,580,car.w.toFixed(2)+' rad/s',white);
  else field('ESTOP',900,1080,580,'N/A',white);
  ctx.strokeStyle=green;ctx.lineWidth=2;ctx.strokeRect(900,1080-550,440,40);
  ctx.fillStyle=color;ctx.fillRect(900,1080-530-9,440*p,18);
  ctx.restore();
}
