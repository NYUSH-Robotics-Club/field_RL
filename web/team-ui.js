// Offline subset of modules/referee/referee_task.c. Values come only from
// the simulation. Firmware coordinates use the lower-left of a 1920x1080 image.
const overlay=document.createElement('canvas');
overlay.width=1920;overlay.height=1080;
overlay.id='teamUI';
overlay.setAttribute('aria-label','队内驾驶状态图层');
overlay.style.cssText='position:absolute;inset:0;pointer-events:none;width:100%;height:100%;object-fit:contain;';
overlay.hidden=true;document.querySelector('#track').after(overlay);
const ctx=overlay.getContext('2d');
// Both views share one control group. Only the referee quotes prices and
// decides eligibility. The client also blocks spending during seat changes.
export function mountMatchShop(purchase){
  const shop=document.getElementById('matchShop');
  const gold=shop.querySelector('#teamGold'),notice=shop.querySelector('#defeatNotice');
  const ammo=shop.querySelector('#buyAmmo'),revive=shop.querySelector('#buyRevive');
  const ammoText=ammo.querySelector('span'),reviveText=revive.querySelector('span');
  revive.title='仿真扩展 · 每剩余 1 秒收 10 金，向上取整，复活后恢复 20% 血量';
  for(const button of [ammo,revive])button.onclick=()=>purchase(button.id);
  function set(node,text){if(node.textContent!==text)node.textContent=text}
  return function update(r,live){
    shop.hidden=r?.team_gold==null;
    if(shop.hidden)return;
    set(gold,String(r.team_gold));
    ammo.disabled=!live||!r.can_buy_ammo;
    revive.disabled=!live||!r.can_buy_revive;
    set(ammoText,r.buy_ammo_pack?
      '买弹 +'+r.buy_ammo_pack+' ('+r.buy_ammo_cost+'金)':'买弹');
    set(reviveText,r.buy_revive_cost?'金币买活 ('+r.buy_revive_cost+'金)':'金币买活');
    const hint=r.role==='sentry'?'哨兵额度固定，局内不能增购':r.role==='heavy'?'重装请使用场地菜单兑换':
      r.buy_ammo_pack?'激活己方补给区后购买 17 mm 额度':'本席未配备发射机构';
    if(ammo.title!==hint)ammo.title=hint;
    notice.hidden=!r.dead||!live;
    if(!notice.hidden){
      const reason=r.ejected?'红牌罚下':r.offline?'异常离线':r.in_supply_zone?'在己方补给区等待读条复活':
        r.limp_home?'可低速开回己方基地补给区回血复活':'底盘断电';
      const action=r.can_buy_revive?'，或按 H 金币买活':r.buy_revive_cost?' · 金币不足':'';
      set(notice,'已阵亡 · '+reason+action);
    }
  };
}
const white='#fafafa',green='#56fd8c';
let enabled=true,now=-Infinity,force=false;
document.addEventListener('keydown',e=>{
  if(e.code!=='KeyU'||e.repeat||e.ctrlKey||e.altKey||e.metaKey||document.querySelector('dialog[open],#visionBtn:not([hidden]):enabled'))return;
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
