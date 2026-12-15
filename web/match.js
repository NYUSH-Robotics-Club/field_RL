// One presentation for the spectator, operator and review panels.
export const sideOf=owner=>owner==='red'?0:owner==='blue'?1:-1;
export const teamOf=owner=>({red:'红方',blue:'蓝方'})[owner]||'中立';
export const padName=z=>({red_high:'红高',center:'中央',blue_high:'蓝高'})[z.id]||z.name;
export const displayTime=s=>s.duration==null?Math.floor(s.t):Math.max(0,Math.ceil(s.duration-s.t));
export const numberText=(s,i)=>s.heldSeconds?.red!=null?s.heldSeconds[i?'blue':'red']+' s'
  :s.scores[i]??(s.field==='ul1'&&s.referee?.hp?s.referee.hp[i]:'—');
export const metric=s=>s.legacy?'旧版录像':s.heldSeconds?.red!=null?'累计控区时间'
  :s.scores[0]!=null?'控制度':(s.field==='ul1'&&s.referee?'1V1 血量':'仅计时');
const reasons={control:'控制度',damage:'攻击伤害',hp:'剩余血量',first_loss:'首次扣血较晚',
  shots:'总发弹量',first_shot:'首次发弹较早',forfeit:'对方判负'};
export function result(s){
  if(s.resultReason==='draw')return '本局平局';
  if(s.winner){
    const basis=reasons[s.resultReason]??(s.scores[0]!=null?'控制度':'血量');
    return teamOf(s.winner)+'胜出 · '+basis;
  }
  return s.scores[0]!=null?'控制度相同 · 未判胜负':(s.field==='ul1'&&s.referee?'血量相同 · 平局':'计时结束');
}
export function roundStatus(r){
  if(!r?.role)return '';
  const role={heavy:'重装',infantry:'步兵',sentry:'哨兵'}[r.role];
  return [role+' '+r.number, r.coins!=null?r.coins+' 金币':'',
    r.supply_active?'补给 '+Math.round(r.heal_rate*100)+'%/s':'',
    r.highland?'高地防御':'',r.cooling_s>0?'冷却 ×1.5 '+Math.ceil(r.cooling_s)+'s':'',
    r.yellow_cards?'黄牌 ×'+r.yellow_cards:''].filter(Boolean).join(' · ');
}
export const phase=s=>s.mode==='replay'?(s.legacy?'旧版录像':'录像回放'):s.ended?'本局结束':
  s.paused?'已暂停':s.mode==='record'?'录制中':!s.navigation?.enabled&&!s.cars.some(c=>c.driver)?'等待选车':s.free?'自由训练':s.field==='ul3'?'控制度':'正赛计时';
export function progress(z){
  const side=z.red?'红':z.blue?'蓝':'';
  const contested=z.active.length===2;
  if(!side)return contested?'争夺':'中立';
  return (contested?'争夺 ':'')+side+(z.red||z.blue)+'/5';
}
