// One presentation for the spectator, operator and review panels.
export const sideOf=owner=>owner==='red'?0:owner==='blue'?1:-1;
export const teamOf=owner=>({red:'红方',blue:'蓝方'})[owner]||'中立';
export const padName=z=>({red_high:'红高',center:'中央',blue_high:'蓝高'})[z.id]||z.name;
export const displayTime=s=>s.duration==null?Math.floor(s.t):Math.max(0,Math.ceil(s.duration-s.t));
export const numberText=(s,i)=>s.heldSeconds?.red!=null?s.heldSeconds[i?'blue':'red']+' s'
  :s.scores[i]??(s.field==='ul1'&&s.referee?.hp?s.referee.hp[i]:'—');
export const metric=s=>s.legacy?'旧版录像':s.heldSeconds?.red!=null?'累计控区时间'
  :s.scores[0]!=null?'控制度':(s.field==='ul1'&&s.referee?'1V1 血量':'仅计时');
export const result=s=>s.winner?teamOf(s.winner)+(s.scores[0]!=null?'控制度胜出':'血量胜出')
  :s.scores[0]!=null?'控制度相同 · 未判胜负':(s.field==='ul1'&&s.referee?'血量相同 · 平局':'计时结束');
export const phase=s=>s.mode==='replay'?(s.legacy?'旧版录像':'录像回放'):s.ended?'本局结束':
  s.paused?'已暂停':s.mode==='record'?'录制中':!s.navigation?.enabled&&!s.cars.some(c=>c.driver)?'等待选车':s.free?'自由训练':s.field==='ul3'?'控制度':'正赛计时';
export function progress(z){
  const side=z.red?'红':z.blue?'蓝':'';
  const contested=z.active.length===2;
  if(!side)return contested?'争夺':'中立';
  return (contested?'争夺 ':'')+side+(z.red||z.blue)+'/5';
}
