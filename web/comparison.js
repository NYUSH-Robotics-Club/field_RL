// Read only pre-adjudicated score snapshots. A reference never affects live play.
function rows(source, field) {
  if(source?.field!==field)throw Error('记录的场地与当前场地不同。');
  const events=source.schema==='rm.scores.v1'?source.events:source.frames;
  if(!Array.isArray(events)||!events.length||events.length>30000)throw Error('需要 1 到 30000 条按时间排序的记录。');
  let last=-1;
  return events.map((x,i)=>{
    if(!Number.isFinite(x?.t)||x.t<0||x.t<last||!Array.isArray(x.scores)||x.scores.length!==2||
      !x.scores.every(v=>Number.isSafeInteger(v)&&v>=0&&v<=10000000))throw Error('第 '+(i+1)+' 条的时间或控制度不正确。');
    last=x.t;
    return {t:x.t,scores:x.scores,note:typeof x.note==='string'?x.note.slice(0,80):''};
  });
}
function at(events,t){
  let lo=0,hi=events.length;
  while(lo<hi){const mid=(lo+hi)>>1;if(events[mid].t<=t)lo=mid+1;else hi=mid}
  return events[lo-1];
}
function audit(actual,reference){
  const start=actual[0].t,end=actual.at(-1).t;
  const points=reference.filter(e=>e.t>=start&&e.t<=end).map(e=>{
    const sim=at(actual,e.t);
    return {...e,sim:sim.scores,sim_time:sim.t,diff:sim.scores.map((v,k)=>v-e.scores[k])};
  });
  return {start,end,points,outside:reference.length-points.length,
    different:points.filter(e=>e.diff.some(v=>v!==0)).length};
}
export function comparePanel(api,url,save){
  const $=id=>document.getElementById(id),status=$('auditText'),output=$('auditOut');
  let ref=null,scene=null,report=null,token=0;
  function clear(message){
    token++;scene=ref=report=null;output.disabled=true;
    status.textContent=message;$('auditNow').textContent='';
  }
  clear('导入按本局时间标注的判分记录，仅在本机核对。');
  $('auditPick').onclick=()=>$('auditFile').click();
  $('auditFile').onchange=async e=>{
    const file=e.target.files[0];e.target.value='';
    if(!file)return;
    clear('正在对齐时间轴…');
    const s=api.getState(),ticket=token;
    try{
      if(file.size>48*1024*1024)throw Error('文件超过 48 MiB。');
      const events=rows(JSON.parse(await file.text()),s.field);
      if(ticket!==token)return;
      scene=s.field+'/'+s.profile;ref=events;
      if(!s.hasReplay){status.textContent='已载入 '+events.length+' 条，录制完成后重新导入可导出对照表。';return}
      const res=await fetch(url('/api/replay'),{cache:'no-store'});
      if(!res.ok)throw Error('未能读取当前录像。');
      const dataFile=await res.json();
      if(!['0.4.0','0.5.0','1.1.0','1.2.0','1.3.0'].includes(dataFile.version)||dataFile.free)throw Error('请使用本版正赛计时录像对照控制度。');
      const frames=rows(dataFile,s.field);
      if(ticket!==token)return;
      const data=audit(frames,events);
      report={schema:'rm.audit.v1',field:s.field,profile:s.profile,...data};
      status.textContent='录像范围内 '+data.points.length+' 条，控制度不同 '+data.different+' 条，范围外 '+data.outside+' 条。';
      output.disabled=false;
    }catch(err){if(token===ticket)clear(err instanceof SyntaxError?'文件不是有效 JSON。':err.message)}
  };
  output.onclick=()=>{
    if(report)save(URL.createObjectURL(new Blob([JSON.stringify(report,null,2)],{type:'application/json'})),'score-compare-'+report.field+'.json');
  };
  return function tick(s){
    if(!ref)return;
    if(s.scores[0]==null||scene!==s.field+'/'+s.profile){clear('场地或车型已变更，请重新导入。');return}
    const e=at(ref,s.t),v=$('auditNow');
    v.textContent=e?('参考 '+e.t.toFixed(2)+' s　红 '+e.scores[0]+'　蓝 '+e.scores[1]+
      (e.note?'\n'+e.note:'')+'\n训练局减参考值　'+s.scores.map((n,k)=>n-e.scores[k]).join(' / ')):'当前时间还没有参考记录。';
  };
}
