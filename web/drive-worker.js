// A single isolated browser worker per loaded driving module. No host imports.
let motor;
function load(bytes){
  if(!(bytes instanceof ArrayBuffer)||bytes.byteLength>262144)throw Error('module');
  const code=new WebAssembly.Module(bytes);
  if(WebAssembly.Module.imports(code).length)throw Error('imports');
  const m=new WebAssembly.Instance(code,{}).exports;
  if(typeof m.abi!=='function'||m.abi()!==1||m.step?.length!==8||
     !['step','forward','left','ccw'].every(x=>typeof m[x]==='function'))throw Error('abi');
  return m;
}

// Self-check workers receive only bytes and the two configured speed limits.
// Read the raw outputs before the live driving path's normalisation and clamps.
function check({module,limits}){
  const [linear,angular]=limits;
  if(!limits.every(Number.isFinite)||linear<.05||linear>5||angular<.05||angular>12)
    throw Error('limits');
  const m=load(module);
  const counts={brake:0,nonFinite:0,overLinear:0,overAngular:0,exceptions:0};
  const samples=[],keyOrder=['W','S','A','D','Q','E','Shift'];
  const printable=n=>Number.isFinite(n)?n:String(n);
  for(let mask=0;mask<128;mask++){
    const k=i=>(mask>>i)&1;
    const f=k(0)-k(1),l=k(2)-k(3),r=k(4)-k(5);
    for(const braking of [false,true]){
      const brake=braking||!(f||l||r);
      const args=[.04,braking?linear*.25:0,braking?angular*.25:0,f,l,r,k(6),+brake];
      const issues=[];
      const sample={mask,phase:braking?'brake':'drive',args,issues};
      try{
        m.step(...args);
        const out=[m.forward(),m.left(),m.ccw()];
        if(out.some(n=>typeof n!=='number'))throw Error('abi');
        sample.output=out.map(printable);
        const speed=Math.hypot(out[0],out[1]),turn=Math.abs(out[2]);
        if(!out.every(Number.isFinite))issues.push('nonFinite');
        if(Number.isFinite(speed)&&speed>linear+1e-6)issues.push('overLinear');
        if(Number.isFinite(turn)&&turn>angular+1e-6)issues.push('overAngular');
        if(brake&&out.some(n=>Number.isFinite(n)&&Math.abs(n)>1e-6))issues.push('brake');
      }catch{
        issues.push('exceptions');
      }
      for(const issue of issues)counts[issue]++;
      samples.push(sample);
    }
  }
  const failed=samples.filter(s=>s.issues.length).length;
  return {status:failed?'failed':'passed',keyOrder,combinations:128,failed,counts,samples};
}
if(typeof self!=='undefined')self.onmessage=({data})=>{
  if(data.check){
    try{postMessage(check(data))}
    catch(e){
      const status=['limits','abi','imports'].includes(e.message)?e.message:
        e instanceof WebAssembly.CompileError?'module':'exception';
      postMessage({status});
    }
    close();return;
  }
  try{
    if(data.module){
      motor=load(data.module);
      postMessage({ready:true});return;
    }
    motor.step(...data.args);
    const [linear,angular]=data.limits;
    let f=motor.forward(),l=motor.left(),r=motor.ccw();
    if(![f,l,r].every(Number.isFinite)||Math.hypot(f,l)>5.0001||Math.abs(r)>12.0001)throw Error();
    const mag=Math.max(linear,Math.hypot(f,l));
    const turn=Math.min(angular,Math.max(-angular,r));
    // The articulated chassis consume physical targets. Sample and imported
    // robots retain the normalized full-tier protocol.
    const output=data.velocity?
      {f:f*linear/mag,l:l*linear/mag,r:turn,velocity:true,boost:false,brake:false}:
      {f:f/mag,l:l/mag,r:turn/angular,boost:true,brake:false};
    postMessage({signature:data.signature,output});
  }catch{
    postMessage({error:true});close();
  }
};
