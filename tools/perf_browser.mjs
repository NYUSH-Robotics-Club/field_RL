// Invoked by perf_room.py against its own disposable loopback room.
import {createRequire} from 'node:module';
import {execFile} from 'node:child_process';
import {promisify} from 'node:util';
import assert from 'node:assert/strict';
const {chromium}=createRequire(import.meta.url)('playwright');
const [url,profile,kind,seconds]=process.argv.slice(2);
assert.match(url,/^http:\/\/127\.0\.0\.1:\d+$/);
assert.notEqual(new URL(url).port,'8765');

// Inject into the app module only for this page. No server or shipped JS hooks.
function install(arena,wrap){
  const now=()=>performance.now();
  let s,last,origin,pressed,stoppedAt;
  const reset=()=>{
    last=pressed=null;
    s={start:now(),times:{},frames:[],long:0,bytes:0,packets:[],stats:[],motion:[]};
  };
  reset();
  new PerformanceObserver(list=>{
    for(const e of list.getEntries())if(e.startTime>=s.start)s.long++;
  }).observe({type:'longtask'});
  requestAnimationFrame(function frame(t){
    if(last!==null)s.frames.push(t-last);
    last=t;
    requestAnimationFrame(frame);
  });
  const timed=(name,fn)=>function(...args){
    const t=now(),out=fn.apply(this,args),end=now();
    (s.times[name]??=[]).push(end-t);
    if(name==='draw'){
      const car=arena.cars[0];
      const state=args[0];
      if(state.cars[0].v<.005)stoppedAt??=state.t;
      else stoppedAt=null;
      s.still=stoppedAt!=null&&state.t-stoppedAt>.2;
      if(pressed&&Math.hypot(car.position.x-origin.x,car.position.y-origin.y)>.003){
        s.motion.push(end-pressed);pressed=null;
      }
      const {calls,triangles,lines,points}=arena.render.info.render;
      s.stats.push({calls,triangles,lines,points,...arena.render.info.memory,t:args[0].t});
    }
    return out;
  };
  window.addEventListener('keydown',e=>{
    if(e.code==='KeyW'&&!e.repeat){
      pressed=now();origin=arena.cars[0].position.clone();
    }
  },true);
  const parse=JSON.parse,encoder=new TextEncoder();
  JSON.parse=function(...args){
    const t=now(),msg=parse.apply(this,args);
    if(msg?.type==='state'){
      const end=now();
      (s.times.parse??=[]).push(end-t);
      s.bytes+=encoder.encode(args[0]).length;s.packets.push(end);
      s.nav=msg.navigation?.enabled;s.error=msg.error;
    }
    return msg;
  };
  wrap(timed);
  arena.draw=timed('draw',arena.draw);
  arena.update=timed('update',arena.update);
  const gl=arena.render.getContext(),ext=gl.getExtension('WEBGL_debug_renderer_info');
  window.probe={reset,still:()=>s.still,moved:n=>s.motion.length>n,read:()=>({...s,ms:now()-s.start,view:arena.view,
    renderer:ext&&gl.getParameter(ext.UNMASKED_RENDERER_WEBGL),
    vendor:ext&&gl.getParameter(ext.UNMASKED_VENDOR_WEBGL),
    dpr:devicePixelRatio,buffer:[gl.drawingBufferWidth,gl.drawingBufferHeight]})};
}

const mean=a=>a.reduce((s,x)=>s+x,0)/a.length;
function quantiles(a){
  const sorted=a.slice().sort((a,b)=>a-b);
  return [.5,.95,.99].map(p=>sorted[Math.ceil(p*a.length)-1]);
}
const browser=await chromium.launch({channel:'chrome',headless:kind==='headless',
  args:['--no-proxy-server']});
try{
  const cdp=await browser.newBrowserCDPSession();
  const cpu=async()=> (await cdp.send('SystemInfo.getProcessInfo')).processInfo
    .reduce((sum,p)=>sum+p.cpuTime,0);
  const page=await browser.newPage({viewport:{width:1440,height:850},deviceScaleFactor:2});
  page.setDefaultTimeout(20000);
  const errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  await page.route('**/app.js*',async route=>{
    const response=await route.fetch();
    const code=await response.text();
    await route.fulfill({response,body:code+'\n;('+install.toString()+
      ")(arena,timed=>{hud=timed('hud',hud);map=timed('map',map)});"});
  });
  const pause=ms=>page.waitForTimeout(ms);
  const press=key=>page.keyboard.press(key);
  await page.goto(url);
  await page.waitForFunction(()=>document.querySelector('#seatLabel').textContent==='红方 01');
  await pause(1800);
  async function measure(mode,action=async()=>{}){
    const gpu=[];
    const timer=setInterval(async()=>{
      if(process.platform!=='darwin')return;
      const {stdout}=await promisify(execFile)('ioreg',['-r','-c','IOAccelerator'],{maxBuffer:4194304});
      const m=stdout.match(/"Device Utilization %"=(\d+)/);
      if(m)gpu.push(+m[1]);
    },500);
    const before=await cpu();
    await page.evaluate(()=>probe.reset());
    try{
      await Promise.all([pause(+seconds*1000),action()]);
    }finally{clearInterval(timer)}
    const {ms,times,frames,stats,packets,bytes,...meta}=await page.evaluate(()=>probe.read());
    assert.ok(stats.length>2&&packets.length>2&&!meta.error);
    assert.equal(meta.nav,mode==='auto');
    const sim=stats.at(-1).t-stats[0].t;
    const counts={};
    for(const k of ['calls','triangles','points','lines','geometries','textures'])
      counts[k]=mean(stats.map(x=>x[k]));
    console.log(JSON.stringify({profile,kind,mode,version:browser.version(),ms,...meta,
      hz:sim*500000/ms,fps:frames.length*1000/frames.reduce((a,b)=>a+b),
      frame:quantiles(frames),over50:frames.filter(x=>x>50).length,
      dropped120:frames.reduce((n,x)=>n+Math.max(0,Math.round(x*.12)-1),0),
      dropped60:frames.reduce((n,x)=>n+Math.max(0,Math.round(x*.06)-1),0),
      msg_s:packets.length*1000/ms,KB_s:bytes/ms,bytes_msg:bytes/packets.length,
      gaps:quantiles(packets.slice(1).map((t,i)=>t-packets[i])),
      times:Object.fromEntries(Object.entries(times).map(([k,v])=>[k,mean(v)])),
      counts,gpu:mean(gpu),chromeCpu:((await cpu())-before)*100000/ms,errors}));
  }
  const pulses=Number(process.env.PERF_PULSES||0);
  if(pulses){
    // Optional repeated key-to-visible-motion test. Wait for a full stop in
    // simulation time between trials, independent of the real-time factor.
    await measure('pulses',async()=>{
      for(let i=0;i<pulses;i++){
        await page.waitForFunction(()=>probe.still());
        await page.keyboard.down('w');
        await page.waitForFunction(n=>probe.moved(n),i);
        await page.keyboard.up('w');
        await page.keyboard.down('Space');
        await page.waitForFunction(()=>probe.still());
        await page.keyboard.up('Space');
        await pause(100+i*13);
      }
    });
  }else{
    await play();
  }
  async function play(){
    await measure('idle');
    await press('m');
    await page.locator('#sentryPanel').waitFor();
    await measure('manual',async()=>{
      await page.keyboard.down('w');await page.keyboard.down('f');
      await pause(700);
      await page.mouse.move(700,435);await page.mouse.down();
      await page.mouse.move(830,460,{steps:12});await page.mouse.up();
      await page.keyboard.up('w');await page.keyboard.up('f');
      for(const k of ['a','s','d']){
        await page.keyboard.down(k);await pause(400);await page.keyboard.up(k);
      }
    });
    await press('m');await press('o');
    await page.locator('#operatorHud').waitFor();
    await pause(500);await measure('operator');
    await press('Escape');await press('v');await press('v');
    await pause(500);await measure('bird');
    await press('v');await page.click('#seatBtn');
    await page.selectOption('#navMode','autonomous');await page.click('#navEnable');
    await page.waitForFunction(()=>probe.read().nav);
    await pause(1400);await measure('auto');
    await page.click('#seatBtn');await page.click('#navOff');
    await page.waitForFunction(()=>!probe.read().nav);
  }
  assert.deepEqual(errors,[]);
}finally{await browser.close()}
