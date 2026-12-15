// Set OPERATOR_PYTHON to the simulator's Python. The fixture binds an ephemeral
// loopback port and changes only UL3 spawn poses. All input and RGB data are live.
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {createRequire} from 'node:module';
import {createInterface} from 'node:readline';
import test from 'node:test';

test('live mixed operator camera, prediction, subscription and controls',
  {skip:!process.env.OPERATOR_PYTHON,timeout:90000},async t=>{
  const server=spawn(process.env.OPERATOR_PYTHON,['-c',
    'from tests.test_operator_vision import serve_browser_fixture; serve_browser_fixture()'],
    {cwd:new URL('../',import.meta.url),stdio:['pipe','pipe','inherit']});
  const done=once(server,'exit');
  let browser,peer;
  t.after(async()=>{
    peer?.close();
    await browser?.close();
    server.stdin.end();
    await done;
  });
  const lines=createInterface({input:server.stdout});
  const [address]=await Promise.race([once(lines,'line'),done.then(()=>{throw Error('Room failed to start')})]);
  const url=new URL(address);
  assert.equal(url.hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||'chrome',
    args:['--enable-unsafe-swiftshader','--enable-webgl','--no-proxy-server']});
  const page=await browser.newPage({viewport:{width:1600,height:960}});
  page.setDefaultTimeout(15000);
  const messages=[],errors=[];
  let state;
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('websocket',ws=>{
    ws.on('framesent',({payload})=>messages.push(JSON.parse(payload)));
    ws.on('framereceived',({payload})=>{
      const msg=JSON.parse(payload);
      if(msg.type==='state')state=msg;
      if(msg.type==='error'||msg.error)errors.push(msg.message||msg.error);
    });
  });
  const q=s=>page.locator(s),press=k=>page.keyboard.press(k);
  const toggle=(name,on)=>q(`[data-ref=${name}][aria-pressed="${on}"]`).waitFor();
  async function track(){
    await q('[data-ref=weights]').filter({hasText:'权重已加载'}).waitFor();
    await q('.op-kalman').waitFor();
  }
  await page.goto(url.href);
  await q('#seatLabel').filter({hasText:/^红方 01$/}).waitFor();
  await press('o');await track();
  assert.deepEqual([state.field,state.profile],['ul3','mixed']);
  await toggle('vision',true);await toggle('assist',false);
  const hud=state.cars[0].armorVision;
  assert.ok(hud.meta.weights_loaded&&hud.track.valid&&hud.detections.length);
  assert.equal(await q('.op-detection:visible').count(),hud.detections.length);
  assert.match(await q('[data-ref=timing]').innerText(),/30 FPS · 33 ms/);
  const position=()=>q('.op-kalman').evaluate(g=>{
    const {e:x,f:y}=g.getCTM();
    return [x/innerWidth,y/innerHeight];
  });
  const [x,y]=await position();
  assert.ok(Math.abs(x-.5)<.01&&y>.54&&y<.8);
  await page.setViewportSize({width:1100,height:760});
  await page.waitForFunction(y=>Math.abs(document.querySelector('.op-kalman').getCTM().f/innerHeight-y)<.01,y);
  assert.ok(Math.abs((await position())[0]-x)<.01);
  await page.setViewportSize({width:1600,height:960});
  await press('n');await toggle('vision',false);
  await q('.op-vision-overlay').waitFor({state:'hidden'});
  await q('[data-ref=vision]').click();await track();
  await press('j');await toggle('assist',true);
  assert.equal(state.cars[0].armorVision.assist,true);
  await q('[data-ref=assist]').click();await toggle('assist',false);
  assert.ok(!messages.some(m=>m.type==='exchange'));
  await page.mouse.move(1400,720);
  if(process.env.OPERATOR_SCREENSHOT)await q('.op-event').waitFor({state:'hidden'});
  // A second real client moves Blue 01 laterally, separating the prediction
  // diamond from the current track without editing the HUD or any packets.
  peer=new WebSocket(new URL('/ws',url).href.replace('http:', 'ws:'));
  await once(peer,'open');
  peer.send(JSON.stringify({type:'seat',i:3}));
  const move=setInterval(()=>peer.send(JSON.stringify({type:'input',l:-.9})),50);
  try{
    await page.waitForFunction(()=>document.querySelector('.op-vector').getTotalLength()>56 &&
      document.querySelector('.op-detection').getClientRects().length>0);
    await q('.op-prediction').waitFor();
    assert.ok(state.cars[0].armorVision.track.speed_mps>.2);
    if(process.env.OPERATOR_SCREENSHOT)await page.screenshot({path:process.env.OPERATOR_SCREENSHOT});
  }finally{clearInterval(move)}
  await press('Escape');
  await q('#operatorHud').waitFor({state:'hidden'});
  const vision=()=>messages.filter(m=>m.type==='armorVision');
  assert.deepEqual(vision().map(m=>[m.seat,m.enabled]),[[0,true],[0,false],[0,true],[0,false]]);
  assert.deepEqual(messages.filter(m=>m.type==='armorAssist'),[
    {type:'armorAssist',enabled:true},{type:'armorAssist',enabled:false}]);
  await q('#seatBtn').click();
  await q('#cars .row:nth-child(6) button:last-child').click();
  await q('#seatLabel').filter({hasText:'观战'}).waitFor();
  await press('o');await track();
  assert.deepEqual(vision().at(-1),{type:'armorVision',seat:5,enabled:true});
  assert.equal(await q('[data-ref=assist]').isVisible(),false);
  assert.equal(state.cars[5].armorVision.meta.profile,'heavy');
  await press('o');
  await q('#operatorHud').waitFor({state:'hidden'});
  assert.deepEqual(vision().at(-1),{type:'armorVision',seat:5,enabled:false});
  assert.deepEqual(errors,[]);
});
