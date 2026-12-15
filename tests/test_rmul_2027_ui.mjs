// OPERATOR_PYTHON uses the same isolated Chrome setup as test_operator_vision.
import assert from 'node:assert/strict';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {createRequire} from 'node:module';
import {createInterface} from 'node:readline';
import test from 'node:test';

test('UL3 referee purchases use the same live balance and shortcuts in both HUDs',
  {skip:!process.env.OPERATOR_PYTHON,timeout:90000},async t=>{
  const room=spawn(process.env.OPERATOR_PYTHON,['-c',
    'from tests.test_rmul_2027_rules import serve_shop_fixture; serve_shop_fixture()'],
    {cwd:new URL('../',import.meta.url),stdio:['pipe','pipe','inherit']});
  const done=once(room,'exit');
  let browser;
  t.after(async()=>{
    room.stdin.end();
    await browser?.close();
    await done;
  });
  const output=createInterface({input:room.stdout});
  const [address]=await Promise.race([once(output,'line'),done.then(()=>{throw Error('Room failed to start')})]);
  assert.equal(new URL(address).hostname,'127.0.0.1');
  const {chromium}=createRequire(import.meta.url)('playwright');
  browser=await chromium.launch({channel:process.env.CHROME_CHANNEL||'chrome',
    args:['--enable-unsafe-swiftshader','--enable-webgl','--no-proxy-server']});
  const page=await browser.newPage({viewport:{width:1440,height:850}});
  page.setDefaultTimeout(15000);
  const errors=[],requests=[];
  let own;
  page.on('pageerror',e=>errors.push(e.message));
  page.on('console',m=>{if(m.type()==='error')errors.push(m.text())});
  page.on('websocket',ws=>{
    ws.on('framesent',({payload})=>{
      const m=JSON.parse(payload);
      if(['buyRevive','buyAmmo'].includes(m.type))requests.push(m);
    });
    ws.on('framereceived',({payload})=>{
      const m=JSON.parse(payload);
      if(m.type==='state'&&m.ready)own=m.cars[0].referee;
      if(m.type==='error'||m.error)errors.push(m.message||m.error);
    });
  });
  const q=s=>page.locator(s),press=k=>page.keyboard.press(k);
  const balance=n=>page.waitForFunction(n=>document.querySelector('#teamGold').textContent===String(n),n);
  await page.goto(address);
  await q('#surface #buyAmmo:enabled').waitFor();
  await balance(200);
  assert.match(await q('#buyAmmo').innerText(),/买弹 \+10 \(10金\)/);
  await press('h');
  await press('Alt+t');
  await q('#buyAmmo').click();
  await balance(190);
  assert.equal(own.ammo,10);
  await page.keyboard.down('t');
  await page.keyboard.down('t'); // auto-repeat must never spend twice
  await page.keyboard.up('t');
  await balance(180);
  assert.equal(own.ammo,20);
  await press('p');
  await q('#stop').waitFor();
  assert.equal(await q('#buyAmmo').isDisabled(),true);
  await press('t');
  await press('h');
  await press('p');
  await q('#buyAmmo:enabled').waitFor();
  for(const operator of [false,true]){
    if(operator){
      await press('o');
      await q('#operatorHud #buyAmmo:enabled').waitFor();
      if(process.env.SHOP_SCREENSHOT)await page.screenshot({path:process.env.SHOP_SCREENSHOT+'-operator.png'});
      const previous=own.team_gold;
      await press('t');
      await balance(previous-10);
      await q('#buyAmmo').click();
      await balance(previous-20);
      assert.equal(own.ammo,40);
      // Leave the friendly pad and wait out its two-second activation grace.
      await page.keyboard.down('w');
      try{await q('#buyAmmo:disabled').waitFor()}
      finally{await page.keyboard.up('w')}
      assert.ok(!own.in_supply_zone&&!own.supply_active);
    }else if(process.env.SHOP_SCREENSHOT){
      await page.screenshot({path:process.env.SHOP_SCREENSHOT+'-desktop.png'});
    }
    const before=own.team_gold;
    room.stdin.write('defeat\n');
    await q('#buyRevive:enabled').waitFor();
    assert.match(await q('#defeatNotice').innerText(),/已阵亡.*补给区.*H 金币买活/);
    if(operator){
      assert.match(await q('#defeatNotice').innerText(),/低速开回己方基地/);
      if(process.env.SHOP_SCREENSHOT)await page.screenshot({path:process.env.SHOP_SCREENSHOT+'-defeated.png'});
    }
    assert.ok(own.dead&&own.limp_home&&own.can_buy_revive);
    assert.equal(await q('#buyAmmo').isDisabled(),true);
    await press('t');
    if(operator)await press('h');
    else await q('#buyRevive').click();
    await q('#defeatNotice').waitFor({state:'hidden'});
    assert.ok(!own.dead&&!own.limp_home&&own.hp>=70);
    assert.equal(own.weak,operator);
    assert.ok(own.team_gold<before);
    assert.equal(await q('#buyRevive').isDisabled(),true);
  }
  assert.deepEqual(requests.map(m=>m.type),['buyAmmo','buyAmmo','buyRevive','buyAmmo','buyAmmo','buyRevive']);
  assert.ok(requests.every(m=>m.seat===0));
  await press('Escape');
  await q('#surface #matchShop').waitFor();
  await q('#seatBtn').click();
  await q('#spectate').click();
  await q('#matchShop').waitFor({state:'hidden'});
  assert.deepEqual(errors,[]);
});
