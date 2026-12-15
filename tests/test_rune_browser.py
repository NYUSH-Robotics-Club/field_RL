"""Optional live Chromium test. Run as a module from the project root."""
import argparse
import asyncio
import json
import tempfile

from aiohttp.test_utils import TestServer

from arena.session import Room
from server import application
from tools.scene import PROJECT, REVISION


# Check all three shipped paint batches, independent of the browser's GPU.
MESH_CHECK = """async name => {
  const {GLTFLoader}=await import('/vendor/GLTFLoader.js');
  const {mountRune}=await import('/rune.js');
  const {scene}=await new GLTFLoader().loadAsync('/fields/'+name+'.glb');
  const update=mountRune(scene);
  const rotor=scene.getObjectByName('UC Power Rune');
  const display=t=>update({t,powerRune:{panels:[true,false,true,false,false]}});
  display(0);
  const initial=rotor.quaternion.clone();
  const panels=rotor.children.filter(o=>o.isGroup).flatMap(face=>face.children);
  // Check both faces against the three material states used by mountRune.
  const checkLights=(levels)=>{
    if(panels.length!==10 || panels.some((p,i)=>p.material.color.r!==levels[i%5]))
      throw Error(name+': unexpected panel illumination '+panels.map(p=>p.material.color.r));
  };
  checkLights([.85,.055,.85,.055,.055]);
  update({t:0,powerRune:{panels:[true,true,true,true,true]}});
  checkLights([.85,.85,.85,.85,.85]);
  update({t:0,powerRune:{interactive:true,activeIndex:2,panels:[true,false,false,true,false]}});
  checkLights([.85,.055,1.35,.85,.055]);
  update({t:0,powerRune:{interactive:true,activeIndex:1,panels:[true,false,false,false,false]}});
  checkLights([.85,1.35,.055,.055,.055]);
  display(.5);
  if(initial.equals(rotor.quaternion))throw Error('rotor did not move');
  display(0);
  if(!initial.equals(rotor.quaternion))throw Error('rotor did not reset');
  let moving=0;
  for(const part of rotor.children.filter(o=>o.isMesh)){
    const g=part.geometry,other=scene.children.find(o=>o.geometry?.index===g.index);
    if(!other || other.geometry.drawRange.start!==g.drawRange.count ||
       other.geometry.drawRange.count+g.drawRange.count!==g.index.count)
      throw Error('overlap or missing triangles');
    moving+=g.drawRange.count/3;
  }
  return moving;
}"""


async def wait_for_client_field(page, field):
    # The server can switch before the browser receives the new snapshot.
    # The label changes at load start, and the seat menu unlocks after loading.
    await page.wait_for_function("""([field, label]) => {
      const active = document.querySelector('[data-field].active');
      return active?.dataset.field === field &&
             document.querySelector('#fieldName').textContent === label &&
             document.querySelector('#banner').hidden &&
             document.querySelector('#fieldList').hidden &&
             !document.querySelector('#field').disabled &&
             !document.querySelector('#seatBtn').disabled;
    }""", arg=[field, {'uc': 'RMUC 2027', 'ul1': 'RMUL 2027 · 1V1'}[field]])


async def check_live(page, url):
    errors, sent = [], []
    page.on('pageerror', lambda e: errors.append(str(e)))
    page.on('console', lambda m: errors.append(m.text) if m.type == 'error' else None)
    page.on('websocket', lambda ws: ws.on('framesent', lambda data: sent.append(json.loads(data)['type'])))
    page.set_default_timeout(45000)
    await page.goto(url)
    button, panel = page.locator('#runeBtn'), page.locator('#runePanel')
    feed, clock = page.locator('#runeFeed'), page.locator('#runeClock')
    await button.click()
    await panel.wait_for()
    await page.wait_for_selector('[data-camera="1"].selected')
    first = await feed.screenshot()
    lights = page.locator('#runeLights')
    await page.wait_for_function("text=>document.querySelector('#runeLights').textContent!==text",
                                 arg=await lights.text_content())
    assert first != await feed.screenshot(), 'static feed'
    await page.keyboard.press('p')
    await page.wait_for_function("document.querySelector('#runeClock').textContent.includes('暂停')")
    paused = await feed.screenshot()
    frozen = await clock.text_content()
    sent.clear()
    await page.keyboard.press('b')
    await panel.wait_for(state='hidden')
    await page.wait_for_selector('[data-camera="0"].selected')
    await page.keyboard.press('b')
    await panel.wait_for()
    assert paused == await feed.screenshot() and frozen == await clock.text_content()
    assert set(sent) <= {'ping'}, sent
    status = await (await page.request.get(url+'api/status')).json()
    lit = sum(status['powerRune']['panels'])
    assert status['paused'] and await lights.text_content() == f'亮灯 {lit}/5'
    await page.set_viewport_size({'width': 390, 'height': 820})
    box = await panel.bounding_box()
    pause = await page.locator('#stop').bounding_box()
    assert box['x'] + box['width'] < pause['x'], 'pause notice overlaps the inset'
    await page.set_viewport_size({'width': 1120, 'height': 760})

    await page.click('#resetBtn')
    await page.click('#apply')
    await page.wait_for_function("parseFloat(document.querySelector('#runeClock').textContent) < 1.5")
    assert await panel.is_visible()
    await page.click('[data-camera="2"]')
    await panel.wait_for(state='hidden')
    await button.click()
    await wait_for_client_field(page, 'uc')
    for field in ('ul1', 'uc'):
        await page.click('#field')
        await page.click(f'[data-field="{field}"]')
        await page.click('#apply')
        await page.wait_for_function("""async f=>{
          const s=await (await fetch('/api/status')).json();
          return s.ok && s.field===f && !s.loading;
        }""", arg=field)
        await wait_for_client_field(page, field)
        await button.wait_for(state='hidden' if field == 'ul1' else 'visible')
        assert await panel.is_hidden()
        await page.keyboard.press('b')
        assert await panel.is_visible() == (field == 'uc')
    await page.keyboard.press('p')
    await page.locator('#stop').wait_for()
    for mesh, expected in (('uc-lite', 16397), ('uc', 71730), ('uc-source', 547951)):
        assert await page.evaluate(MESH_CHECK, mesh) == expected, mesh
    assert not errors, errors
    print('PASS: live UC, passive toggle, pause, reset, UC → UL1 → UC, all three UC meshes')


async def main(channel):
    from playwright.async_api import async_playwright
    if not (PROJECT / '.cache' / (REVISION + '.zip')).is_file():
        raise SystemExit('UC reference cache required')
    with tempfile.TemporaryDirectory() as tmp:
        server = TestServer(application(Room('uc', tmp, profile='sample')))
        async with server, async_playwright() as pw:
            browser = await pw.chromium.launch(channel=channel, args=[
                '--enable-unsafe-swiftshader', '--use-angle=swiftshader', '--ignore-gpu-blocklist'])
            try:
                page = await browser.new_page(viewport={'width': 1120, 'height': 760})
                await check_live(page, str(server.make_url('/')))
            finally:
                await browser.close()


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--channel', help='Use e.g. chrome for installed Google Chrome')
    asyncio.run(main(cli.parse_args().channel))
