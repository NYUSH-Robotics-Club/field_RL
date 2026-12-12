"""Record a dedicated UL3 desktop room with real keyboard and WebSocket inputs.

Install Playwright (WebKit with ffmpeg) and aiohttp in an isolated test venv.
Provide a trusted package built for the example cart, 1.5 m/s and 2.4 rad/s.
Resets the dedicated test room. Never use a live team room for this test.
"""
import argparse
import asyncio
import json
import math
from pathlib import Path
import time
import aiohttp
from playwright.async_api import async_playwright


def yaw(car):
    w,x,y,z=car['q']
    return math.atan2(2*(w*z+x*y),1-2*(z*z+y*y))


async def run(opt):
    dest=opt.output
    dest.mkdir(parents=True,exist_ok=True)
    host=opt.dedicated_url.rstrip('/')+'/'
    async with aiohttp.ClientSession() as conn, async_playwright() as p:
        async with conn.get(host+'api/status') as res:
            status=await res.json()
            if (status['clients'] or status['field']!='ul3' or status['mode']!='drive'
                    or status['profile']!='sample' or status['free']!=opt.practice or not status['ok']):
                raise RuntimeError('Need empty dedicated UL3 room in the selected timing mode')
        browser=await p.webkit.launch()
        size=dict(width=1440,height=810)
        ctx=await browser.new_context(viewport=size,record_video_dir=str(dest),
                                      record_video_size=size,device_scale_factor=1)
        page=await ctx.new_page()
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.set_default_timeout(12000)
        start=time.monotonic()
        records=[]
        marks=[]
        state={}
        blue=[]
        stamp=lambda: round(time.monotonic()-start,3)
        def mark(action):
            marks.append([stamp(),state.get('t'),action])
            print(*marks[-1],flush=True)

        async def view():
            async with conn.ws_connect(host+'ws') as ws:
                await ws.send_json(dict(type='seat',i=3))
                last=-1
                while True:
                    m=await ws.receive_json()
                    if m['type']=='error':raise RuntimeError(m['message'])
                    if m['type']!='state' or not m.get('cars'):continue
                    state.update(m)
                    t=m['t']
                    if last>t or t-last>=.095:
                        last=t
                        records.append(dict(video=stamp(),t=t,free=m['free'],hz=m['hz'],mode=m['mode'],
                                       scores=m['scores'],held=m['heldSeconds'],center=m['zones'][1],
                                       cars=[{k:m['cars'][i][k] for k in ('i','p','v','q')} for i in (0,3)]))
                    if not blue:continue
                    car=m['cars'][3]
                    x,y=car['p'][:2]
                    dx,dy=blue[0][0]-x,blue[0][1]-y
                    c,s=math.cos(yaw(car)),math.sin(yaw(car))
                    r=math.hypot(dx,dy)
                    if r<.09:
                        blue.pop(0)
                        await ws.send_json(dict(type='input',brake=True))
                    else:
                        await ws.send_json(dict(type='input',f=(dx*c+dy*s)/max(.28,r),
                                                l=(dy*c-dx*s)/max(.28,r),boost=True))
        async def until(test,limit=12):
            async with asyncio.timeout(limit):
                while not state or not test():
                    if task.done():await task
                    await asyncio.sleep(.016)
        async def keys(key,predicate,timeout=10):
            mark(key)
            await page.keyboard.down(key)
            try:await until(lambda:predicate(state['cars'][0]),timeout)
            finally:await page.keyboard.up(key)
            await asyncio.sleep(.38)
            print('stop',state['cars'][0]['p'],round(yaw(state['cars'][0]),2))
        click=page.click
        wait=asyncio.sleep
        task=None
        try:
            await page.goto(host,wait_until='domcontentloaded')
            await page.wait_for_function("document.querySelector('#seatLabel').textContent==='红方 01'")
            await wait(.45)
            await click('#resetBtn');await click('#apply');await wait(.4)
            task=asyncio.create_task(view())
            await until(lambda:state['cars'][3]['driver'])
            await click('#programBtn');await click('#driveVehicle')
            if opt.practice:
                await click('#ethercatSample')
                await wait(.8);await click('#applyVehicle')
                await page.locator('#vehicleDialog').wait_for(state='hidden')
                await wait(.6)
                assert await page.locator('#programBtn').get_attribute('data-on')=='1'
                mark('free-ethercat')
                await keys('w',lambda car:car['p'][1]<-1.85)
                await click('[data-camera="2"]')
                await keys('a',lambda car:car['p'][0]>-.84)
                await click('#operatorBtn')
                await keys('s',lambda car:car['p'][1]>-.09)
                await keys('q',lambda car:yaw(car)>-.12,4)
                await until(lambda:state['heldSeconds']['red']>=4)
                mark('free-hold')
                assert state['scores']==[None,None] and state['winner'] is None
                assert 'EtherCAT' in await page.locator('[data-ref=ctrl]').inner_text()
                await page.screenshot(path=dest/'free.png')
                await page.keyboard.press('Escape')
                await click('#sensorsBtn');await click('[data-page=score]')
                await wait(2.1)
                assert '累计控区时间' in await page.locator('#pointsType').inner_text()
                mark('pass')
                return
            async with page.expect_file_chooser() as chooser:await click('#fileChoice')
            await (await chooser.value).set_files(str(opt.car))
            await wait(.9);await click('#applyVehicle')
            await page.locator('#vehicleDialog').wait_for(state='hidden')
            await wait(.7)
            assert await page.locator('#programBtn').get_attribute('data-on')=='1'
            mark('loaded')
            await click('#record')
            await until(lambda:state['mode']=='record')
            await keys('w',lambda car:car['p'][1]<-1.85)
            await click('[data-camera="2"]')
            await keys('a',lambda car:car['p'][0]>-.84)
            blue.extend([(4.75,1.91),(.78,1.91),(.78,.02)])
            mark('blue-start')
            await click('#operatorBtn')
            await keys('s',lambda car:car['p'][1]>-.09)
            await keys('q',lambda car:yaw(car)>-.12,4)
            assert await page.locator('#programBtn').get_attribute('data-on')=='1'
            await until(lambda:state['scores'][1]<=599)
            mark('red-holds')
            await until(lambda:len(state['zones'][1]['active'])==2,18)
            await wait(2)
            mark('contested')
            await page.screenshot(path=dest/'contested.png')
            await page.keyboard.press('u');await wait(1.7);await page.keyboard.press('u')
            await page.keyboard.press('Escape')
            await wait(.65)
            await keys('d',lambda car:car['p'][1]<-2.25)
            mark('red-out')
            await wait(2)
            await click('#operatorBtn')
            await until(lambda:state['zones'][1]['owner'] is None,10)
            mark('neutral')
            await until(lambda:state['scores'][0]<=599,10)
            mark('blue-holds')
            await wait(1)
            assert await page.locator('[data-ref=red]').inner_text()!='600'
            await page.keyboard.press('Escape')
            await click('#record')
            await until(lambda:state['mode']=='drive')
            async with conn.get(host+'api/replay') as res:
                rec=await res.json()
                assert rec['frames'][-1]['scores'][0]<600 and rec['frames'][-1]['scores'][1]<600
                (dest/'drive.json').write_text(json.dumps(rec,ensure_ascii=False,separators=(',',':')))
            await click('#field');await click('[data-timing=free]');await wait(.6);await click('#apply')
            await until(lambda:state['free'] and state['t']<4)
            mark('free')
            await click('#programBtn');await click('#driveVehicle');await click('#ethercatSample')
            await wait(1);await click('#applyVehicle')
            await page.locator('#vehicleDialog').wait_for(state='hidden')
            await click('#operatorBtn')
            await keys('w',lambda car:car['p'][1]<1.25)
            assert 'EtherCAT' in await page.locator('[data-ref=ctrl]').inner_text()
            await wait(1)
            assert not errors,errors
            mark('pass')
        finally:
            if task:
                task.cancel()
                await asyncio.gather(task,return_exceptions=True)
            print('errors',errors)
            if not marks or marks[-1][-1]!='pass':
                print('last state',records[-1:] or '-')
                await page.screenshot(path=dest/'error.png')
            (dest/'capture.json').write_text(json.dumps(dict(marks=marks,trace=records,errors=errors),
                                                        ensure_ascii=False,separators=(',',':')))
            await ctx.close()
            print(await page.video.path())
            await browser.close()


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dedicated-url',required=True)
    mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--car',type=Path)
    mode.add_argument('--practice',action='store_true',help='Start with dedicated room in free mode')
    p.add_argument('--output',required=True,type=Path)
    asyncio.run(run(p.parse_args()))
