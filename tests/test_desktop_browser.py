"""Optional end-to-end desktop checks. Requires an empty throwaway UL3 room.
This test overwrites the test room's most recent UL3 standard recording."""
import argparse
import json
from pathlib import Path
from struct import unpack

def main():
    from playwright.sync_api import sync_playwright
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--dedicated-url',required=True)
    cli.add_argument('--output',type=Path,required=True)
    cli.add_argument('--engine',choices=['chromium','webkit'],default='chromium')
    opt=cli.parse_args()
    dest=opt.output
    dest.mkdir(parents=True,exist_ok=True)
    url=opt.dedicated_url.rstrip('/')+'/'
    errors=[]
    with sync_playwright() as pw:
        args=['--enable-unsafe-swiftshader','--enable-webgl','--use-angle=swiftshader',
              '--ignore-gpu-blocklist','--no-proxy-server'] if opt.engine=='chromium' else []
        b=getattr(pw,opt.engine).launch(args=args)
        print(opt.engine,b.version)
        d=b.new_page(viewport={'width':1440,'height':850},device_scale_factor=1)
        stat=d.request.get(url+'api/status').json()
        assert stat['clients']==0 and stat['field']=='ul3' and stat['profile']=='sample' and stat['ok']
        d.on('pageerror',lambda e:errors.append(str(e)))
        d.set_default_timeout(15000)
        d.goto(url,wait_until='domcontentloaded')
        ui=d.locator
        def shot(n):
            d.screenshot(path=str(dest/(n+'.png')))
        ui('#banner').wait_for(state='hidden')
        d.wait_for_function("document.querySelector('#seatLabel').textContent==='红方 01'")
        assert ui('#inviteBtn').count()==0
        d.wait_for_timeout(650)
        err=d.evaluate("""async()=>{const m=(await WebAssembly.instantiate(await (await fetch('/team.wasm')).arrayBuffer(),{})).instance.exports;
        let max=0;for(let i=0;i<128;i++){const k=b=>i>>b&1,f=k(0)-k(1),l=k(2)-k(3),r=k(4)-k(5),boost=k(6),n=Math.max(1,Math.hypot(f,l)),s=boost?1:.5;
        m.step(.04,0,0,f,l,r,boost,0);max=Math.max(max,Math.abs(f/n*.9*s-m.forward()),Math.abs(l/n*.9*s-m.left()),Math.abs(r*1.2*s-m.ccw()));}
        return max}""")
        assert err<1e-6
        print('128 movement combinations, max error',err)
        for mode in ('team','comfort','custom'):
            ui('#programBtn').click()
            ui('#driveModule').select_option(mode)
            if mode=='custom':
                ui('#driveFile').set_input_files(str(Path(__file__).resolve().parents[1]/'web/team.wasm'))
            ui('#driveApply').click()
            ui('#driveDialog').wait_for(state='hidden')
            d.keyboard.down('w')
            d.wait_for_timeout(1100)
            v=float(ui('#speed').inner_text())
            print('move',mode,v)
            d.keyboard.up('w')
            assert v>.12 and ui('#programBtn').get_attribute('data-on')=='1'
            d.evaluate("window.dispatchEvent(new Event('blur'))")
            d.wait_for_timeout(700)
            assert ui('#programBtn').get_attribute('data-on') is None
        ui('#programBtn').click()
        ui('#driveModule').select_option('custom')
        ui('#driveFile').set_input_files(dict(name='bad.wasm',mimeType='application/wasm',buffer=b'bad'))
        ui('#driveApply').click()
        d.wait_for_function("document.querySelector('#driveInfo').textContent.includes('无效')")
        ui('#driveDialog button').first.click()
        print('invalid module rejected')
        ui('#sensorsBtn').click()
        d.wait_for_function('!document.querySelector("#cloudFile").disabled')
        print('lidar',ui('#cloudInfo').inner_text(),ui('#inertial').inner_text())
        d.wait_for_function("document.querySelector('#cloudInfo').textContent.includes('Hz')")
        print('desktop refresh',ui('#cloudInfo').inner_text())
        shot('desktop-cloud')
        with d.expect_download() as download:
            ui('#cloudFile').click()
        frame=json.loads(download.value.path().read_text())
        assert len(frame['range_mm'])==43200 and len(frame['xyz'])==3*frame['count']
        ui('#fullDepth').uncheck()
        d.wait_for_function("document.querySelector('#cloudInfo').textContent.includes('/ 1200 ')")
        ui('#fullDepth').check()
        for value in ['odin1-lite','mid360']:
            ui('#laser').select_option(value)
            d.wait_for_function('!document.querySelector("#cloudFile").disabled')
            print(value,ui('#cloudInfo').inner_text())
        ui('[data-page=vision]').click()
        d.wait_for_function("document.querySelector('#visionInfo').textContent.includes('42')")
        print('vision',ui('#visionInfo').inner_text())
        shot('desktop-vision')
        with d.expect_download(timeout=24000) as item:
            ui('#fullFile').click()
        size=unpack('>II',item.value.path().read_bytes()[16:24])
        print('native png',size)
        assert size==(3072,2048)
        ui('#chart').select_option('none')
        d.wait_for_function("document.querySelector('#visionInfo').textContent.includes('未检出')")
        ui('[data-page=score]').click()
        ui('#score').wait_for(state='visible')
        assert ui('[data-page=score]').inner_text()=='控区'
        assert ui('#score [data-side]').count()==0
        for timing,metric in [('free','累计控区时间'),('match','控制度')]:
            button=ui('[data-timing='+timing+']')
            if button.get_attribute('aria-pressed')!='true':
                ui('#field').click()
                button.click()
                ui('#apply').click()
            d.wait_for_function("metric=>document.querySelector('#pointsType').textContent===metric",arg=metric)
            assert ui('#score .audit').is_visible()==(timing=='match')
            assert ui('#seatLabel').inner_text()=='红方 01'
        for zone in ('红方高地控制区','中央控制区','蓝方高地控制区'):
            assert zone in ui('#history').inner_text()
        assert [ui('#team'+i).inner_text() for i in '01']==['600','600']
        ui('#record').click()
        d.wait_for_function("document.querySelector('#phase').textContent.includes('录制')")
        d.wait_for_function("t=>document.querySelector('#clock').textContent!==t",arg=ui('#clock').text_content())
        ui('#record').click()
        d.wait_for_function("!document.querySelector('#phase').textContent.includes('录制') && !document.querySelector('#replay').disabled")
        ui('#replay').click()
        d.wait_for_function("!document.querySelector('#timeline').hidden")
        ref=d.request.get(url+'api/replay').json()
        first,last=ref['frames'][0],ref['frames'][-1]
        assert first['t']<last['t'] and first['scores']==last['scores']==[600,600]
        scores={'schema':'rm.scores.v1','field':'ul3','events':[
            dict(t=first['t'],scores=[600,600]),dict(t=last['t'],scores=[599,600],note='测试对照')]}
        ui('#auditFile').set_input_files(dict(name='scores.json',mimeType='application/json',
                                              buffer=json.dumps(scores).encode()))
        d.wait_for_function('!document.querySelector("#auditOut").disabled')
        with d.expect_download() as audit:
            ui('#auditOut').click()
        report=json.loads(audit.value.path().read_text())
        print('audit',report['different'],'of',len(report['points']))
        assert report['different']==1 and [p['diff'] for p in report['points']]==[[0,0],[1,0]]
        shot('desktop-review')
        print('errors',errors)
        assert not errors
        b.close()

if __name__=='__main__':
    main()
