"""Exercise the desktop-only cockpit, assembly import and optional geometry.

Use a dedicated empty room. This test resets and changes the field.
"""
import argparse
import json
from pathlib import Path


def main():
    from playwright.sync_api import sync_playwright
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--dedicated-url',required=True)
    cli.add_argument('--engine',choices=['webkit','chromium'],default='webkit')
    cli.add_argument('--output',required=True,type=Path)
    cli.add_argument('--full-mesh',action='store_true')
    opt=cli.parse_args()
    opt.output.mkdir(parents=True,exist_ok=True)
    base=Path(__file__).resolve().parents[1]
    url=opt.dedicated_url.rstrip('/')+'/'
    with sync_playwright() as pw:
        args=['--enable-unsafe-swiftshader','--enable-webgl','--use-angle=swiftshader',
              '--ignore-gpu-blocklist','--no-proxy-server'] if opt.engine=='chromium' else []
        browser=getattr(pw,opt.engine).launch(args=args)
        d=browser.new_page(viewport={'width':1440,'height':850},device_scale_factor=1)
        errors=[]
        print(opt.engine,browser.version)
        d.on('pageerror',lambda e:(errors.append(str(e)),print('Page error',e)))
        d.set_default_timeout(15000)
        status=d.request.get(url+'api/status').json()
        if status['clients'] or status['mode']!='drive':raise RuntimeError('Dedicated empty room needed')
        d.goto(url,wait_until='domcontentloaded')
        q=d.locator
        def shot(tag):
            d.screenshot(path=str(opt.output/(tag+'.png')))
        def loaded():
            q('#banner').wait_for(state='hidden',timeout=25000)
            d.wait_for_function("document.getElementById('seatLabel').textContent==='红方 01'")
            d.wait_for_timeout(500)
        def switch(field):
            q('#field').click();q('[data-field="'+field+'"]').click()
            q('#apply').click()
            d.wait_for_function('v=>document.getElementById("fieldName").textContent.includes(v)',arg={'ul3':'3V3','uc':'RMUC','ul1':'1V1'}[field],timeout=25000)
            loaded()
        def drive():
            d.keyboard.down('w');d.wait_for_timeout(860)
            # The hidden desktop HUD stops updating in operator view.
            display = '#operatorHud [data-ref="speed"]' if q('#operatorHud').is_visible() else '#speed'
            val=float(q(display).inner_text())
            print('W speed',val)
            d.keyboard.up('w')
            return val
        def upload(path):
            q('#programBtn').click();q('#driveVehicle').click()
            with d.expect_file_chooser() as fc:q('#fileChoice').click()
            fc.value.set_files(str(base/'profiles'/path))
            q('#applyVehicle').click()
            q('#vehicleDialog').wait_for(state='hidden')
            d.wait_for_function("document.querySelector('#vehicleName').textContent.includes('轻型')")
        try:
            loaded()
            if status['field']!='ul3':switch('ul3')
            q('#resetBtn').click();q('#apply').click()
            d.wait_for_timeout(600)
            for view,ctrl in [('cboardSample','C 板'),('ethercatSample','EtherCAT')]:
                q('#programBtn').click();q('#driveVehicle').click();q('#'+view).click()
                q('#applyVehicle').click();q('#vehicleDialog').wait_for(state='hidden')
                assert ctrl in q('#programBtn').get_attribute('title')
                v=drive()
                assert .50<v<.95,(view,v)
                d.wait_for_timeout(400)
                q('#resetBtn').click();q('#apply').click();d.wait_for_timeout(650)
                print('module',ctrl)
            upload('import-example.json')
            assert .57<drive()<.93
            d.wait_for_timeout(480)
            upload('demo.rmcar.json')
            print('controller',q('#programBtn').get_attribute('title'))
            assert q('#programBtn').get_attribute('data-on')=='1'
            q('#operatorBtn').click()
            q('#operatorHud').wait_for()
            assert q('header').is_hidden()
            assert .29<drive()<.56
            assert q('#programBtn').get_attribute('data-on')=='1'
            d.keyboard.down('q');d.wait_for_timeout(1650);d.keyboard.up('q')
            d.wait_for_timeout(650)
            print('operator',q('[data-ref=model]').inner_text(),q('[data-ref=ctrl]').inner_text(),q('[data-ref=link]').inner_text())
            d.keyboard.down('w')
            d.wait_for_timeout(650)
            shot('operator')
            d.keyboard.up('w')
            d.keyboard.press('u')
            q('#teamUI').wait_for()
            shot('team-layer')
            d.keyboard.press('Escape')
            q('#operatorHud').wait_for(state='hidden')
            assert q('header').is_visible()
            d.keyboard.press('o')
            q('#operatorExit').click()
            q('#field').click();q('#controlsEntry').click();q('#combinedSample').click()
            q('#applyVehicle').wait_for()
            d.wait_for_function("!document.getElementById('applyVehicle').disabled")
            shot('vehicle')
            q('#vehicleDialog button').first.click()
            q('#field').click()
            if '关闭' in q('#reliefLabel').text_content():
                q('#relief').click();q('#apply').click()
                d.wait_for_function("document.querySelector('#reliefLabel').textContent==='开启'")
                loaded()
            else:q('#field').click()
            print('UL3 relief',q('#reliefLabel').text_content())
            assert .29<drive()<.56
            if opt.full_mesh:
                switch('uc')
                print('UC loaded')
                q('#field').click();q('#sourceMesh').click()
                q('#banner').wait_for(state='hidden',timeout=50000)
                d.wait_for_function("document.querySelector('#sourceLabel').textContent.includes('349')")
                d.wait_for_timeout(1200)
                q('[data-camera="2"]').click()
                d.wait_for_timeout(800)
                shot('uc-source')
                print('UC original',q('#sourceLabel').text_content(),q('#fps').inner_text())
            assert not errors, errors
            print('PASS')
        except Exception:
            print('Status',q('#vehicleStatus').text_content(),q('#banner').text_content())
            shot('failure')
            raise
        finally:
            browser.close()


if __name__=='__main__':
    main()
