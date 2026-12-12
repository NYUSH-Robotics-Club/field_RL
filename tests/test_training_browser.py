"""Exercise a dedicated empty UL3 test room. No media capture."""
import argparse
import json
from pathlib import Path


def main():
    from playwright.sync_api import sync_playwright
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dedicated-url',required=True)
    parser.add_argument('--assembly',type=Path)
    parser.add_argument('--report',type=Path)
    args=parser.parse_args()
    base=args.dedicated_url.rstrip('/')+'/'
    with sync_playwright() as pw:
        browser=pw.webkit.launch()
        page=browser.new_page(viewport={'width':1366,'height':768})
        page.set_default_timeout(10000)
        status=page.request.get(base+'api/status').json()
        if status['clients'] or status['mode']!='drive' or status['field']!='ul3' or status['free']:
            raise RuntimeError('Use an empty dedicated UL3 test room in match mode')
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto(base)
        q=page.locator
        click=page.click
        page.wait_for_function("document.querySelector('#seatLabel').textContent==='红方 01'")
        page.keyboard.press('k')
        if args.assembly:
            with page.expect_file_chooser() as selected:click('#fileChoice')
            selected.value.set_files(str(args.assembly))
        else: click('#cboardSample')
        click('#controllerCheck')
        page.wait_for_function("!!document.querySelector('#checkResult').dataset.status")
        print(q('#checkResult').text_content())
        assert q('#checkResult').get_attribute('data-status')=='passed'
        with page.expect_download() as artifact:click('#exportCheck')
        report=json.loads(artifact.value.path().read_text())
        assert report['failed']==0 and len(report['samples'])==256
        if args.report:artifact.value.save_as(args.report)
        click('#applyVehicle')
        q('#vehicleDialog').wait_for(state='hidden')
        click('#field')
        assert q('#practiceBall').is_hidden()
        click('[data-timing=free]');click('#apply')
        page.wait_for_function("document.getElementById('phase').textContent==='自由训练'")
        click('#field');click('#practiceBall');click('#apply')
        page.wait_for_function("document.getElementById('ballState').textContent==='开启'")
        assert '轻型' in q('#vehicleName').text_content()
        click('#sensorsBtn');click('[data-page=score]')
        page.wait_for_function("document.getElementById('contactLog').textContent.includes('地面')")
        page.keyboard.down('w')
        try:page.wait_for_function("document.getElementById('contactLog').textContent.includes('红方 01')")
        finally:page.keyboard.up('w')
        print(q('#contactLog').text_content())
        click('#closeLab')
        page.keyboard.press('o')
        q('#operatorHud').wait_for()
        assert q('[data-ref=phase]').text_content()=='自由训练'
        page.keyboard.press('Escape')
        click('#field');click('[data-timing=match]');click('#apply')
        page.wait_for_function("document.getElementById('phase').textContent==='控制度'")
        assert q('#practiceBall').is_hidden() and q('#red').inner_text()==q('#blue').inner_text()=='600'
        assert q('#ballState').text_content()=='关闭'
        assert not errors,errors
        print('PASS')
        browser.close()


if __name__=='__main__':
    main()
