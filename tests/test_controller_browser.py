"""Run against the empty local test room. No recordings, field resets or vehicle changes."""
import argparse
from base64 import b64encode
import json
from pathlib import Path
from struct import pack

URL='http://127.0.0.1:8782/'
ROOT=Path(__file__).resolve().parents[1]


def fixture(step=b'', values=(0.,0.,0.)):
    """A tiny valid WASM module for fixed outputs, trap and timeout test cases."""
    def sized(data):
        assert len(data)<128
        return bytes([len(data)])+data

    names=(b'abi',b'step',b'forward',b'left',b'ccw')
    exports=b'\x05'+b''.join(sized(n)+bytes([0,i]) for i,n in enumerate(names))
    functions=[b'\x41\x01',step]+[b'\x43'+pack('<f',x) for x in values]
    code=b'\x05'+b''.join(sized(b'\x00'+body+b'\x0b') for body in functions)
    types=b'\x03\x60\x00\x01\x7f\x60\x08'+b'\x7d'*6+b'\x7f\x7f\x00\x60\x00\x01\x7d'
    return (b'\x00asm\x01\x00\x00\x00\x01'+sized(types)+b'\x03\x06\x05\x00\x01\x02\x02\x02'
            +b'\x07'+sized(exports)+b'\x0a'+sized(code))


def main():
    from playwright.sync_api import sync_playwright
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', choices=('webkit','chromium'),default='webkit')
    args=parser.parse_args()
    with sync_playwright() as pw:
        flags=['--enable-unsafe-swiftshader','--use-angle=swiftshader'] if args.engine=='chromium' else []
        browser=getattr(pw,args.engine).launch(args=flags)
        page=browser.new_page(viewport={'width':1280,'height':720})
        page.set_default_timeout(12000)
        status=page.request.get(URL+'api/status').json()
        if status['clients'] or status['mode']!='drive' or not status['ok']:
            raise RuntimeError('Only run with an empty local test room')
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto(URL)
        page.wait_for_function("document.querySelector('#seatLabel').textContent==='红方 01'")
        ui=page.locator
        ui('#programBtn').click()
        ui('#driveModule').select_option('team')
        ui('#driveApply').click()
        ui('#driveDialog').wait_for(state='hidden')
        page.keyboard.press('k')
        ui('#vehicleDialog').wait_for()
        ui('#motionSample').click()
        page.wait_for_function("!document.querySelector('#applyVehicle').disabled")
        assert ui('#controllerTest').is_hidden()
        sample=json.loads((ROOT/'profiles/demo.rmcar.json').read_text())
        def run(name,expected,wasm=None):
            if wasm is None:
                ui('#'+name).click()
            else:
                pkg=dict(sample,wasm=b64encode(wasm).decode())
                ui('#vehicleFile').set_input_files(dict(name='check.rmcar.json',
                    mimeType='application/json',buffer=json.dumps(pkg).encode()))
            ui('#controllerCheck').click()
            page.wait_for_function("!document.querySelector('#exportCheck').disabled")
            with page.expect_download() as out:
                ui('#exportCheck').click()
            report=json.loads(out.value.path().read_text())
            print(name,report['status'],report.get('counts'),flush=True)
            assert report['schema']=='rm.drive-check.v1' and report['status']==expected
            assert 'wasm' not in report and 'cars' not in report
            assert ui('#programBtn').get_attribute('data-on')=='1'
            return report
        for name in ('combinedSample','cboardSample','ethercatSample'):
            report=run(name,'passed')
            assert report['combinations']==128 and report['failed']==0
            rows=report['samples']
            assert [(s['mask'],s['phase']) for s in rows]==[(i,p) for i in range(128) for p in ('drive','brake')]
            assert all(s['args'][-1]==1 and s['output']==[0,0,0] for s in rows[1::2])
            assert rows[2]['args'][1:3]==[0,0] and rows[2]['output'][0]>0
        bad=run('limits','failed',fixture(values=(1.2,1.2,-3)))
        assert bad['counts']==dict(brake=144,overLinear=256,overAngular=256,nonFinite=0,exceptions=0)
        nan=run('nonFinite','failed',fixture(values=(float('nan'),0.,0.)))
        assert nan['counts']['nonFinite']==256 and nan['samples'][0]['output'][0]=='NaN'
        trap=run('trap','failed',fixture(step=b'\x00'))
        assert trap['counts']['exceptions']==256
        run('invalid','module',b'bad module')
        imp=b'\x00asm\x01\x00\x00\x00\x01\x04\x01\x60\x00\x00\x02\x07\x01\x01a\x01b\x00\x00'
        run('host imports','imports',imp)
        run('loop','timeout',fixture(step=b'\x03\x40\x0c\x00\x0b'))
        run('combinedSample','passed')
        ui('#vehicleDialog button').first.click()
        assert ui('#programBtn').get_attribute('data-on')=='1'
        assert not errors, errors
        browser.close()


if __name__=='__main__':
    main()
