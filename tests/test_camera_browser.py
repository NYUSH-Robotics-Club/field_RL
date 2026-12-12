"""Optional headless camera integration test. See docs/camera.md."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PAGE = """<!doctype html>
<script type="importmap">{"imports":{"three":"/vendor/three.module.js"}}</script>
<div style="width:640px;height:320px" id="arena"></div><canvas id="preview"></canvas>
<script type="module">
import {CameraLab,cameraProfiles} from './camera.js';
import {Arena} from './arena.js';
const a = new Arena(document.querySelector('#arena'));
const s = new CameraLab(a,document.querySelector('#preview'));
const check = (ok,msg) => { if (!ok) throw new Error(msg) };
const count = (r) => {
  check(r.id === 42 && r.corners.length === 4,'marker decode');
  return r.corners.reduce((x,c) => x+c.x/4,0);
};
window.run = async state => {
  await a.load(state.field);
  a.update(state);
  const visible = () => JSON.stringify([
    a.hall.visible,a.cars.map(o=>o.visible),a.scene.children.length
  ]);
  for (const car of state.cars) {
    a.setView(car.i % 3);
    a.draw(state,car.i,1/30);
    const initial = visible();
    count(s.frame(car.i));
    check(initial === visible() && !a.render.getRenderTarget(), 'scene state leak');
  }
  for (const p of cameraProfiles) {
    const r = s.frame(0,p.id,true);
    count(r);
    check(r.width === p.width/p.scale && r.height === p.height/p.scale, 'preview size');
    check(s.frame(0,p.id,false).id === null, 'phantom marker');
    check(s.frame(0,p.id,true,{noise:0,exposure:0}).id === null, 'marker in darkness');
  }
  const first = count(s.frame(0,undefined,'fixed'));
  const pos = a.cars[0].position.clone();
  a.cars[0].translateY(.04);
  const second = count(s.frame(0,undefined,'fixed'));
  check(second - first > 20, 'stationary marker did not move in image');
  a.cars[0].translateY(.7);
  check(s.frame(0,undefined,'fixed').id === null,'marker outside view');
  a.cars[0].position.copy(pos);
  count(s.frame(0,undefined,'fixed'));
  return {field:state.field, seats:state.cars.length, profiles:cameraProfiles.length};
};
window.finish = () => s.dispose();
</script>"""


def local_response(route):
    path = route.request.url.removeprefix('http://test.local/')
    if not path:
        return route.fulfill(content_type='text/html', body=PAGE)
    base = ROOT if path.startswith('fields/') else ROOT / 'web'
    asset = (base / path).resolve()
    if not asset.is_relative_to(base) or asset.suffix not in {'.js', '.glb'}:
        return route.abort()
    mime = 'text/javascript' if asset.suffix == '.js' else 'model/gltf-binary'
    return route.fulfill(content_type=mime, path=str(asset))


def main():
    from playwright.sync_api import sync_playwright
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--physics', default=sys.executable, help='Python with MuJoCo installed')
    args = cli.parse_args()
    code = ('import json; from arena.world import World, FIELDS; '
            'print(json.dumps([dict(field=f, **World(f).frame()) for f in FIELDS]))')
    states = json.loads(subprocess.check_output([args.physics, '-c', code], cwd=ROOT))
    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=['--enable-unsafe-swiftshader', '--enable-webgl',
                                          '--use-angle=swiftshader', '--ignore-gpu-blocklist'])
        pg = browser.new_page(viewport={'width': 768, 'height': 720})
        errors = []
        pg.on('pageerror', lambda e: errors.append(str(e)))
        pg.route('**/*', local_response)
        pg.goto('http://test.local/')
        pg.wait_for_function('!!window.run', timeout=15000)
        for state in states:
            print(pg.evaluate('s => window.run(s)', state))
        pg.evaluate('window.finish()')
        browser.close()
        if errors:
            raise RuntimeError(errors)


if __name__ == '__main__':
    main()
