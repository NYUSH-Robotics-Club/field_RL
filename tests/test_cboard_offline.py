"""Standalone C adapter tests. The optional NYUSH tests link only pure motion code."""
from base64 import b64decode
from hashlib import sha256
from itertools import product
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
CONTROL = ROOT / 'profiles/control'
SOURCE = Path(os.environ.get('RM_REFERENCE_ROOT', ROOT.parent)) / 'research/rm-cboard-control'
CC = shutil.which('clang') or shutil.which('gcc') or shutil.which('cc')
UNIT = 'adapters/chassis/omni_chassis_strategy.c'
INCLUDES = ('core/chassis', 'core/common', 'config')
# NYUSH-Robotics-Club/rm-cboard-control 9abf344f127f7355b65532b9a0aa75e983292ea8.
PINS = {
    UNIT: 'db53c65ea547c8bb745d3bf354addea5292cc9f39ae4b7cfa28de1892164a493',
    'core/chassis/chassis_strategy.h': '3f9917427eded168776667f103f9e9f6c2ea4c3cc0042e91a61142a01346e1a7',
    'core/common/robot_status.h': 'a90d17a53fdf39a308f6337de27e579596c8aa6090e69ff3e7ccda7a8a52793c',
    'config/config_types.h': 'a12d20324b4a8bd64ec2984ffc8e3138695a8dfbb68e9f918ae3c56074e7dd4d',
}

CALLBACK_PROBE = r'''
#include "cboard/cb_demo.h"
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stddef.h>
static unsigned calls, resets;
static int sample(void *ctx, const SimClock *clock, const SimCommand *input,
                  const SimFeedback *fb, SimMotion *out) {
    ++calls;
    assert(clock->dt_s == .04f);
    assert(input->boost == 1 && input->brake == 0);
    assert(fabsf(input->forward - .70710678f) < 1e-6f);
    assert(fabsf(input->left + .70710678f) < 1e-6f);
    out->forward_mps = fb->speed_mps;
    out->left_mps = input->left;
    switch (*(int *)ctx) {
        case 1: return 0;
        case 2: return 1; /* Missing angular output. */
        case 3: out->forward_mps = NAN; break;
        case 4: out->forward_mps = 1.5f; break; /* Combined magnitude too high. */
        case 5: out->ccw_radps = INFINITY; return 1;
        case 6: out->ccw_radps = -2.41f; return 1;
    }
    out->ccw_radps = fb->yaw_radps;
    return 1;
}
static void reset(void *ctx) { (void)ctx; ++resets; }
static void zero(const SimMotion *m) {
    assert(!m->forward_mps && !m->left_mps && !m->ccw_radps);
}
int main(void) {
    int mode=0;
    SimDrive drive={{0}, &mode, sample, reset, 1.5f, 2.4f};
    SimCommand command={1,-1,0,1,0};
    SimFeedback feedback={.5f,-.3f,.01f};
    SimMotion out;
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_OK);
    assert(calls==1 && drive.clock.step==1 && drive.clock.elapsed_us==40000);
    assert(out.forward_mps==.5f && out.ccw_radps==-.3f);
    for(mode=1;mode<=6;mode++) {
        out=(SimMotion){1,1,1};
        assert(sim_drive_step(&drive,.04f,command,feedback,&out)==
               (mode==1?SIM_DRIVE_REJECTED:SIM_DRIVE_BAD_OUTPUT));
        zero(&out);
    }
    assert(calls==7 && resets==6 && drive.clock.elapsed_us==280000);
    assert(sim_drive_step(&drive,.25f,command,feedback,&out)==SIM_DRIVE_STALE);
    feedback.age_s=.25f;
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_STALE);
    feedback.age_s=0;
    command.brake=1;
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_IDLE);
    command=(SimCommand){0};
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_IDLE);
    unsigned long long step=drive.clock.step;
    assert(sim_drive_step(&drive,NAN,command,feedback,&out)==SIM_DRIVE_INVALID);
    assert(sim_drive_step(&drive,0,command,feedback,&out)==SIM_DRIVE_INVALID);
    command.forward=1.1f;
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_INVALID);
    command.forward=1;
    feedback.yaw_radps=NAN;
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_INVALID);
    feedback.yaw_radps=0;
    feedback.speed_mps=-1;
    assert(sim_drive_step(&drive,.04f,command,feedback,&out)==SIM_DRIVE_INVALID);
    feedback.speed_mps=0;
    assert(sim_drive_step(NULL,.04f,command,feedback,&out)==SIM_DRIVE_INVALID);
    assert(sim_drive_step(&drive,.04f,command,feedback,NULL)==SIM_DRIVE_INVALID);
    assert(step==drive.clock.step && calls==7);
    zero(&out);

    DemoState state={0};
    SimDrive demo={{0},&state,demo_update,demo_reset,DEMO_LINEAR_MPS,DEMO_ANGULAR_RADPS};
    command.ccw=-1;
    for (unsigned boost=0;boost<=1;boost++) {
        command.boost=boost;
        command.brake=0;
        for(int i=0;i<6;i++)assert(sim_drive_step(&demo,.04f,command,feedback,&out)==SIM_DRIVE_OK);
        assert(out.forward_mps==(boost ? 1.5f : .75f));
        assert(out.ccw_radps==(boost ? -2.4f : -1.2f));
        command.brake=1;
        assert(sim_drive_step(&demo,.04f,command,feedback,&out)==SIM_DRIVE_IDLE);
        zero(&out);assert(!state.active_s);
    }
    command.brake=0;
    feedback.speed_mps=1.5f;
    assert(sim_drive_step(&demo,.04f,command,feedback,&out)==SIM_DRIVE_OK);
    assert(out.forward_mps==0 && out.ccw_radps<0);
    return 0;
}
'''

NYUSH_PROBE = r'''
#include "cboard/nyush_omni.h"
#include <stdio.h>
int main(void) {
    SimDrive drive={{0},NULL,sim_omni_update,NULL,SIM_OMNI_MAX_LINEAR,SIM_OMNI_MAX_ANGULAR};
    SimFeedback fb={0};
    SimMotion motion;
    SimCommand cmd={0};
    while(scanf("%f %f %f %hhu",&cmd.forward,&cmd.left,&cmd.ccw,&cmd.boost)==4) {
        SimStatus rc=sim_drive_step(&drive,.04f,cmd,fb,&motion);
        if(rc!=SIM_DRIVE_OK && rc!=SIM_DRIVE_IDLE)return 2;
        printf("%.9g %.9g %.9g\n",motion.forward_mps,motion.left_mps,motion.ccw_radps);
    }
    return 0;
}
'''


def verify_source(path):
    for rel, digest in PINS.items():
        if sha256((path/rel).read_bytes()).hexdigest() != digest:
            raise ValueError(f'NYUSH reference source changed: {rel}')


def build_nyush(source, output, zig_python=sys.executable):
    """Create a private test package from a matching, separately supplied checkout."""
    source = Path(source).resolve()
    verify_source(source)
    work = CONTROL/'cboard'
    subprocess.run([sys.executable, '-B', '-m', 'tools.build_drive',
                    str(CONTROL/'cboard_nyush.cpp'), '--unit', str(source/UNIT),
                    '-I', str(work/'freestanding'), *['-I'+str(source/d) for d in INCLUDES],
                    '--zig-python', str(zig_python), '--vehicle', str(ROOT/'profiles/import-example.json'),
                    '--output', str(Path(output).resolve())], cwd=ROOT, check=True, timeout=180)


def native(source, units=(), data=''):
    with TemporaryDirectory() as td:
        src=Path(td)/'test.c'
        src.write_text(source,encoding='utf-8')
        exe=Path(td)/('test.exe' if sys.platform=='win32' else 'test')
        subprocess.run([CC,'-std=c11','-Wall','-Wextra','-Werror','-I'+str(CONTROL),str(src),
                        *units,'-lm','-o',str(exe)],check=True,timeout=40,cwd=td)
        return subprocess.run([str(exe)],text=True,capture_output=True,input=data,
                              timeout=10,cwd=td,check=True).stdout


def combinations():
    return [(w-s,a-d,q-e,boost) for w,s,a,d,q,e,boost in product((0,1),repeat=7)]


def oracle(f,l,r,boost):
    tier=1 if boost else .5
    n=max(1,math.hypot(f,l))
    x,y,z=f*1.5*tier/n,l*1.5*tier/n,r*2.4*tier
    # For this symmetric virtual wheel fixture, the largest projection over
    # the four wheel axes is the weighted L1 norm divided by sqrt(2).
    div=max(1,(abs(x)+abs(y)+.36*abs(z))/(math.sqrt(2)*1.5))
    return (x/div,y/div,z/div),div>1.000001


def compare(rows):
    cases=combinations()
    assert len(rows)==len(cases)
    worst=0
    clipped=0
    for row,case in zip(rows,cases):
        expect,scaled=oracle(*case)
        assert len(row)==3 and all(map(math.isfinite,row))
        delta=max(abs(a-b) for a,b in zip(row,expect))
        assert delta<1e-5,(case,row,expect)
        worst=max(worst,delta)
        clipped+=int(scaled)
    return len(rows),clipped,worst


class CBoardOffline(unittest.TestCase):
    @unittest.skipUnless(CC,'Optional host C11 compiler unavailable')
    def test_c11_callback(self):
        native(CALLBACK_PROBE)

    @unittest.skipUnless(CC and all((SOURCE/f).is_file() for f in PINS),
                         'Optional NYUSH C sources and compiler required')
    def test_nyush_adapter(self):
        verify_source(SOURCE)
        text=''.join(' '.join(map(str,axes))+'\n' for axes in combinations())
        result=native(NYUSH_PROBE,[*['-I'+str(SOURCE/d) for d in INCLUDES],str(SOURCE/UNIT)],text)
        rows=[list(map(float,r.split())) for r in result.splitlines()]
        size,saturated,worst=compare(rows)
        self.assertEqual((size,saturated),(128,24))
        self.assertLess(worst,1e-5)


def check_wasm(path, nyush=False):
    import wasmtime
    raw=Path(path).read_bytes()
    if raw.startswith(b'{'):
        raw=b64decode(json.loads(raw)['wasm'],validate=True)
    s=wasmtime.Store()
    module=wasmtime.Module(s.engine,raw)
    assert len(module.imports)==0
    api=wasmtime.Instance(s,module,[]).exports(s)
    assert api['abi'](s)==1

    def run(f,l,r,boost,brake=0,speed=0.0):
        api['step'](s,.04,float(speed),0.,float(f),float(l),float(r),boost,brake)
        return tuple(api[name](s) for name in ('forward','left','ccw'))

    if nyush:
        report=compare([run(*case) for case in combinations()])
        print('NYUSH: %d combinations, %d saturated, max error %.9g'%report)
    else:
        for boost in (0,1):
            for _ in range(6):
                result=run(1,0,-1,boost)
            assert math.isclose(result[0],1.5 if boost else .75,abs_tol=1e-5)
            assert math.isclose(result[2],-2.4 if boost else -1.2,abs_tol=1e-5)
            assert run(1,0,0,boost,1)==(0,0,0)
    assert run(1,0,0,1,1)==run(0,0,0,0)==run(1,0,0,1,speed=float('nan'))==(0,0,0)
    print('Verified ABI v1, zero imports, braking, idle and invalid feedback.')


if __name__=='__main__':
    if len(sys.argv)==3 and sys.argv[1] in ('--wasm','--nyush-wasm'):
        check_wasm(sys.argv[2],sys.argv[1]=='--nyush-wasm')
    else:
        unittest.main()
