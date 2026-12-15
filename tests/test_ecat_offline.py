"""Independent C cycle tests and native/WebAssembly checks of the motion example."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import shutil
import subprocess
import sys
import unittest

CONTROL = Path(__file__).resolve().parents[1] / 'profiles' / 'control'
CC = shutil.which('clang') or shutil.which('gcc')
CXX = shutil.which('clang++') or shutil.which('g++')

C_PROBE = r"""
#include "ethercat/cycle.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>

static unsigned count;
static void source(void *mode,const RMCycle *c,RMVelocity *out) {
    ++count;
    assert(c->dt > .00199f && c->dt < .00201f);
    if (mode && *(int*)mode == 1) return;
    out->forward = c->sample->forward + c->sample->speed;
    out->ccw = c->sample->yaw_rate;
    out->valid = 1;
    if (!mode) return;
    switch (*(int*)mode) {
        case 2: out->forward = NAN; break;
        case 3: out->left = 5; break;
        case 4: out->ccw = -12.1f; break;
        case 5: if (c->previous.valid) out->valid=0; break;
    }
}

static void empty(const RMClock *c) {
    assert(!c->command.valid && c->command.forward==0 && c->command.left==0 &&
           c->command.ccw==0 && !c->remainder_us);
}

int main(void) {
    RMClock c={0};
    RMSample s={.sequence=UINT32_MAX,.valid=1,.speed=.25f,.forward=.5f,.yaw_rate=-.4f};
    assert(rm_offline_advance(&c,1000,&s,source,NULL)==RM_HELD);
    assert(c.ticks==0 && c.remainder_us==1000 && !c.command.valid);
    ++s.sequence; /* unsigned wrap is still a forward step */
    assert(rm_offline_advance(&c,39000,&s,source,NULL)==RM_OK);
    assert(c.ticks==20 && count==20 && c.remainder_us==0);
    assert(c.command.forward==.75f && c.command.ccw==-.4f);
    assert(rm_offline_advance(&c,1000,&s,source,NULL)==RM_ORDER); empty(&c);
    --s.sequence;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_ORDER); empty(&c);
    s.sequence=1;
    assert(rm_offline_advance(&c,120000,&s,source,NULL)==RM_OK);
    assert(count==80 && c.ticks==80);
    ++s.sequence; s.brake=1;
    assert(rm_offline_advance(&c,800,&s,source,NULL)==RM_BRAKE);
    assert(c.command.valid && c.command.forward==0 && count==80);
    ++s.sequence; s.brake=0; s.age_us=120001;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_STALE); empty(&c);
    ++s.sequence; s.age_us=0; s.valid=0;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_STALE); empty(&c);
    ++s.sequence; s.valid=1;
    assert(rm_offline_advance(&c,120001,&s,source,NULL)==RM_LATE); empty(&c);
    ++s.sequence;
    assert(rm_offline_advance(&c,0,&s,source,NULL)==RM_LATE); empty(&c);
    ++s.sequence; s.forward=NAN;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_BAD_INPUT); empty(&c);
    ++s.sequence; s.forward=1.01f;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_BAD_INPUT); empty(&c);
    ++s.sequence; s.forward=1; s.speed=-1;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_BAD_INPUT); empty(&c);
    ++s.sequence; s.speed=.1f; s.yaw_rate=INFINITY;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_BAD_INPUT); empty(&c);
    s.yaw_rate=0;
    for(int mode=1; mode<=5; ++mode) {
        ++s.sequence;
        assert(rm_offline_advance(&c,10000,&s,source,&mode)==RM_BAD_OUTPUT);
        empty(&c);
    }
    ++s.sequence;
    assert(rm_offline_advance(&c,2000,&s,source,NULL)==RM_OK);
    assert(c.command.valid && c.command.forward==1.1f);
    assert(rm_offline_advance(&c,2000,NULL,source,NULL)==RM_BAD_INPUT); empty(&c);
    assert(rm_offline_advance(NULL,2000,&s,source,NULL)==RM_BAD_INPUT);
    return 0;
}
"""

CPP_PROBE = r"""
#include "ethercat/cycle.h"
#include <cassert>
#include <cmath>
extern "C" {
  int abi();
  int ecsim_status();
  unsigned ecsim_ticks();
  void step(float,float,float,float,float,float,int,int);
  float forward();
  float left();
  float ccw();
}
int main(){
    assert(abi()==1);
    for(int i=0; i<10; ++i)step(.04f,0,0,1,0,1,0,0);
    assert(ecsim_ticks()==200 && ecsim_status()==RM_OK);
    assert(forward()==.75f && left()==0 && ccw()==1.2f);
    for(int i=0; i<10; ++i)step(.04f,0,0,1,0,1,1,0);
    assert(forward()==1.5f && ccw()==2.4f);
    step(.04f,2,3,1,0,1,1,0);
    assert(forward()<1.5f && ccw()<2.4f);
    for(int i=0; i<25; ++i)step(.04f,0,0,1,1,-1,1,0);
    assert(std::abs(std::hypot(forward(),left())-1.5f)<1e-5f && ccw()==-2.4f);
    step(.001f,0,0,1,0,0,1,1);
    assert(ecsim_status()==RM_BRAKE && !forward() && !left() && !ccw());
    step(.04f,0,0,1,0,0,1,0);
    assert(forward()>0);
    step(.13f,0,0,1,0,0,1,0);
    assert(ecsim_status()==RM_LATE && !forward());
    step(.04f,NAN,0,1,0,0,1,0);
    assert(ecsim_status()==RM_BAD_INPUT && !forward());
    step(NAN,0,0,1,0,0,1,0);
    assert(ecsim_status()==RM_LATE && !forward());
    return 0;
}
"""


def native(program, compiler, cpp=False):
    with TemporaryDirectory(prefix='rm-cycle-') as tmp:
        root = Path(tmp)
        probe = root/('host.cpp' if cpp else 'host.c')
        probe.write_text(program, encoding='utf8')
        cmd=[compiler, '-Wall', '-Wextra', '-Werror', '-O2', '-UNDEBUG', '-I', str(CONTROL)]
        if cpp:
            # export_name is needed for Wasm only. Native probes use C linkage.
            cmd.extend(['-std=c++17', '-Wno-attributes', str(CONTROL/'ethercat.cpp')])
        else:
            cmd.append('-std=c11')
        exe = root/'check'
        subprocess.run([*cmd,str(probe),'-o',str(exe)],cwd=root,check=True,timeout=45)
        subprocess.run([str(exe)],cwd=root,check=True,timeout=10)


class OfflineCycles(unittest.TestCase):
    @unittest.skipUnless(CC,'Optional native C compiler unavailable')
    def test_c_cycle_and_faults(self):
        native(C_PROBE, CC)

    @unittest.skipUnless(CXX,'Optional native C++ compiler unavailable')
    def test_demo_motion_and_feedback(self):
        native(CPP_PROBE,CXX,cpp=True)


# Pure kinematics from the historical basic_move subtree. No project startup code.
# Pinned to NYUSH-Robotics-Club/crosstunnel-infantry commit
# 828d42885556acfbd530a345ff9c9a01de331af1.
LEGACY = Path(os.environ.get('RM_REFERENCE_ROOT', CONTROL.parents[2])) / 'rm-ecat/EcatV2_Master/src/application/basic_move/native/upstream'
BLOBS = {
    'adapters/chassis/omni_chassis_strategy.c':'ef9ec55e34012cb546c70d4fe1efd9850545f557',
    'adapters/chassis/mecanum_chassis_strategy.c':'16f346fac770014ba75fc6983af468f27d8980fc',
    'adapters/chassis/swerve_chassis_strategy.c':'5ff8624a48a57bdaab417cf17a46db6db79bb7cf',
    'core/common/robot_status.h':'c1d5772002c543813560c1fe93795c467119fb21',
    'core/chassis/chassis_strategy.h':'aa4317cd2e1dc34213c5ca18c9d89e9f50239f3b',
    'config/config_types.h':'a0461aa3f19b63edc4475da2a53e5d80658fd567',
    'tests/host/test_chassis_strategies.c':'6bd1ae94fdf31c72fc2084b1c9504b1f31117ee3',
}

LEGACY_PROBE = r"""
#include "ethercat/cycle.h"
#include "chassis_strategy.h"
#include <assert.h>
#include <math.h>

static unsigned calls;
static void from_omni(void *ctx, const RMCycle *cycle, RMVelocity *out) {
    const RMSample *s=cycle->sample;
    const float tier=s->boost ? 1.f : .5f;
    OmniChassisConfig *g=(OmniChassisConfig*)ctx;
    g->max_translation_mps=tier*1.5f;
    g->max_rotation_radps=tier*2.4f;
    ChassisKinematicsInput in={s->forward,s->left,s->ccw,1000.f,g};
    ChassisKinematicsOutput result={0};
    ++calls;
    if (OmniChassisStrategy_Get()->compute(&in,&result)!=ROBOT_STATUS_OK ||
        result.drive_count!=4) return;
    /* Independently invert the four contact velocities of this test fixture. */
    const float scale=.07f*1.41421356237f*6.28318530718f/60.f/4.f;
    const float *r=result.drive_speed;
    out->forward=scale*(r[0]+r[1]+r[2]+r[3]);
    out->left=scale*(-r[0]+r[1]+r[2]-r[3]);
    out->ccw=scale*(-r[0]+r[1]-r[2]+r[3])/.36f;
    out->valid=1;
}
int main(void) {
    const float k=.70710678118f;
    OmniChassisConfig g={.configured=1,.wheels={
        {1, .195f, .165f,k,-k,.07f,1},
        {2, .195f,-.165f,k, k,.07f,1},
        {3,-.195f, .165f,k, k,.07f,1},
        {4,-.195f,-.165f,k,-k,.07f,1}
    }};
    RMClock c={0};
    RMSample s={.valid=1,.forward=.6f,.left=.8f,.ccw=-.5f};
    for(unsigned i=0; i<2; ++i) {
        s.boost=i;
        ++s.sequence;
        assert(rm_offline_advance(&c,40000,&s,from_omni,&g)==RM_OK);
        const float tier=i ? 1.f : .5f;
        assert(fabsf(c.command.forward-.9f*tier)<1.e-5f);
        assert(fabsf(c.command.left-1.2f*tier)<1.e-5f);
        assert(fabsf(c.command.ccw+1.2f*tier)<1.e-5f);
    }
    assert(c.ticks==40 && calls==40);
    ++s.sequence; s.valid=0;
    assert(rm_offline_advance(&c,40000,&s,from_omni,&g)==RM_STALE);
    assert(calls==40 && !c.command.valid);
    ++s.sequence; s.valid=1; g.configured=0;
    assert(rm_offline_advance(&c,40000,&s,from_omni,&g)==RM_BAD_OUTPUT);
    assert(calls==41 && !c.command.valid && !c.command.forward);
    return 0;
}
"""


class CrosstunnelComparison(unittest.TestCase):
    @unittest.skipUnless(CC and all((LEGACY/f).is_file() for f in BLOBS),
                         'Optional local basic_move sources and C compiler required')
    def test_pinned_legacy_omni_callback(self):
        import hashlib
        for name, pinned in BLOBS.items():
            raw=(LEGACY/name).read_bytes()
            digest=hashlib.sha1(b'blob '+str(len(raw)).encode()+b'\0'+raw).hexdigest()
            self.assertEqual(digest,pinned,'Review changed source before updating Git blob ID: '+name)
        with TemporaryDirectory(prefix='rm-offline-source-') as scratch:
            root=Path(scratch)
            c=root/'cycle.c'
            c.write_text(LEGACY_PROBE,encoding='utf8')
            exe=root/'check'
            flags=['-I'+str(directory) for directory in
                   (CONTROL,LEGACY/'core/common',LEGACY/'core/chassis',LEGACY/'config')]
            subprocess.run([CC,'-std=c11','-UNDEBUG','-Wall','-Wextra','-Werror',*flags,str(c),
                str(LEGACY/'adapters/chassis/omni_chassis_strategy.c'),'-lm','-o',str(exe)],
                cwd=root,check=True,timeout=45)
            subprocess.run([str(exe)],cwd=root,check=True,timeout=10)


def check_wasm(name):
    """Optional local verification of a trusted sample bundle with Wasmtime."""
    import base64
    import json
    import wasmtime
    bundle=json.loads(Path(name).read_text(encoding='utf8'))
    assert bundle['schema']=='rm.car.v1'
    binary=base64.b64decode(bundle['wasm'],validate=True)
    store=wasmtime.Store()
    module=wasmtime.Module(store.engine,binary)
    assert len(module.imports)==0
    functions=wasmtime.Instance(store,module,[]).exports(store)
    def call(name,*args):
        return functions[name](store,*args)
    assert call('abi')==1
    for boost in (0,1):
        for _ in range(10):
            call('step',.04,0.,0.,1.,0.,1.,boost,0)
        tier=1. if boost else .5
        assert abs(call('forward')-tier*bundle['vehicle']['max_linear_mps'])<1e-5
        assert abs(call('ccw')-tier*bundle['vehicle']['max_angular_radps'])<1e-5
    assert call('ecsim_ticks')==400 and call('ecsim_status')==0
    call('step',.04,0.,0.,1.,0.,0.,1,1)
    assert call('ecsim_status')==1 and call('forward')==0
    call('step',.04,float('nan'),0.,1.,0.,0.,1,0)
    assert call('ecsim_status')==3 and call('forward')==0
    print('Verified zero imports, 400 motion ticks, both speed tiers, braking and invalid feedback.')


if __name__=='__main__':
    if len(sys.argv)==3 and sys.argv[1]=='--wasm':
        check_wasm(sys.argv[2])
    else:
        unittest.main()
