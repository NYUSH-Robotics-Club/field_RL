"""Compile trusted, local kinematics sources and evaluate them in isolation.

Only the three pure chassis strategy files and their host tests are linked.
The temporary C probe has no board dependencies, and never receives device data.
"""
import argparse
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

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, ''):
    sys.path.insert(0, str(ROOT))
from arena.cart import DX, DY, RADIUS, MAX_LINEAR, MAX_ANGULAR
from arena.world import World, STOP, PERIOD

UPSTREAM = Path(os.environ.get('RM_REFERENCE_ROOT', ROOT.parent)) / 'rm-ecat/EcatV2_Master/src/application/basic_move/native/upstream'
SOURCES = tuple('adapters/chassis/' + name + '_chassis_strategy.c'
                for name in ('omni', 'mecanum', 'swerve'))
HEADERS = ('core/chassis/chassis_strategy.h', 'core/common/robot_status.h', 'config/config_types.h')
HOST = 'tests/host/test_chassis_strategies.c'
CC = shutil.which('clang') or shutil.which('gcc')
WHEELS = [(1,1), (1,-1), (-1,1), (-1,-1)]
CAPS = (0., 70., 1000.)
GRID = (-1., -.5, 0., .5, 1.)
TOL = 1e-4

# The probe's geometry is synthetic. Unit gearing makes rotor RPM equal wheel RPM.
# Use the actual strategy entry points, with no edits or extracted expressions.
PROBE = r"""
#include <math.h>
#include <stdio.h>
#include "chassis_strategy.h"

int main(void) {
    const float k = 1.0f / sqrtf(2.0f);
    OmniChassisConfig g = {
        .configured = 1, .max_translation_mps = MAX_V, .max_rotation_radps = MAX_W,
        .wheels = {
            {1,  AX,  AY, k, -k, RAD, 1},
            {2,  AX, -AY, k,  k, RAD, 1},
            {3, -AX,  AY, k,  k, RAD, 1},
            {4, -AX, -AY, k, -k, RAD, 1}
        }
    };
    ChassisKinematicsInput in = {.omni=&g};
    ChassisKinematicsOutput out = {0};
    int mode;
    while (scanf("%d%f%f%f%f", &mode, &in.vx, &in.vy, &in.wz, &in.max_drive_speed) == 5) {
        const ChassisStrategy *algo = mode ? MecanumChassisStrategy_Get() : OmniChassisStrategy_Get();
        const int rc = algo->compute(&in, &out);
        printf("%d %u",rc,(unsigned)out.drive_count);
        for (int i=0; i<4; ++i) printf(" %.9g", (double)out.drive_speed[i]);
        puts("");
    }
    return ferror(stdin) ? 1 : 0;
}
"""


def _compile_and_probe(path, cases, sanitize):
    files = (*SOURCES, *HEADERS, HOST)
    hashes = {f:sha256((path/f).read_bytes()).hexdigest() for f in files}
    if not CC:
        raise RuntimeError('Install a C11 compiler (Clang or GCC) for local checks')
    version = subprocess.check_output([CC, '--version'],text=True,timeout=10).splitlines()[0]
    flags = ['-O1','-UNDEBUG','-std=c11','-Wall','-Wextra','-Werror','-fno-omit-frame-pointer']
    if sanitize:
        flags += ['-fsanitize=address,undefined', '-fno-sanitize-recover=all']
    cmd = [CC, *flags, *('-I'+str((path/f).parent) for f in HEADERS),
           *(str(path/f) for f in SOURCES)]
    with TemporaryDirectory(prefix='rm-sim-motion-') as temp:
        root = Path(temp)
        def build(file, name, extra=()):
            exe = root/name
            subprocess.run([*cmd,*extra,str(file),'-o',str(exe),'-lm'],
                           check=True,cwd=root,timeout=50)
            return str(exe)
        host = build(path/HOST,'host')
        subprocess.run([host],check=True,cwd=root,timeout=15)
        c = root/'probe.c'
        c.write_text(PROBE,encoding='utf8')
        exe = build(c,'probe',[f'-D{key}={val}f' for key,val in
            dict(MAX_V=MAX_LINEAR,MAX_W=MAX_ANGULAR,AX=DX,AY=DY,RAD=RADIUS).items()])
        lines = ''.join(' '.join(map(str, case))+'\n' for case in cases)
        raw = subprocess.run([exe],input=lines,text=True,stdout=subprocess.PIPE,
                             check=True,cwd=root,timeout=15).stdout
    readings=[]
    for line in raw.splitlines():
        status,count,*v=line.split()
        if len(v)!=4:
            raise RuntimeError('Invalid probe row')
        readings.append((int(status),int(count),np.array(v,dtype=float)))
    if len(readings)!=len(cases):
        raise RuntimeError('Probe output length mismatch')
    return dict(compiler=version, flags=flags, sha256=hashes, host_tests='passed',
                sanitizer='ASan + UBSan' if sanitize else 'disabled'),readings


def _oracle(case):
    """Independent expected wheel velocities from each contact's planar twist."""
    _,f,l,w,cap=case
    v=MAX_LINEAR / max(1.,math.hypot(f,l))
    rotor=[]
    for sx,sy in WHEELS:
        u=f*v-sy*DY*w*MAX_ANGULAR
        t=l*v+sx*DX*w*MAX_ANGULAR
        rotor.append((u-sx*sy*t)*60/(math.sqrt(2)*2*math.pi*RADIUS))
    peak=max(map(abs,rotor))
    return np.asarray(rotor)*(cap/peak if peak>cap else 1.)


def _field(wheels):
    """Recover a body command from actual C outputs, then run the UL3 sample."""
    # Reverse the ideal four-roller projection in FL, FR, RL, RR order.
    q=np.asarray(wheels)*math.sqrt(2)*RADIUS*(2*math.pi/60)
    f,l,w = float(q.mean()),float((-q[0]+q[1]+q[2]-q[3])/4),float((-q[0]+q[1]-q[2]+q[3])/(4*(DX+DY)))
    controls=(f/MAX_LINEAR,l/MAX_LINEAR,w/MAX_ANGULAR,True,False)
    world=World('ul3')
    cart=world.carts[0]
    a=cart.qvel_adr
    def measure():
        base=world.data.xmat[cart.body_id].reshape(3,3)
        velocity=base.T @ world.data.qvel[a:a+3]
        return (float(velocity[0]), float(velocity[1]), float(world.data.qvel[a+5]))
    other=[STOP]*(len(world.carts)-1)
    window=[]
    for i in range(round(1.2/PERIOD)):
        world.step([controls,*other])
        if i>=round(1.0/PERIOD):
            window.append(measure())
    actual=np.mean(window,axis=0)
    for _ in range(round(.8/PERIOD)):
        world.step([STOP,*other])
    rest=measure()
    return dict(command=[round(x,6) for x in (f,l,w)], measured=np.round(actual,6).tolist(),
                after_brake=np.round(rest,6).tolist(),
                passed=bool(np.allclose(actual,[f,l,w],atol=.04) and max(map(abs,rest))<.03))


def run(upstream=UPSTREAM, *, sanitize=True):
    grid=[(0,f,l,w,cap) for f,l,w,cap in product(GRID,GRID,GRID,CAPS)]
    # Red 01 has a neighbouring cart to its left. Keep lateral travel below
    # that contact distance to measure an unobstructed steady-state interval.
    paths={'forward':(0,.5,0.,0.,1000.), 'left':(0,0.,.25,0.,1000.),
           'rotation':(0,0.,0.,.5,1000.), 'limited':(0,1.,0.,0.,70.)}
    invalid=[(0,float('nan'),0.,0.,100.),(0,0.,0.,float('inf'),100.),(0,0.,0.,0.,-1.)]
    # Reuse the same out buffer: an error after a valid call must be distinguished
    # from a successful result that happens to contain old values.
    probes=[(1,.6,.8,1.,100.),(1,float('nan'),0.,0.,100.),
            (1,1.,0.,0.,100.),(1,0.,0.,0.,-1.)]
    cases=grid+list(paths.values())+invalid+probes
    build,out=_compile_and_probe(Path(upstream).resolve(),cases,sanitize)
    upto=len(grid)+len(paths)
    oracle_errors=[]
    for case,(status,count,values) in zip(cases[:upto],out[:upto]):
        if status!=0 or count!=4 or not np.isfinite(values).all():
            raise RuntimeError('Omni strategy unexpectedly rejected a valid input')
        oracle_errors.append(float(max(abs(values-_oracle(case)))))
    rejected=sum(int(rc!=0 and count==0 and not np.any(v)) for rc,count,v in out[upto:upto+len(invalid)])
    tests={key:_field(out[len(grid)+idx][2]) for idx,key in enumerate(paths)}
    saturated,bad,prev,stale=out[-4:]
    findings=[]
    if saturated[0]==0 and max(abs(saturated[2]))>100+TOL:
        findings.append(dict(id='mecanum_cap', source=SOURCES[1]+':17-27',
                             kind='contract', contract=HEADERS[0]+':26,31', input=[.6,.8,1.], cap=100.,
                             observed=saturated[2].round(5).tolist()))
    if bad[0]==0 and not np.isfinite(bad[2]).all():
        findings.append(dict(id='mecanum_nonfinite', source=SOURCES[1]+':11-27',
                             kind='input_validation', input=['NaN',0,0], cap=100.,
                             status=bad[0], nonfinite_count=int((~np.isfinite(bad[2])).sum())))
    if prev[0]==0 and stale[0]!=0 and stale[1] and np.any(prev[2]) and np.array_equal(prev[2],stale[2]):
        findings.append(dict(id='mecanum_stale_buffer', source=SOURCES[1]+':11-14',
                             kind='caller_dependency', first=[1,0,0,100], second=[0,0,0,-1],
                             status=stale[0], drive_count=stale[1], observed=stale[2].tolist()))
    passed=bool(max(oracle_errors)<=TOL and rejected==len(invalid)
                and all(v['passed'] for v in tests.values()))
    return dict(build=build, omni=dict(valid_cases=upto,invalid_rejected=rejected,
                max_error_rpm=max(oracle_errors), tolerance_rpm=TOL, ul3=tests,passed=passed),
                mecanum=dict(probes=len(probes),findings=findings),
                swerve='upstream UNSUPPORTED stub checked only',passed=passed and not findings)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--upstream',type=Path,default=UPSTREAM)
    cli.add_argument('--output',type=Path)
    cli.add_argument('--no-sanitize',action='store_true')
    args=cli.parse_args()
    result=run(args.upstream,sanitize=not args.no_sanitize)
    text=json.dumps(result,allow_nan=False,indent=2)+'\n'
    if args.output:
        args.output.parent.mkdir(exist_ok=True,parents=True)
        args.output.write_text(text,encoding='utf8')
    print(text,end='')
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
