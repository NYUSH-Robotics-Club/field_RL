"""Compare the offline model to pinned *walking-only* C++ expressions.

From rm-sim: python -m tools.cross_motion_oracle --control-dir PATH/TO/control
No source fetching, hardware I/O, device protocols or upstream build scripts.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

from arena.cross_motion import CrossMotion, SOURCE_REVISION
from tools.compare_input import KEYS, extract

PINS = {
    'src/input.cpp': '415348fcb82be5e6d06a45d23604ad484c717bd9b99cdea8dd70f3ec8352acb1',
    'src/modules.cpp': '2593ce606382759095a9152f298721785a2eb5d85d19975ad49956e2881e7f59',
    'include/infantry/config.hpp': '4abe2c32ee56e6faf2dc62745baa019a2848c801344b5fe32f3b9c4a54be1feb',
    'include/infantry/contracts.hpp': '1da8819a5fb58c6fd948caee5d918ed93f576d67046dd7b3b6b9747b035c03f9'
}


def _template(control_dir):
    files = {}
    for name, expected in PINS.items():
        text = (control_dir/name).read_text(encoding='utf-8')
        if sha256(text.encode()).hexdigest() != expected:
            raise ValueError(f'Need the reviewed {SOURCE_REVISION} control/{name}')
        files[name] = text.splitlines()
    # Only these source fragments enter the isolated console test harness.
    def fragment(file, start, end):
        return '\n'.join(files[file][start-1:end])
    module = 'src/modules.cpp'
    cfg = 'include/infantry/config.hpp'
    expression, bits, _ = extract(control_dir)
    keys = ', '.join(f'{key}={value}' for key,value in bits.items())
    return f'''
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
using std::size_t;
enum Key : unsigned {{ {keys} }};
struct Config {{
{fragment(cfg,125,126)}
{fragment(cfg,128,132)}
}};
struct Motion {{float forward,left,ccw;}};
struct Output {{Motion chassis;}};
struct Observation {{float velocity;}};
struct Feedback {{std::array<Observation,4> motor;}};
struct Context {{ Config config; Feedback feedback; float dt; }};
{fragment(module,11,13)}
Motion keys(const Config &c, unsigned active_keys) {{
    Output out{{}};
    {expression}
    return out.chassis;
}}
int main() {{
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    Motion previous_{{}};
    Context c{{}};
    std::cout << std::setprecision(10);
    // Source-channel -> physical model order RF LF LR RR.
    const unsigned position[4]={{3,0,1,2}};
    const float rolling_sign[4]={{1,-1,1,-1}};
    unsigned mask;
    int reset;
    float rates[4];
    while (std::cin >> reset >> mask >> c.dt >> rates[0] >> rates[1] >> rates[2] >> rates[3]) {{
        if (reset) previous_={{}};
        auto goal=keys(c.config,mask);
        const bool enabled=true;
        const float power_scale=1.0f;
        for (int i=0;i<4;++i) {{
            c.feedback.motor[i].velocity=rates[position[i]]*c.config.reduction
                                         *rolling_sign[i]*c.config.wheel_direction[i];
        }}
{fragment(module,54,87)}
        float target[4],torque[4];
        for (int i=0;i<4;++i) {{
            target[position[i]]=desired[i]*rolling_sign[i]/c.config.reduction;
            torque[position[i]]=currents[i]*scale*.3f*rolling_sign[i]*c.config.wheel_direction[i];
        }}
        for (float v:target) std::cout << v << ' ';
        for (float v:torque) std::cout << v << ' ';
        std::cout << previous_.forward << ' ' << previous_.left << ' ' << previous_.ccw << '\\n';
    }}
    return std::cin.eof()?0:1;
}}
''', bits


def _cases(bits):
    # Every desktop key combination is ramped from rest for 0.34 s. Feedback
    # covers unequal speeds, overrun, sign changes and shared limiting.
    for n in range(128):
        held = [int(bool(n & (1 << i))) for i in range(7)]
        mask = sum(b*bits[name] for b,name in zip(held,KEYS))
        w,s,a,d,q,e,boost = held
        for j in range(170):
            rates = ((0.,)*4 if j % 5 == 0 else
                     tuple(12.*math.sin(.13*j + .6*i + .25*n) for i in range(4)))
            yield j == 0, mask, (.002, w-s, a-d, q-e, bool(boost), False, rates)


def check(control_dir):
    unit, bits = _template(Path(control_dir))
    compiler = next((f for name in ('c++','clang++','g++') if (f:=shutil.which(name))), None)
    if compiler is None:
        raise RuntimeError('C++17 host compiler required')
    cases = list(_cases(bits))
    inputs = ''.join(' '.join(map(str, (int(reset),mask,step[0],*step[-1])))+'\n'
                     for reset,mask,step in cases)
    with TemporaryDirectory(prefix='cross-motion-') as work:
        src, exe = Path(work)/'motion.cpp', Path(work)/'check'
        src.write_text(unit,encoding='utf8')
        subprocess.run([compiler,'-std=c++17','-O1',str(src),'-o',str(exe)],
                       cwd=work,check=True,timeout=90)
        result = subprocess.run([str(exe)],input=inputs,capture_output=True,
                                cwd=work,text=True,check=True,timeout=20)
    rows=result.stdout.splitlines()
    if len(rows) != len(cases):
        raise RuntimeError('Incomplete output from movement reference')
    movement=CrossMotion()
    maxima=[0.,0.,0.]
    mismatches=limited=0
    tolerance=[.00010,.00010,.00001]
    for (reset,_,step),record in zip(cases,rows):
        if reset:
            movement.reset()
        value=movement.step(*step)
        ref=list(map(float,record.split()))
        values=(*value.targets,*value.torques,*value.velocity)
        if len(ref)!=11 or not all(map(math.isfinite,(*ref,*values))) or not value.valid:
            raise RuntimeError('Invalid movement output')
        diffs=[abs(a-b) for a,b in zip(ref,values)]
        observed=[max(diffs[:4]),max(diffs[4:8]),max(diffs[8:])]
        maxima=[max(a,b) for a,b in zip(observed,maxima)]
        mismatches+=any(x>tol for x,tol in zip(observed,tolerance))
        limited+=value.limited
    names=['wheel_rad_s','shaft_nm','body_m_s_or_rad_s']
    return dict(source_commit=SOURCE_REVISION,sha256=PINS,combinations=128,steps=len(cases),
                limited_steps=limited,mismatches=mismatches,passed=mismatches==0,
                max_abs_error=dict(zip(names,maxima)),tolerance=dict(zip(names,tolerance)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-dir',required=True,type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    report=check(args.control_dir)
    out=json.dumps(report,indent=2,allow_nan=False)+'\n'
    if args.output:
        if args.output.suffix.lower()!='.json':
            parser.error('Output must be a separate .json report')
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(out,encoding='utf8')
    print(out,end='')
    raise SystemExit(int(not report['passed']))
