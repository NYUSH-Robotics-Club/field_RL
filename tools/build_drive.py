"""Compile trusted, local C/C++ motion translation units for the browser."""
import argparse
from pathlib import Path
import os
import json
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
DEFAULTS = ROOT/'profiles'/'control'


def team():
    from tools.compare_input import CONTROL, extract
    expr, bits, rates = extract(CONTROL)
    flags = ', '.join(f'{k}={v}' for k,v in bits.items())
    expr = expr.replace('std::sqrt','__builtin_sqrtf').replace('std::max','maximum')
    return f'''// Generated with tools.build_drive --refresh-team. Reviewed movement expression only.
#include "drive.h"
enum Key {{ {flags} }};
struct Config {{ float max_translation, max_rotation; }};
struct Output {{ Motion chassis; }};
static float maximum(float a,float b){{return a>b?a:b;}}
Motion update(const Input &in) {{
    if(in.brake) return {{}};
    const Config c{{{rates["max_translation"]}f,{rates["max_rotation"]}f}};
    // Preserve continuous stick travel for non-keyboard input.
    auto analog=[](float v){{return v!=0 && v!=1 && v!=-1;}};
    if (analog(in.forward)||analog(in.left)||analog(in.ccw)) {{
        float f=in.forward, l=in.left;
        float s=in.boost?1.f:.5f, k=c.max_translation*s/maximum(1.f,__builtin_sqrtf(f*f+l*l));
        return {{f*k,l*k,in.ccw*c.max_rotation*s}};
    }}
    int active_keys=(in.forward>0?W:in.forward<0?S:0) | (in.left>0?A:in.left<0?D:0)
                    | (in.ccw>0?Q:in.ccw<0?E:0) | (in.boost?Shift:0);
    Output out{{}};
    {expr}
    return out.chassis;
}}
'''


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path,nargs='?')
    parser.add_argument('--unit', type=Path, action='append', default=[],
                        help='Additional C11 or C++17 motion source, repeatable')
    parser.add_argument('-I', '--include', type=Path, action='append', default=[],
                        help='Header search directory, repeatable')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--vehicle',type=Path,help='Include this chassis JSON in a .rmcar.json package')
    parser.add_argument('--refresh-team',action='store_true')
    parser.add_argument('--zig-python',default=os.environ.get('RM_ZIG_PYTHON',sys.executable))
    args=parser.parse_args()
    installed = Path.home()/'.local/share/rm-sim/wasm/bin/python'
    if args.zig_python==sys.executable and installed.is_file():
        args.zig_python=str(installed)
    if args.refresh_team:
        (DEFAULTS/'team.cpp').write_text(team(),encoding='utf8')
        if not args.source:
            return
    if not args.source or args.source.suffix not in ('.cpp','.cc','.cxx','.c'):
        parser.error('Expected a .c, .cpp, .cxx or .cc file')
    sources=[args.source,*args.unit]
    if not all(f.suffix in ('.c','.cc','.cpp','.cxx') and f.is_file() for f in sources):
        parser.error('Each --unit must be a local .c, .cpp, .cc or .cxx file')
    if not all(d.is_dir() for d in args.include):
        parser.error('Expected an existing directory for each -I')
    suffix='.rmcar.json' if args.vehicle else '.wasm'
    dest=args.output or args.source.with_suffix(suffix)
    if not dest.name.endswith(suffix) or (args.vehicle and dest.resolve()==args.vehicle.resolve()):
        parser.error('Expected a separate output ending in '+suffix)
    if args.vehicle:
        from tools.pack_vehicle import pack
        definition=json.loads(args.vehicle.read_text(encoding='utf8'))
    with TemporaryDirectory() as tmp:
        out=Path(tmp)/'drive.wasm'
        zig = [args.zig_python, '-m', 'ziglang']
        has_zig = subprocess.run([*zig, 'version'], capture_output=True, timeout=10).returncode == 0
        if not has_zig and not (shutil.which('clang') and shutil.which('wasm-ld')):
            parser.error('Install ziglang==0.13.0 or LLVM clang + wasm-ld, or set RM_ZIG_PYTHON')

        def compiler(path):
            c = path.suffix == '.c'
            driver = [*zig, 'cc' if c else 'c++'] if has_zig else ['clang' if c else 'clang++']
            standard = ['-std=c11'] if c else ['-std=c++17', '-fno-exceptions', '-fno-rtti']
            target = 'wasm32-freestanding' if has_zig else 'wasm32-unknown-unknown'
            return [*driver, *standard, '-target', target, '-Oz', '-nostdlib',
                    *['-I'+str(d.resolve()) for d in [DEFAULTS, *args.include]]]

        objects = []
        for i, f in enumerate(args.unit):
            obj = str(Path(tmp)/f'unit{i}.o')
            subprocess.run([*compiler(f), '-c', str(f.resolve()), '-o', obj],
                           check=True, timeout=90, cwd=tmp)
            objects.append(obj)
        cmd = [*compiler(args.source), '-Wl,--no-entry', '-Wl,--strip-all',
               str(args.source.resolve()), *objects, '-o', str(out)]
        subprocess.run(cmd,check=True,timeout=90,cwd=tmp)
        if out.stat().st_size > 262144:
            raise ValueError('Module exceeds browser limit (256 KiB)')
        if args.vehicle:
            package = pack(definition,out.read_bytes())
            dest.write_text(json.dumps(package,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
        else:
            shutil.copyfile(out,dest)
        print(dest, dest.stat().st_size, 'bytes')


if __name__=='__main__':
    main()
