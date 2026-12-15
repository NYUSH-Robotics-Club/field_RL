"""Offline comparison of normalized WASD/QE/Shift inputs with a local C++ source.

This developer check builds just the reviewed, stateless keyboard expression in
a temporary translation unit. No firmware or application process is started.
"""
import argparse
from hashlib import sha256
import itertools
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arena.cart import drive_target

CONTROL = Path(os.environ.get('RM_REFERENCE_ROOT', Path(__file__).resolve().parents[2])) / 'rm-ecat' / 'control'
KEYS = ('W', 'S', 'A', 'D', 'Q', 'E', 'Shift')
EXPRESSION_SHA256 = '737c89d071b0c8c1174ebeceed954819e975fddce9f1be6d3af56e4cb39ea40f'


def extract(control):
    src = (control / 'src/input.cpp').read_text(encoding='utf-8')
    start = src.index('float x = float(bool(active_keys & W))')
    end = src.index('};', src.index('out.chassis = {', start)) + 2
    block = src[start:end]
    digest = sha256(''.join(block.split()).encode()).hexdigest()
    if digest != EXPRESSION_SHA256:
        raise ValueError('Keyboard expression has changed, review it before updating the reference hash')
    headers = control / 'include/infantry'
    constants = (headers / 'contracts.hpp').read_text(encoding='utf-8')
    cfg = (headers / 'config.hpp').read_text(encoding='utf-8')
    table = constants.split('enum Key : uint16_t {', 1)[1].split('};', 1)[0]
    bits = {k: int(re.search(rf'\b{k}\s*=\s*(\d+)\b', table).group(1)) for k in (*KEYS, 'Ctrl')}
    if len(set(bits.values())) != len(bits) or any(not 0 < x < 65536 or x & (x-1) for x in bits.values()):
        raise ValueError('Expected distinct one-bit key codes')
    rates = {}
    for field in ('max_translation', 'max_rotation'):
        value = re.search(rf'\b{field}\{{(\d*\.\d+|\d+)f\}}', cfg).group(1)
        rates[field] = float(value)
    return block, bits, rates


def compare(control=CONTROL):
    expr, bits, rates = extract(control)
    keys = ', '.join(f'{k}={v}' for k, v in bits.items())
    # Restrict generated code to a verified movement expression and numeric constants.
    unit = f"""
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
enum Key : std::uint16_t {{ {keys} }};
struct Config {{ float max_translation, max_rotation; }};
struct Motion {{ float forward, left, ccw; }};
struct Output {{ Motion chassis; }};
int main() {{
    const Config c{{{rates['max_translation']}f, {rates['max_rotation']}f}};
    std::uint16_t active_keys;
    while (std::cin >> active_keys) {{
        Output out{{}};
        {expr}
        std::cout << std::setprecision(9) << out.chassis.forward << ' '
                  << out.chassis.left << ' ' << out.chassis.ccw << std::endl;
    }}
}}
"""
    cases = list(itertools.product((0, 1), repeat=len(KEYS)))
    masks = [sum(value * bits[key] for key, value in zip(KEYS, case)) for case in cases]
    compiler = shutil.which('c++') or shutil.which('clang++') or shutil.which('g++')
    if not compiler:
        raise FileNotFoundError('A C++17 compiler is needed for this optional developer check')
    with TemporaryDirectory(prefix='rm-drive-check-') as scratch:
        source = Path(scratch) / 'movement.cpp'
        exe = Path(scratch) / ('movement.exe' if sys.platform == 'win32' else 'movement')
        source.write_text(unit, encoding='utf-8')
        subprocess.run([compiler, '-std=c++17', str(source), '-o', str(exe)],
                       check=True, timeout=45, cwd=scratch)
        output = subprocess.run([str(exe)], input='\n'.join(map(str, masks)) + '\n',
                                text=True, capture_output=True, timeout=5, check=True, cwd=scratch)
    rows = [tuple(map(float, row.split())) for row in output.stdout.splitlines()]
    if len(rows) != len(cases) or any(len(row) != 3 for row in rows):
        raise ValueError('Incomplete reference output')
    tolerance = 1e-6
    worst = 0.
    mismatches = []
    for case, row in zip(cases, rows):
        w, s, a, d, q, e, shift = case
        sim = drive_target(w-s, a-d, q-e, bool(shift))
        error = max(abs(x-y) for x, y in zip(row, sim))
        worst = max(worst, error)
        if error > tolerance:
            mismatches.append({'keys': [k for k, v in zip(KEYS, case) if v],
                               'reference': row, 'simulation': sim})
    return dict(passed=not mismatches, expression_sha256=EXPRESSION_SHA256,
                units=['m/s', 'm/s', 'rad/s'], source_limits=rates, keys=KEYS,
                compared=len(cases), max_abs_error=worst, tolerance=tolerance,
                mismatches=mismatches)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-dir', type=Path, default=CONTROL)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = compare(args.control_dir)
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + '\n', encoding='utf-8')
    print(text)
    sys.exit(0 if report['passed'] else 1)
