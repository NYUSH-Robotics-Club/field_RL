"""Build the reviewed offline four-wheel expressions on a developer machine.

Run python -m tools.build_cross_native --control-dir PATH/TO/control.
On macOS, add --zig-linux PATH/TO/zig for the Ubuntu 22.04 x86-64 build.
"""

import argparse
from hashlib import sha256
from pathlib import Path
import platform
import shutil
import subprocess
from tempfile import TemporaryDirectory

from tools.cross_motion_oracle import _template

_ROOT = Path(__file__).resolve().parents[1] / "local-models"
_MAC = "cross-motion-darwin-arm64.dylib"
_LINUX = "cross-motion-linux-x86_64.so"


def _unit(control_dir):
    # The oracle checks four SHA-256 pins and the keyboard expression before
    # rendering a self-contained unit. Never invoke any upstream build system.
    src, _ = _template(control_dir)
    header, main = src.split("int main() {")
    header = header.replace("#include <iomanip>", "").replace("#include <iostream>", "")
    mapping = main[main.index("const unsigned position") : main.index("unsigned mask;")]
    loop = main[
        main.index("const bool enabled=true;") : main.index("for (float v:target)")
    ]
    return (
        header
        + """
// Input: last body goal, step, three command axes, four wheel velocities.
// Output: wheel targets, torques and the next goal. No shared mutable state.
extern "C" __attribute__((visibility("default")))
int cross_drive_v1(int mode, int boost, int brake, const float* in, float* out) {
    Context c{};
    c.dt = in[3];
    Motion previous_{in[0],in[1],in[2]};
    Motion goal{in[4],in[5],in[6]};
    if (mode == 0) {
        const unsigned mask = (in[4]>0 ? W : in[4]<0 ? S : 0)
                            | (in[5]>0 ? A : in[5]<0 ? D : 0)
                            | (in[6]>0 ? Q : in[6]<0 ? E : 0)
                            | (boost ? Shift : 0);
        goal=keys(c.config,mask);
    } else if (mode == 1) {
        // Continuous normalized commands use the desktop adapter's scaling.
        const float fraction = boost ? 1.f : .5f;
        const float gain = fraction*c.config.max_translation /
                           std::max(1.f, std::hypot(in[4],in[5]));
        goal = {in[4]*gain,in[5]*gain,in[6]*fraction*c.config.max_rotation};
    }
    if (brake) { previous_={}; goal={}; }
    const auto rates=in+7;
    """
        + mapping
        + loop
        + """
    for(int i=0;i<4;++i){out[i]=target[i];out[4+i]=torque[i];}
    out[8]=previous_.forward; out[9]=previous_.left; out[10]=previous_.ccw;
    return peak > c.config.wheel_current_limit;
}
"""
    )


def build(control_dir, zig_linux=None):
    source = _unit(control_dir)
    if zig_linux:
        compiler = [
            str(Path(zig_linux).resolve()),
            "c++",
            "-target",
            "x86_64-linux-gnu.2.35",
        ]
        output = _LINUX
    else:
        output = {("Darwin", "arm64"): _MAC, ("Linux", "x86_64"): _LINUX}.get(
            (platform.system(), platform.machine())
        )
        if output is None:
            raise RuntimeError("Expected macOS arm64 or GNU/Linux x86-64")
        compiler = [shutil.which("c++") or "c++"]
    opts = [
        "-std=c++17",
        "-O2",
        "-ffp-contract=off",
        "-fno-exceptions",
        "-fno-rtti",
        "-fvisibility=hidden",
        "-fPIC",
    ]
    opts += (
        ["-dynamiclib", "-Wl,-install_name,@rpath/" + output]
        if output == _MAC
        else ["-shared", "-s", "-g0", "-Wl,-soname," + output]
    )
    _ROOT.mkdir(exist_ok=True, mode=0o700)
    with TemporaryDirectory(prefix=".cross-", dir=_ROOT) as tmp:
        work = Path(tmp)
        (work / "drive.cpp").write_text(source, encoding="utf-8")
        subprocess.run(
            compiler + opts + ["drive.cpp", "-o", output],
            cwd=work,
            check=True,
            timeout=300,
        )
        result = work / output
        digest = sha256(result.read_bytes()).hexdigest()
        result.replace(_ROOT / output)
    return output, digest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--control-dir", type=Path, required=True)
    parser.add_argument("--zig-linux", type=Path)
    args = parser.parse_args()
    name, sha = build(args.control_dir, args.zig_linux)
    print(f"{name}  {sha}")
