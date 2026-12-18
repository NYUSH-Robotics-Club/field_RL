"""Offline four-wheel controller with a pinned optional local native library.

The simulation never builds components, searches user-supplied paths or takes
a library name from a client. Each seat owns its previous velocity and buffers.
"""

import ctypes as ct
from hashlib import sha256
from math import hypot, isfinite
from pathlib import Path
import platform

from .cross_motion import CrossMotion, DEFAULT_LIMITS, MAX_LINEAR, MAX_TURN, WheelCommand, _INVALID

_ROOT = Path(__file__).resolve().parents[1] / "local-models"
_LIBRARIES = {
    ("Darwin", "arm64"): (
        "cross-motion-darwin-arm64.dylib",
        "b9b42a6e3eff2ce742d5d4c6fafff9d880c62d8c27596b37f92e3673d6f5b5f8",
    ),
    ("Linux", "x86_64"): (
        "cross-motion-linux-x86_64.so",
        "b0a3e34b78cbe6d3461740023c6772fdbb6d6338dded28e101540eb19561347f",
    ),
}
_Frame = ct.c_float * 11


class _PythonMotion(CrossMotion):
    native = False


class _NativeMotion(CrossMotion):
    native = True

    def __init__(self, drive):
        super().__init__()
        self._drive = drive
        self._input, self._output = _Frame(), _Frame()

    def step(self, dt, forward, left, ccw, boost, brake, wheel_rates):
        # The pinned binary has fixed limits. The reference implementation
        # shares its ramp state, so switching limits needs no controller reset.
        if self.limits != DEFAULT_LIMITS:
            return super().step(dt, forward, left, ccw, boost, brake, wheel_rates)
        axes = forward, left, ccw
        if not all(isfinite(x) and abs(x) <= 1.000001 for x in axes):
            self.reset()
            return _INVALID
        mode = 0 if all(x in (-1, 0, 1) for x in axes) else 1
        return self._run(mode, dt, axes, boost, brake, wheel_rates)

    def step_velocity(self, dt, forward, left, ccw, brake, wheel_rates):
        if self.limits != DEFAULT_LIMITS:
            return super().step_velocity(dt, forward, left, ccw, brake, wheel_rates)
        if not all(isfinite(x) for x in (forward, left, ccw)):
            self.reset()
            return _INVALID
        # Preserve the reference's behavior for large finite Python doubles
        # which cannot be passed directly through a float32 interface.
        if max(abs(forward), abs(left), abs(ccw)) > 1e30:
            gain = MAX_LINEAR / max(MAX_LINEAR, hypot(forward, left))
            forward, left = forward * gain, left * gain
            ccw = min(MAX_TURN, max(-MAX_TURN, ccw))
        return self._run(2, dt, (forward, left, ccw), False, brake, wheel_rates)

    def _run(self, mode, dt, axes, boost, brake, rates):
        if (
            not isfinite(dt)
            or not 0 < dt <= 0.1
            or len(rates) != 4
            or not all(isfinite(x) and abs(x) < 1e6 for x in rates)
        ):
            self.reset()
            return _INVALID
        data, out = self._input, self._output
        data[:] = (*self._previous, dt, *axes, *rates)
        limited = self._drive(mode, int(bool(boost)), int(bool(brake)), data, out)
        if limited not in (0, 1) or not all(map(isfinite, out)):
            self.reset()
            return _INVALID
        self._previous = tuple(out[8:])
        return WheelCommand(
            tuple(out[:4]), tuple(out[4:8]), self._previous, bool(limited), True
        )


def new_controller():
    """Return an independent seat with source geometry and native status."""
    entry = _LIBRARIES.get((platform.system(), platform.machine()))
    if entry is None or ct.sizeof(ct.c_void_p) != 8:
        return _PythonMotion()
    name, digest = entry
    path = _ROOT / name
    try:
        if (
            path.is_symlink()
            or not path.is_file()
            or path.stat().st_size > 1048576
            or sha256(path.read_bytes()).hexdigest() != digest
        ):
            return _PythonMotion()
        drive = ct.CDLL(str(path)).cross_drive_v1
        drive.argtypes = (ct.c_int, ct.c_int, ct.c_int, _Frame, _Frame)
        drive.restype = ct.c_int
    except (AttributeError, OSError):
        return _PythonMotion()
    return _NativeMotion(drive)
