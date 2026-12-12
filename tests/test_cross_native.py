"""Run as standalone tests on both the local macOS and Linux simulation hosts."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from arena import cross_native as module
from arena.cross_motion import CrossMotion

_ZERO = (0.0,) * 4


class TestCrossNative(unittest.TestCase):
    def test_unsupported_machine_never_loads(self):
        with (
            patch.object(module.platform, "machine", return_value="unlisted"),
            patch.object(module.ct, "CDLL") as load,
        ):
            state = module.new_controller()
            self.assertFalse(state.native)
            load.assert_not_called()
        self.assertIsInstance(state, CrossMotion)
        self.assertTrue(state.step(0.002, 1, 0, 0, False, False, _ZERO).valid)

    def test_missing_or_modified_library_never_loads(self):
        with (
            TemporaryDirectory() as tmp,
            patch.object(module, "_ROOT", Path(tmp)),
            patch.object(module.ct, "CDLL") as load,
        ):
            self.assertFalse(module.new_controller().native)
            for filename, _ in module._LIBRARIES.values():
                (Path(tmp) / filename).write_bytes(b"altered")
            self.assertFalse(module.new_controller().native)
            load.assert_not_called()

    def test_seats_braking_invalid_feedback_and_reset(self):
        first, second = module.new_controller(), module.new_controller()
        for _ in range(80):
            first.step(0.002, 1, 0, 0, True, False, _ZERO)
        self.assertEqual(
            second.step(0.002, 0, 0, 0, False, False, _ZERO).velocity, (0.0,) * 3
        )
        self.assertGreater(
            first.step(0.002, 0, 0, 0, False, False, _ZERO).velocity[0], 0.4
        )
        brake = first.step(0.002, 1, 1, 1, True, True, (2.0,) * 4)
        self.assertTrue(brake.valid)
        self.assertEqual(brake.velocity, (0.0,) * 3)
        self.assertTrue(all(x < 0 for x in brake.torques))
        for dt, axis, rates in [
            (0.0, 1, _ZERO),
            (0.002, 1, (1.0,)),
            (0.002, 2, _ZERO),
            (0.002, math.nan, _ZERO),
            (0.002, 1, (math.inf,) * 4),
        ]:
            first.step(0.002, 1, 0, 0, True, False, _ZERO)
            invalid = first.step(dt, axis, 0, 0, True, False, rates)
            self.assertFalse(invalid.valid)
            self.assertEqual(invalid.torques, _ZERO)
            self.assertEqual(
                first.step(0.002, 0, 0, 0, False, False, _ZERO).velocity, (0.0,) * 3
            )

    def test_continuous_and_physical_velocity_inputs(self):
        candidate, reference = module.new_controller(), CrossMotion()
        for method, axes in [
            ("step", (0.6, -0.9, -0.7, True)),
            ("step_velocity", (-1.0, 1.2, 1.45)),
        ]:
            for _ in range(170):
                args = 0.002, *axes, False, (1.0, 3.0, -5.0, 7.0)
                a, b = (
                    getattr(candidate, method)(*args),
                    getattr(reference, method)(*args),
                )
                self.assertTrue(a.valid)
                for x, y in zip(
                    (*a.velocity, *a.targets, *a.torques),
                    (*b.velocity, *b.targets, *b.torques),
                ):
                    self.assertAlmostEqual(x, y, delta=1e-4)

    def test_native_keyboard_parity(self):
        # Same 128 combinations and feedback pattern as the developer oracle.
        # No need to ship upstream sources or a compiler to a simulation host.
        candidate, reference = module.new_controller(), CrossMotion()
        entry = module._LIBRARIES.get(
            (module.platform.system(), module.platform.machine())
        )
        if not entry or not (module._ROOT / entry[0]).is_file():
            self.skipTest("No private build for this platform")
        self.assertTrue(
            candidate.native, "Local chassis binary failed verification or loading"
        )
        limited = 0
        for n in range(128):
            candidate.reset()
            reference.reset()
            w, s, a, d, q, e, boost = [int(bool(n & (1 << i))) for i in range(7)]
            for j in range(170):
                rates = (
                    _ZERO
                    if j % 5 == 0
                    else tuple(
                        12.0 * math.sin(0.13 * j + 0.6 * i + 0.25 * n) for i in range(4)
                    )
                )
                args = 0.002, w - s, a - d, q - e, bool(boost), False, rates
                native, ref = candidate.step(*args), reference.step(*args)
                self.assertTrue(native.valid)
                self.assertEqual(native.limited, ref.limited)
                limited += native.limited
                for x, y in zip(
                    (*native.targets, *native.torques), (*ref.targets, *ref.torques)
                ):
                    self.assertAlmostEqual(x, y, delta=1e-4)
                for x, y in zip(native.velocity, ref.velocity):
                    self.assertAlmostEqual(x, y, delta=1e-5)
        self.assertEqual(limited, 19655)


if __name__ == "__main__":
    unittest.main()
