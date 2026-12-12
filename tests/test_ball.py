"""Gravity-only release and sports-ball contact checks with the MuJoCo carts."""
import json
from math import hypot
import unittest

from arena.world import World, STOP
from tools.scene import PROJECT, REVISION


def advance(world, steps, red=STOP):
    controls = [STOP] * len(world.carts)
    controls[0] = red
    for _ in range(steps):
        world.step(controls)
    return world.frame()["ball"]


class BallTest(unittest.TestCase):
    def test_explicit_free_training_only(self):
        self.assertIsNone(World("ul1").frame()["ball"])
        self.assertIsNone(World("ul1", free=True).frame()["ball"])
        with self.assertRaises(ValueError):
            World("ul1", ball=True)

    def check_drop(self, field, *, relief=False):
        world = World(field, free=True, ball=True, relief=relief)
        initial = world.frame()["ball"]
        self.assertEqual(initial["events"], [])
        self.assertEqual(initial["r"], .13)
        x, y, floor, _ = world.spawns[0]
        px, py, pz = initial["p"]
        self.assertAlmostEqual(pz - floor, .9, places=5)
        self.assertAlmostEqual(hypot(px - x, py - y), .65 if field == "uc" else 1.15,
                               places=5)
        for sx, sy, *_ in world.spawns:
            self.assertGreater(hypot(px - sx, py - sy), .5)

        falling = advance(world, 100)
        self.assertEqual(falling["events"], [])
        self.assertEqual(falling["p"][:2], [px, py])
        self.assertAlmostEqual(falling["p"][2], pz - .5 * 9.81 * .2**2, delta=.004)
        settled = advance(world, 500)
        events = settled["events"]
        self.assertEqual([e["other"] for e in events], ["地面"])
        self.assertEqual(set(events[0]), {"t", "other"})
        self.assertAlmostEqual(events[0]["t"], .4, delta=.02)
        # The UC spawn is on a bank, so the ball can roll downhill after landing.
        self.assertAlmostEqual(settled["p"][2], floor + .13, delta=.015)
        self.assertEqual(len(settled["q"]), 4)
        json.dumps(settled, allow_nan=False)
        self.assertEqual(initial["events"], [])
        return world

    def test_ul3_push_roll_wall_and_reset(self):
        world = self.check_drop("ul3")
        forward = (1., 0., 0., True, False)
        rolling = advance(world, 2000, forward)
        self.assertLess(rolling["p"][1], 0.)
        self.assertGreater(abs(rolling["q"][1]), .05)
        self.assertEqual([e["other"] for e in rolling["events"]], ["地面", "红方 01"])
        wall = advance(world, 2200, forward)
        self.assertAlmostEqual(wall["p"][1], -4 + .13, delta=.015)
        self.assertEqual([e["other"] for e in wall["events"]], ["地面", "红方 01", "围墙"])
        times = [e["t"] for e in wall["events"]]
        self.assertEqual(times, sorted(set(times)))
        self.assertEqual(len(rolling["events"]), 2)

        world.reset()
        again = world.frame()["ball"]
        self.assertEqual(again["events"], [])
        self.assertEqual(again["q"], [1., 0., 0., 0.])
        self.assertEqual(advance(world, 100)["p"][:2], again["p"][:2])
        self.assertEqual(advance(world, 250)["events"], wall["events"][:1])

    def test_ul3_relief(self):
        self.check_drop("ul3", relief=True)

    def test_ul1_clear_of_obstacles(self):
        self.check_drop("ul1")

    @unittest.skipUnless((PROJECT / ".cache" / (REVISION + ".zip")).is_file(),
                         "UC reference not cached")
    def test_uc_clear_of_other_carts(self):
        self.check_drop("uc")


if __name__ == "__main__":
    unittest.main()
