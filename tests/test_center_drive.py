"""UL3 spawn-to-centre drive. Refresh the verified trace from the project root:

    PYTHONPATH=. python tests/test_center_drive.py --report
"""
import json
from math import hypot
from pathlib import Path
import platform
import sys
import unittest

import mujoco

from arena.world import PERIOD, STOP, World


def steer(world, seat, path):
    """Express the next world-space waypoint in the moving chassis frame."""
    if not path:
        return STOP
    cart = world.carts[seat]
    rotation = world.data.xmat[cart.body_id].reshape(3, 3)
    x, y = world.data.qpos[cart.qpos_adr:cart.qpos_adr + 2]
    dx, dy = path[0][0] - x, path[0][1] - y
    distance = hypot(dx, dy)
    if distance < .09:
        path.pop(0)
        return STOP
    scale = max(.25, distance)
    forward = (rotation[0, 0] * dx + rotation[1, 0] * dy) / scale
    left = (rotation[0, 1] * dx + rotation[1, 1] * dy) / scale
    return forward, left, 0., True, False


def drive():
    world = World("ul3", relief=True)
    red = [(-4.75, -1.88), (-.7, -1.88), (-.7, 0.)]
    blue = [(-x, -y) for x, y in red]
    frames = [world.frame()]
    # Steering is the only input. Never write a pose or touch league state.
    for tick in range(25000):
        commands = [STOP] * len(world.carts)
        commands[0] = steer(world, 0, red)
        if tick >= 4500:  # Blue starts nine seconds later.
            commands[3] = steer(world, 3, blue)
        if tick == 13200:
            red.append((-.7, -2.4))
        if tick == 20800:
            blue.append((.7, 2.4))
        world.step(commands)
        if world.tick % 500 == 0:
            frames.append(world.frame())
    return frames


def center(frame):
    return next(z for z in frame["zones"] if z["id"] == "center")


class CenterDriveTest(unittest.TestCase):
    def test_center_drive(self):
        frames = self.frames = drive()
        self.assertEqual(len(frames), 51)
        for second, frame in enumerate(frames):
            self.assertEqual(frame["t"], second)
            self.assertFalse(frame["ended"])
            self.assertEqual(len(frame["cars"]), 6)
            for z in frame["zones"]:
                if z["id"] != "center":
                    self.assertEqual((z["active"], z["owner"]), ([], None))

        # Allow small platform-dependent differences in braking and contact.
        for seat, first, last, x, y in (
            (0, 0, 0, -4.75, 2.55), (3, 0, 9, 4.75, -2.55),
            (0, 14, 26, -.7, 0.), (3, 23, 41, .7, 0.),
            (0, 31, 50, -.7, -2.4), (3, 46, 50, .7, 2.4),
        ):
            for t in range(first, last + 1):
                car = frames[t]["cars"][seat]
                px, py = car["p"][:2]
                self.assertLess(hypot(px - x, py - y), .15, (seat, t))
                self.assertLess(car["v"], .05, (seat, t))
        for seat, t, sign in ((0, 8, -1), (3, 17, 1)):
            car = frames[t]["cars"][seat]
            self.assertAlmostEqual(car["p"][0], sign * 2.5, delta=.20)
            self.assertAlmostEqual(car["p"][1], sign * 1.88, delta=.12)
            self.assertGreater(car["v"], .5)

        def check(t, active, progress, owner, scores):
            zone = center(frames[t])
            self.assertEqual(zone["active"], active, t)
            self.assertEqual((zone["red"], zone["blue"]), progress, t)
            self.assertEqual(zone["owner"], owner, t)
            self.assertEqual(frames[t]["scores"], scores, t)

        for t in range(11):
            check(t, [], (0, 0), None, [600, 600])
        for t in range(11, 15):
            check(t, ["red"], (t - 10, 0), None, [600, 600])
        for t in range(15, 31):
            active = ["red"] if t < 20 else ["red", "blue"]
            check(t, active, (5, 0), "red", [600, 600 - (t - 15)])
        # Physical exit precedes expiry of the two-second activation hold.
        self.assertLess(frames[29]["cars"][0]["p"][1], -1.5)
        for t in range(31, 35):
            check(t, ["blue"], (35 - t, 0), "red", [600, 600 - (t - 15)])
        for t in range(35, 40):
            check(t, ["blue"], (0, t - 35), None, [600, 580])
        for t in range(40, 46):
            check(t, ["blue"], (0, 5), "blue", [600 - (t - 40), 580])
        self.assertGreater(frames[44]["cars"][3]["p"][1], 1.5)
        for t in range(46, 50):
            check(t, [], (0, 50 - t), "blue", [600 - (t - 40), 580])
        check(50, [], (0, 0), None, [590, 580])


def report():
    case = CenterDriveTest("test_center_drive")
    case.test_center_drive()  # Export only after all assertions have passed.
    samples = []
    for t in (0, 8, 11, 15, 16, 17, 20, 23, 28, 29, 30, 31, 35, 36, 40, 41, 44, 45, 46, 50):
        frame = case.frames[t]
        zone = center(frame)
        samples.append(dict(
            time_s=t,
            vehicles=[dict(seat=i, xy_m=frame["cars"][i]["p"][:2],
                           speed_mps=frame["cars"][i]["v"]) for i in (0, 3)],
            active=zone["active"], owner=zone["owner"],
            progress=[zone["red"], zone["blue"]], scores=frame["scores"],
        ))
    data = dict(field="ul3", relief=True, profile="sample", platform=platform.system(),
                mujoco=mujoco.__version__, timestep_s=PERIOD, steps=25000,
                team_order=["red", "blue"], passed=True, center=samples)
    path = Path(__file__).resolve().parents[1] / "docs/verification/v04/center-drive.json"
    path.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    if sys.argv[1:] == ["--report"]:
        report()
    else:
        unittest.main()
