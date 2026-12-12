"""End-to-end UL3 highland checks using the room clock and MuJoCo contacts."""
import json
import tempfile
import unittest

import mujoco as mj

from arena.session import Room


# Independent of the scoring rectangles. These are physical UL3 platform centres.
PADS = (("red", -2.5, .8), ("blue", 2.5, -.8))


class HighlandContactsTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.room = Room("ul3", folder.name)
        self.room.load()
        self.assertIsNone(self.room.fault)
        self.room.command("host", {"type": "_join"}, 0.)

    def state(self):
        self.room.publish()
        return json.loads(self.room.packet)

    def drive_stationary(self, seats, owners, *, free=False):
        """Place only at t=0. Thereafter all six cars run in the physics engine."""
        world = self.room.world
        self.assertEqual(world.tick, 0)
        self.room.command("host", {"type": "seat", "i": seats[0]}, 8. if free else 0.)
        for seat, (_, x, y) in zip(seats, PADS):
            root = world.carts[seat].qpos_adr
            world.data.qpos[root:root + 2] = (x, y)
            # Preserve the settled suspension height above the new support.
            world.data.qpos[root + 2] += .2012 - world.spawns[seat][2]
        mj.mj_forward(world.model, world.data)

        for second in range(1, 9):
            self.room.advance(second + (8. if free else 0.), 500)
            frame = self.state()
            self.assertEqual(frame["t"], second)
            self.assertFalse(frame["ended"])
            self.assertIsNone(frame["winner"])
            self.assertEqual(frame["free"], free)
            self.assertEqual(frame["duration"], None if free else 300)
            zones = {z["id"]: z for z in frame["zones"]}
            self.assertEqual(zones["center"]["active"], [])
            for seat, owner, (side, x, y) in zip(seats, owners, PADS):
                with self.subTest(second=second, pad=side, training=free):
                    car = frame["cars"][seat]
                    self.assertAlmostEqual(car["p"][0], x, delta=.001)
                    self.assertAlmostEqual(car["p"][1], y, delta=.001)
                    self.assertLess(car["v"], .001)
                    # Check actual wheel-to-platform pairs in either geom order.
                    pad = world.model.geom(side + "_top_pad").id
                    supported = {
                        world.model.body(world.model.geom_bodyid[geom]).name
                        for contact in world.data.contact if pad in contact.geom
                        for geom in contact.geom if geom != pad
                    }
                    self.assertEqual(supported, {f"cart_{seat}_wheel{i}" for i in range(4)})
                    zone = zones[side + "_high"]
                    self.assertEqual(zone["active"], [owner])
                    self.assertEqual(zone[owner], min(second, 5))
                    self.assertEqual(zone["owner"], owner if second >= 5 else None)
            elapsed = max(0, second - 5)
            red = owners.count("red") * elapsed
            blue = owners.count("blue") * elapsed
            if free:
                self.assertEqual(frame["scores"], [None, None])
                self.assertEqual(frame["heldSeconds"], {"red": red, "blue": blue})
            else:
                self.assertEqual(frame["scores"], [600 - blue, 600 - red])
                self.assertEqual(frame["heldSeconds"], {})

    def test_opposing_teams_hold_one_highland_each(self):
        self.drive_stationary((0, 3), ("red", "blue"))

    def test_two_highlands_then_switch_to_training_and_back(self):
        self.drive_stationary((0, 1), ("red", "red"))
        self.room.command("host", {"type": "timing", "timing": "free"}, 8.)
        self.assertEqual(self.state()["heldSeconds"], {"red": 0, "blue": 0})
        self.drive_stationary((3, 4), ("blue", "blue"), free=True)
        self.room.command("host", {"type": "timing", "timing": "match"}, 16.)
        frame = self.state()
        self.assertEqual(frame["t"], 0)
        self.assertEqual(frame["scores"], [600, 600])
        self.assertEqual(frame["heldSeconds"], {})
        for zone in frame["zones"]:
            self.assertEqual((zone["red"], zone["blue"], zone["owner"]), (0, 0, None))


if __name__ == "__main__":
    unittest.main()
