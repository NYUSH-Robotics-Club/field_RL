"""An indoor sports ball for free driving practice. Only gravity and contacts move it."""
from collections import deque
from math import cos, hypot, sin
import re

import mujoco as mj
import numpy as np


RADIUS = .13


def body(spawns):
    """Append after the carts. UC has a second cart directly ahead in the lane."""
    x, y, floor, yaw = spawns[0]
    dx, dy = cos(yaw), sin(yaw)
    ahead = any(hypot(x + 1.15 * dx - sx, y + 1.15 * dy - sy) < .55
                for sx, sy, *_ in spawns[1:])
    distance = .65 if ahead else 1.15
    return f"""
    <body name="sports_ball" pos="{x + distance * dx} {y + distance * dy} {floor + .90}">
      <freejoint name="sports_ball_root"/>
      <geom name="sports_ball" type="sphere" size="{RADIUS}" mass=".55"
            condim="6" priority="2" friction=".75 .003 .002"
            solref=".012 .45" rgba=".75 1 .08 1"/>
    </body>"""


class Ball:
    def __init__(self, model):
        self.model = model
        self.geom = model.geom("sports_ball").id
        root = model.joint("sports_ball_root")
        self._p = int(root.qposadr[0])
        self._v = int(root.dofadr[0])
        self._walls = {
            mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, name)
            for name in ("red_side", "red_end", "blue_side", "blue_end")
        } - {-1}
        # Match only chassis root bodies (cart_0, cart_1, ...), never projectile pools (cart_0_ball0).
        carts = [i for i in range(model.nbody)
                 if re.fullmatch(r"cart_\d+", model.body(i).name) and model.body_rootid[i] == i]
        side = max(1, len(carts) // 2)
        self._cars = {cart: f"{'红' if i < side else '蓝'}方 {i % side + 1:02d}"
                      for i, cart in enumerate(carts)}
        self._events = deque(maxlen=8)
        self._last = {}

    def reset(self):
        self._events.clear()
        self._last.clear()

    def release(self, data):
        """After the carts settle, restore only the ball to its fixed rest pose."""
        self.reset()
        p, v = self._p, self._v
        data.qpos[p:p+7] = self.model.qpos0[p:p+7]
        data.qvel[v:v+6] = 0.
        data.qacc_warmstart[v:v+6] = 0.
        mj.mj_forward(self.model, data)

    def _other(self, geom, contact):
        root = self.model.body_rootid[self.model.geom_bodyid[geom]]
        if root in self._cars:
            return self._cars[root]
        if geom in self._walls:
            return "围墙"
        if abs(contact.frame[2]) >= .65:
            return "地面"
        # UC uses an anonymous mesh for the perimeter and other vertical faces.
        x, y = contact.pos[:2]
        if not self._walls and (abs(x) > 13.4 or abs(y) > 7.4):
            return "围墙"
        return "场地障碍"

    def step(self, data, t_seconds):
        """Group a push or successive bounces until a full second of separation."""
        pairs = data.contact.geom
        for i in np.flatnonzero((pairs[:, 0] == self.geom) | (pairs[:, 1] == self.geom)):
            contact = data.contact[int(i)]
            a, b = contact.geom
            other = self._other(b if a == self.geom else a, contact)
            if t_seconds - self._last.get(other, -2.) >= 1.:
                self._events.append({"t": round(float(t_seconds), 3), "other": other})
            self._last[other] = t_seconds

    def frame(self, data):
        p = self._p
        return dict(p=data.qpos[p:p+3].round(6).tolist(),
                    q=data.qpos[p+3:p+7].round(7).tolist(),
                    r=RADIUS, events=list(self._events))
