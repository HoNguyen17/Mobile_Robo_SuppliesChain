"""Worker positions shared by the site (ADR-055): every worker wears a tag, and the robot receives each worker's
position within RANGE_M whatever stands between them, DELAY_S late, with NOISE_M Gaussian noise per axis, at its
scan rate. Pure Python, no ROS.

The shared positions are merged with the robot's own tracks: one within MATCH_M of a confirmed lidar track is
dropped (the robot already sees that worker); the others become people tracks (`shared: True`) for the manoeuvre
planner and any chooser. The safety layer keeps the robot's own sensors (decision 3).
"""
import math
import random
from typing import Dict, List, Optional, Sequence, Tuple

RANGE_M = 6.0
DELAY_S = 0.2
NOISE_M = 0.10
VELOCITY_SPAN_S = 0.6
MATCH_M = 0.6
WALK_MPS = 0.2                # a shared worker this fast is walking
ID_BASE = 100000              # shared track ids, apart from the tracker's


class SharedPeople:
    def __init__(self, seed: int, range_m: float = RANGE_M, delay_s: float = DELAY_S, noise_m: float = NOISE_M
                 ) -> None:
        self.rng = random.Random(seed)
        self.range_m, self.delay_s, self.noise_m = range_m, delay_s, noise_m
        self.history = {}     # type: Dict[int, List[Tuple[float, float, float]]]   # worker -> (t, x, y), true

    def record(self, t: float, positions: Sequence[Optional[Tuple[float, float]]]) -> None:
        """The true worker positions now (None: not in the hall yet)."""
        for k, p in enumerate(positions):
            if p is not None:
                h = self.history.setdefault(k, [])
                h.append((t, p[0], p[1]))
                while len(h) > 2 and h[1][0] < t - self.delay_s - VELOCITY_SPAN_S - 1.0:
                    h.pop(0)

    @staticmethod
    def _at(h, t) -> Optional[Tuple[float, float]]:
        if not h or t < h[0][0] - 1e-9:
            return None
        if t >= h[-1][0]:
            return h[-1][1], h[-1][2]
        for (ta, xa, ya), (tb, xb, yb) in zip(h, h[1:]):
            if ta <= t <= tb:
                f = (t - ta) / (tb - ta) if tb > ta else 0.0
                return xa + f * (xb - xa), ya + f * (yb - ya)
        return h[-1][1], h[-1][2]

    def tracks(self, t: float, robot_xy: Tuple[float, float], radii: Sequence[float], own: Sequence[Dict]
               ) -> List[Dict]:
        """The shared people tracks to add at time t (none that the robot's own confirmed tracks already hold)."""
        out = []
        for k in sorted(self.history):
            ts = t - self.delay_s
            p = self._at(self.history[k], ts)
            q = self._at(self.history[k], ts - VELOCITY_SPAN_S)
            if p is None:
                continue
            x = p[0] + self.rng.gauss(0.0, self.noise_m)
            y = p[1] + self.rng.gauss(0.0, self.noise_m)
            vx = vy = 0.0
            if q is not None:     # from two noisy positions, as a tag system has them (not the true path)
                qx = q[0] + self.rng.gauss(0.0, self.noise_m)
                qy = q[1] + self.rng.gauss(0.0, self.noise_m)
                vx, vy = (x - qx) / VELOCITY_SPAN_S, (y - qy) / VELOCITY_SPAN_S
            if math.hypot(x - robot_xy[0], y - robot_xy[1]) > self.range_m:
                continue
            if any(math.hypot(x - tr["x"], y - tr["y"]) < MATCH_M for tr in own):
                continue
            moving = math.hypot(vx, vy) >= WALK_MPS
            out.append({"id": ID_BASE + k, "x": round(x, 3), "y": round(y, 3), "vx": round(vx, 3),
                        "vy": round(vy, 3), "r": float(radii[k]), "moving": moving, "confirmed": True,
                        "person": True, "shared": True})
        return out
