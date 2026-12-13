"""ADR-077: pure-Python fault injectors for the offline harness, and the telemetry a monitor would see.

A fault is installed around one `scenario_harness.run` call and removed afterwards; nothing in the repository's
navigation or harness code changes, and without a FaultRun the harness runs exactly as before. The injector reaches
the run through the harness's existing chooser hooks (`watch` every control step, `override` for direct commands)
and, for the duration of the call only, wraps three module functions in this process (`scenario_harness.raycast`,
`replan_policy.decide`, `planner_core.path_blocked_ahead`), as ADR-064's counterfactuals did.

Fault kinds (onset and size drawn from the run's seed, `draw`):
    stuck         the wheels turn but the body moves at a fraction k of their speed (stuck or wheel slip)
    oscillation   the commands swing the turn rate from side to side about zero (a controller fault), through `override`
    drift         the pose estimate drifts away from the true pose at a steady rate; monitor view only: the robot here
                  drives on the true pose (the harness has no localisation), so the closed-loop effect is not modelled
    stale         the lidar hangs: no new scan, the world model keeps the last one (closed loop) and the scan age grows
    storm         the planner replaces the path at every scan (a replanning storm), closed loop

Telemetry (what the stack publishes): per control step (20 Hz) the commanded speed and turn rate, wheel odometry
(with a seeded per-run scale error and noise, an assumption: the harness wheels are exact), the pose estimate and
the follower's hold flag; per scan (5 Hz) the scan age and the scan-to-map residual (share of lidar hits farther than
0.10 m from any static map cell, from the estimated pose); and the times of executed replans.
"""
import math
import random
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

KINDS = ("stuck", "oscillation", "drift", "stale", "storm")
HELD_OUT = "storm"                     # ADR-077: no rule is designed for it
ONSET_S = (8.0, 25.0)                  # fault onset, seconds after the reset
ODO_SCALE = 0.05                       # wheel odometry: per-run scale error up to +- this ...
ODO_NOISE = 0.01                       # ... and Gaussian noise (m/s, rad/s) per sample
MATCH_M = 0.10                         # a lidar hit within this of a static cell matches the map
PERSON_M = 0.6                         # hits this close to a confirmed track are a person, not the map (left out)
MIN_HITS = 20                          # fewer map-candidate hits than this: the residual keeps its last value
SCAN_DT = 0.2


def draw(kind: Optional[str], seed: int) -> Dict[str, Any]:
    """The fault's parameters for this run (None: a clean run); the same seed gives the same fault."""
    rng = random.Random(seed * 7703 + 29)
    p = {"kind": kind, "odo_scale": 1.0 + rng.uniform(-ODO_SCALE, ODO_SCALE), "odo_seed": rng.randrange(1 << 30)}
    if kind is None:
        return p
    if kind not in KINDS:
        raise ValueError("unknown fault %r" % (kind,))
    p["onset"] = rng.uniform(*ONSET_S)
    if kind == "stuck":
        p.update(duration=rng.uniform(6.0, 10.0), k=rng.uniform(0.0, 0.3))
    elif kind == "oscillation":
        p.update(duration=rng.uniform(5.0, 8.0), amp=rng.uniform(1.0, 1.5), peak=rng.uniform(0.5, 1.0), v=0.12)
    elif kind == "drift":
        p.update(duration=math.inf, rate=rng.uniform(0.02, 0.06), heading=rng.uniform(-math.pi, math.pi))
    elif kind == "stale":
        p.update(duration=rng.uniform(3.0, 8.0))
    else:
        p.update(duration=rng.uniform(6.0, 10.0))
    return p


class FaultRun:
    """One run's injector and telemetry recorder: pass it as the harness's `chooser`, inside `with fr.installed():`."""

    def __init__(self, params: Dict[str, Any]) -> None:
        self.p = dict(params)
        self.kind = self.p.get("kind")
        self.now = 0.0
        self.t = 0.0                    # the harness sets chooser.t at each scan
        self.odo_rng = random.Random(self.p["odo_seed"])
        self.control: List[Tuple[float, float, float, float, float, float, float, float, float]] = []
        self.rays: List[Tuple[float, ...]] = []   # per beam: scan t, lidar x, lidar y, angle, range, frozen
        self.scans: List[Tuple[float, float]] = []                # (scan t, scan age)
        self.replans: List[float] = []
        self._beam = 0
        self._frozen: List[float] = []
        self._fresh_t = 0.0
        self._slip0 = None
        self._last_w = 0.0
        self._osc_sign = 0.0
        self._saved: Dict[str, Any] = {}

    def active(self, t: float) -> bool:
        return self.kind is not None and self.p["onset"] <= t < self.p["onset"] + self.p["duration"]

    def drift_at(self, t: float) -> Tuple[float, float]:
        if self.kind != "drift" or t < self.p["onset"]:
            return 0.0, 0.0
        d = self.p["rate"] * (t - self.p["onset"])
        return d * math.cos(self.p["heading"]), d * math.sin(self.p["heading"])

    # ---- chooser hooks ----
    def watch(self, t: float, robot: Any, workers: Any, contacts: int) -> None:
        self.now = t
        self._last_w = robot.cmd[1]
        if self.kind == "stuck":
            if self._slip0 is None:
                self._slip0 = robot.slip_lin
            robot.slip_lin = self._slip0 * (self.p["k"] if self.active(t) else 1.0)
        dx, dy = self.drift_at(t)
        s = self.p["odo_scale"]
        self.control.append((t, robot.x + dx, robot.y + dy, robot.yaw,
                             robot.v * s + self.odo_rng.gauss(0.0, ODO_NOISE),
                             robot.w * s + self.odo_rng.gauss(0.0, ODO_NOISE), robot.cmd[0], robot.cmd[1],
                             0.0))

    def override(self, t: float, pose: Any, free: Any) -> Optional[Tuple[float, float]]:
        if self.kind != "oscillation" or not self.active(t):
            return None
        # bang-bang with hysteresis on the commanded turn rate: push the other way once it passes +-peak, so the
        # smoothed rate (2 rad/s^2) swings about zero whatever it was at the onset
        peak = self.p["peak"]
        if self._osc_sign == 0:
            self._osc_sign = -1.0 if self._last_w > 0 else 1.0
        if self._last_w >= peak:
            self._osc_sign = -1.0
        elif self._last_w <= -peak:
            self._osc_sign = 1.0
        return self.p["v"], self.p["amp"] * self._osc_sign

    # ---- wrapped module functions ----
    def _raycast(self, orig):
        def wrapped(lx, ly, a, workers, site=None):
            k = self._beam
            self._beam += 1
            ts = self.now + 0.05            # the scan runs at the first physics step after the last control step
            if self.kind == "stale" and self.active(ts) and self._frozen_ready():
                r, frozen = self._frozen[k % len(self._frozen)], 1.0   # the hung driver: the last scan again
            else:
                r, frozen = orig(lx, ly, a, workers, site), 0.0
                self._store_fresh(k, r, ts)
            self.rays.append((ts, lx, ly, a, r, frozen))
            return r
        return wrapped

    def _frozen_ready(self) -> bool:
        return bool(self._frozen) and len(self._frozen) == self._n_beams

    def _store_fresh(self, k: int, r: float, ts: float) -> None:
        i = k % self._n_beams
        if i == 0:
            self._new = []
        self._new.append(r)
        if i == self._n_beams - 1:
            self._frozen = self._new
            self._fresh_t = ts

    def _decide(self, orig):
        def wrapped(reason, cur, new, now, last_switch, new_person=False, wait=False):
            if self.kind == "storm" and self.active(now) and new is not None:
                sw, why = True, "storm"
            else:
                sw, why = orig(reason, cur, new, now, last_switch, new_person, wait)
            if sw:
                self.replans.append(round(now, 2))
            return sw, why
        return wrapped

    def _blocked(self, orig):
        def wrapped(*args, **kwargs):
            if self.kind == "storm" and self.active(self.now + 0.05):
                return True
            return orig(*args, **kwargs)
        return wrapped

    def installed(self):
        fr = self

        class _Ctx:
            def __enter__(self_inner):
                import scenario_harness as sh
                fr._n_beams = sh.N_BEAMS
                fr._new = []
                fr._saved = {"raycast": sh.raycast, "decide": sh.rp.decide, "blocked": sh.pc.path_blocked_ahead}
                sh.raycast = fr._raycast(sh.raycast)
                sh.rp.decide = fr._decide(sh.rp.decide)
                sh.pc.path_blocked_ahead = fr._blocked(sh.pc.path_blocked_ahead)
                return fr

            def __exit__(self_inner, *exc):
                import scenario_harness as sh
                sh.raycast = fr._saved["raycast"]
                sh.rp.decide = fr._saved["decide"]
                sh.pc.path_blocked_ahead = fr._saved["blocked"]
                return False

        return _Ctx()

    # ---- after the run ----
    def telemetry(self, keep: Dict[str, Any], site: Any, goal: Tuple[float, float]) -> Dict[str, Any]:
        """Arrays of the monitor's view. keep: the harness's `keep` dict of this run (hold flags, tracks)."""
        c = np.array(self.control, dtype=float).reshape(-1, 9)
        state = keep.get("state") or []
        hold = np.zeros(len(c))
        for i, s in enumerate(state[:len(c)]):
            hold[i] = 1.0 if s[3] else 0.0
        person = np.full(len(c), 5.0)
        tracks = keep.get("tracks") or []
        if tracks and len(c):
            ts = np.array([tt for tt, _ in tracks])
            near = []
            for tt, trs in tracks:
                ds = [math.hypot(d["x"] - x, d["y"] - y) for d in trs if d.get("confirmed")
                      for x, y in [_pose_at(c, tt)]]
                near.append(min(ds) if ds else 5.0)
            idx = np.clip(np.searchsorted(ts, c[:, 0], side="right") - 1, 0, len(near) - 1)
            person = np.minimum(np.array(near)[idx], 5.0)
        scan_t, age, resid = self._scan_series(site, tracks)
        return {"t": c[:, 0], "x": c[:, 1], "y": c[:, 2], "yaw": c[:, 3], "v_odo": c[:, 4], "w_odo": c[:, 5],
                "v_cmd": c[:, 6], "w_cmd": c[:, 7], "hold": hold, "person": person,
                "dist_goal": np.hypot(c[:, 1] - goal[0], c[:, 2] - goal[1]) if len(c) else np.zeros(0),
                "scan_t": scan_t, "scan_age": age, "residual": resid, "replans": np.array(self.replans, dtype=float)}

    def _scan_series(self, site: Any, tracks: Optional[list] = None) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        if not self.rays:
            return np.zeros(0), np.zeros(0), np.zeros(0)
        r = np.array(self.rays, dtype=float)
        n = self._n_beams
        m = (len(r) // n) * n
        r = r[:m].reshape(-1, n, 6)
        scan_t = r[:, 0, 0]
        occ = dilated_occupancy(site)
        res = np.empty(len(scan_t))
        age = np.empty(len(scan_t))
        last_fresh = 0.0
        tr_t = np.array([tt for tt, _ in tracks]) if tracks else np.zeros(0)
        for s in range(len(scan_t)):
            ts = scan_t[s]
            rng = r[s, :, 4]
            if r[s, 0, 5] != 0.0 and s > 0:       # no new message: the monitor still holds the last fresh scan
                age[s] = ts - last_fresh + SCAN_DT
                res[s] = res[s - 1]
                continue
            last_fresh = ts
            age[s] = SCAN_DT                       # the age of the newest scan message at this scan time
            dx, dy = self.drift_at(ts)
            hit = rng < 3.49
            px = r[s, :, 1] + rng * np.cos(r[s, :, 3])     # where the hit truly is, to leave out tracked people
            py = r[s, :, 2] + rng * np.sin(r[s, :, 3])
            if len(tr_t):
                k = int(np.clip(np.searchsorted(tr_t, ts) - 1, 0, len(tr_t) - 1))
                for d in tracks[k][1]:
                    if d.get("confirmed"):
                        hit &= np.hypot(px - d["x"], py - d["y"]) > PERSON_M
            if hit.sum() < MIN_HITS:
                res[s] = res[s - 1] if s > 0 else 0.0
                continue
            hx = px[hit] + dx                               # as the monitor places them: from the estimated pose
            hy = py[hit] + dy
            res[s] = float(np.mean(~occ_lookup(occ, site, hx, hy)))
        return scan_t, age, res


def _pose_at(c: np.ndarray, t: float) -> Tuple[float, float]:
    i = int(np.clip(np.searchsorted(c[:, 0], t), 0, len(c) - 1))
    return float(c[i, 1]), float(c[i, 2])


_OCC: Dict[int, np.ndarray] = {}


def dilated_occupancy(site: Any) -> np.ndarray:
    """The static map grown by MATCH_M (square), as a boolean array [j, i]; cached per site."""
    key = id(site)
    if key not in _OCC:
        g = np.array(site.data, dtype=bool).reshape(site.h, site.w)
        k = int(math.ceil(MATCH_M / site.res))
        d = g.copy()
        for di in range(-k, k + 1):
            for dj in range(-k, k + 1):
                d |= np.roll(np.roll(g, dj, axis=0), di, axis=1)
        _OCC[key] = d
    return _OCC[key]


def occ_lookup(occ: np.ndarray, site: Any, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    i = np.floor((x - site.ox) / site.res).astype(int)
    j = np.floor((y - site.oy) / site.res).astype(int)
    inside = (i >= 0) & (i < site.w) & (j >= 0) & (j < site.h)
    out = np.ones(len(x), dtype=bool)          # outside the map counts as a match (walls)
    out[inside] = occ[j[inside], i[inside]]
    return out
