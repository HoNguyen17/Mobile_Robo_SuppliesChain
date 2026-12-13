"""The robot's warning to workers (ADR-060, site layer): when the beacon is on, who it reaches and who notices.

A beacon (light and sound on the robot) reaches every worker within REACH_M of the robot's centre, with or without a
line of sight. Each worker has one draw u and one reaction r per run, seeded by the situation and the worker's index,
so every arm meets the same people (paired). At the first scan a worker is reached, the worker notices if u < p, and
then reacts with r: `worker_model.random_reaction(share=1)`, the reaction model of the mixed class. A worker who already
reacts is unchanged. Nothing about the robot's motion is decided here.

When the beacon is on (`Warning.beacon`):
    off       never
    always    always
    zone      while a confirmed person track is within ZONE_M of the robot (industrial proximity warnings)
    learned   while the risk watcher says so (`manoeuvre_policy.RiskWatcher.warning_on`: the learned risk at least tau,
              and HOLD_S after)
Pure Python, no ROS.
"""
import math
import random
from typing import Callable, Dict, List, Optional, Sequence, Tuple

REACH_M = 5.0      # the beacon reaches workers this close (centre to centre)
ZONE_M = 3.0       # the zone rule: on while a person track is this close
HOLD_S = 2.0       # the learned beacon stays on this long after the last decision at or above tau
P_MAIN = 0.7       # the chance of noticing of the main result (the mixed class's share of reactive workers)
MODES = ("off", "always", "zone", "learned")
# how a worker who notices reacts (sensitivity analysis of 2026-11-21): "full", as the mixed class; "weak", the same
# draw but WEAK_DELAY_S later and without stepping aside (a warning speeds the first response more than the evasive
# action, Lee et al. 2002)
REACTIONS = ("full", "weak")
WEAK_DELAY_S = 1.0


class Warning:
    """One run's beacon and the workers it reaches. `random_reaction(rng, share)` is worker_model.random_reaction."""

    def __init__(self, mode: str, p: float, seed: int, n_workers: int,
                 random_reaction: Callable[[random.Random, float], Optional[Dict[str, float]]],
                 reaction: str = "full") -> None:
        assert mode in MODES, mode
        assert reaction in REACTIONS, reaction
        self.mode, self.p, self.reaction = mode, float(p), reaction
        self.u, self.r = [], []
        for k in range(n_workers):          # drawn the same way whatever the arm and p (paired, and monotone in p)
            rng = random.Random(seed * 64 + k + 6007)
            self.u.append(rng.random())
            r = random_reaction(rng, 1.0)
            if r is not None and reaction == "weak":
                r = dict(r, delay_s=r["delay_s"] + WEAK_DELAY_S, side_m=0.0)
            self.r.append(r)
        self.reached, self.noticed = set(), set()
        self.reached_t = {}                 # worker index -> time first reached
        self.on_steps, self.steps = 0, 0

    def beacon(self, t: float, robot_xy: Tuple[float, float], tracks: Sequence[Dict], watcher=None) -> bool:
        if self.mode == "always":
            return True
        if self.mode == "zone":
            return any(math.hypot(tr["x"] - robot_xy[0], tr["y"] - robot_xy[1]) <= ZONE_M for tr in tracks)
        if self.mode == "learned":
            return bool(watcher is not None and watcher.warning_on(t))
        return False

    def reach(self, t: float, on: bool, robot_xy: Tuple[float, float], spots: Sequence[Optional[Tuple[float, float]]],
              sims: Sequence) -> List[int]:
        """Called at every scan: counts the beacon's time on, and when it is on, reaches the workers within REACH_M
        (who have started walking). Returns the workers who noticed now (their `sims[k].reaction` is set)."""
        self.steps += 1
        if not on:
            return []
        self.on_steps += 1
        now = []
        for k, p in enumerate(spots):
            if p is None or k in self.reached or math.hypot(p[0] - robot_xy[0], p[1] - robot_xy[1]) > REACH_M:
                continue
            self.reached.add(k)
            self.reached_t[k] = t
            if sims[k].reaction is None and self.u[k] < self.p and self.r[k] is not None:
                sims[k].reaction = dict(self.r[k])
                self.noticed.add(k)
                now.append(k)
        return now

    def summary(self) -> Dict:
        return {"mode": self.mode, "p": self.p, "reaction": self.reaction, "warned": sorted(self.reached), "noticed": sorted(self.noticed),
                "warned_t": {int(k): round(v, 2) for k, v in self.reached_t.items()},
                "on_share": self.on_steps / max(1, self.steps)}
