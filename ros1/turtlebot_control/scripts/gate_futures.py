"""The gate's view of people through the learned predictor (ADR-054). Pure Python with numpy, no ROS: the robot and
the training tools compute these inputs the same way.

The people network of ADR-046 runs on every track as on the robot, but its futures are kept under their own keys
(`gate_futures`, `gate_horizons`), which the manoeuvre planner never reads: the planner still plans at constant
velocity (ADR-046 failed because the planner planned against the network's worst future and froze). The gate reads:

    per candidate   gap_net_likely   the smallest gap to any person's most likely future
                    gap_net_min      the smallest gap over every future at least P_MIN likely
                    p_net_contact    the summed chance (renormalised per person over those futures) of the futures in
                                     which the gap is below zero
    per decision    for the 2 nearest people: how long they have stood (/ STOOD_CAP_S), their last walking speed
                    (m/s), how long they have been tracked (/ TRACKED_CAP_S); zeros when fewer people are seen
"""
import math
from typing import Callable, Dict, List, Sequence, Tuple

import numpy as np

import manoeuvre_planner as mp
import people_hypotheses as ph
import people_predictor as pp

NAMES = ("gap_net_likely", "gap_net_min", "p_net_contact",
         "stood_1", "walk_1", "tracked_1", "stood_2", "walk_2", "tracked_2")
NEAREST = 2
STOOD_CAP_S = 15.0
TRACKED_CAP_S = 10.0
EXTRA = len(NAMES)


def gate_view(predictor: "pp.Predictor", t: float, tracks: Sequence[Dict],
              robot: Tuple[float, float, float, float, float], occupied: Callable[[float, float], bool]) -> List[Dict]:
    """The tracks with the network's futures under the gate's keys and the history numbers added; the planner's keys
    (`futures`, `horizons`, `futures_t`) are left out, so the planner sees exactly what it sees without a network."""
    out = []
    for d in predictor.update(t, tracks, robot, occupied):
        d = dict(d)
        f = d.pop("futures", None)
        hz = d.pop("horizons", None)
        d.pop("futures_t", None)
        if f:
            d["gate_futures"], d["gate_horizons"] = f, hz
        k = int(d["id"])
        h = predictor.histories.by_id.get(k)
        if h is not None:
            walking = math.hypot(*h.velocity()) >= pp.WALK_MPS
            stood = 0.0 if (walking or h.walked_until is None) else max(0.0, t - h.walked_until)
            d["stood_s"] = stood
            d["walk_mps"] = math.hypot(*h.last_walk) if h.last_walk is not None else 0.0
            d["tracked_s"] = max(0.0, t - predictor.histories.first.get(k, t))
        out.append(d)
    return out


def _people(tracks: Sequence[Dict]) -> List[Dict]:
    return [tr for tr in tracks if tr.get("person") or tr.get("moving")]


def future_paths(tracks: Sequence[Dict]):
    """Per person with gate futures: [(path as manoeuvre_planner.people_of, renormalised chance)], most likely first."""
    out = []
    for who, tr in enumerate(tracks):
        f = tr.get("gate_futures")
        if not f:
            continue
        kept = sorted(((p, pts) for p, pts in f if p >= mp.P_MIN), key=lambda e: -e[0])
        total = sum(p for p, _pts in kept)
        if not kept or total <= 0.0:
            continue
        reach = mp.CONTACT_M + max(0.0, float(tr.get("r", 0.15)) - 0.15)
        paths = []
        for p, pts in kept:
            xs, ys = mp._future_path(tr["x"], tr["y"], tr["gate_horizons"], pts)
            paths.append(((xs, ys, reach, p / total, who), p / total))
        out.append(paths)
    return out


def candidate_extra(c, robot, v_now: float, per_person) -> List[float]:
    """The three per-candidate inputs (gap_net_likely, gap_net_min, p_net_contact)."""
    if not per_person:
        return [ph.GAP_CLIP[1], ph.GAP_CLIP[1], 0.0]
    drive = mp.execute(robot, c.dense, v_now)
    p = c.profile
    share = p.v / mp.V_NOMINAL if p.s_stop == math.inf else (1.0 if p.s_stop > 0.0 else 0.0)
    flat = [path for paths in per_person for path, _q in paths]
    gaps, _moving, _s = mp.rollout_each(drive, flat, share, p.s_stop)
    likely, low, chance, i = math.inf, math.inf, 0.0, 0
    for paths in per_person:
        for j, (_path, q) in enumerate(paths):
            g = gaps[i]
            i += 1
            if j == 0:
                likely = min(likely, g)
            low = min(low, g)
            if g < 0.0:
                chance += q
    return [ph._clip(likely), ph._clip(low), chance]


def history(tracks: Sequence[Dict], robot_xy) -> List[float]:
    """The history numbers of the NEAREST people (as manoeuvre_policy.context orders them)."""
    people = sorted(_people(tracks), key=lambda tr: math.hypot(tr["x"] - robot_xy[0], tr["y"] - robot_xy[1]))
    out = []
    for k in range(NEAREST):
        if k < len(people):
            tr = people[k]
            out += [min(STOOD_CAP_S, float(tr.get("stood_s", 0.0))) / STOOD_CAP_S, float(tr.get("walk_mps", 0.0)),
                    min(TRACKED_CAP_S, float(tr.get("tracked_s", 0.0))) / TRACKED_CAP_S]
        else:
            out += [0.0, 0.0, 0.0]
    return out


def extra_inputs(cands, robot, tracks, v_now: float, idx) -> np.ndarray:
    """(len(idx), EXTRA): the inputs ADR-054 adds, for the candidates `idx`."""
    per_person = future_paths(tracks)
    hist = history(tracks, robot[:2])
    return np.array([candidate_extra(cands[i], robot, v_now, per_person) + hist for i in idx], dtype=np.float64)
