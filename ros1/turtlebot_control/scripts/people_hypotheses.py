"""What the manoeuvre planner's rollout says about a candidate if the people do something else (ADR-051). Pure
Python, no ROS: the robot (manoeuvre_policy.GatedChooser) and the training tools (learn/replay_features.py) compute
these inputs the same way.

The planner rolls each candidate out against every walking person at constant velocity. `extra` adds the smallest gap
under other behaviours of the people the robot sees: a walking person stops, walks at half or 1.5 x speed, turns 30
deg either way; a standing person walks off to either side of the route; the worst of all these; and, for the walking
person closest at constant velocity, whether the robot is ahead of them in their walking direction, and when.
"""
import math

import manoeuvre_planner as mp
from lane_shift import project, _tangent, STEP_M

NAMES = ("gap_cv", "gap_stop", "gap_slow", "gap_fast", "gap_left", "gap_right", "gap_go", "gap_worst",
         "ahead_of_person", "t_closest", "people")
TURN = math.radians(30.0)
GO_MPS = 0.6
GAP_CLIP = (-0.5, 2.0)


def _clip(g):
    return min(GAP_CLIP[1], max(GAP_CLIP[0], g))


def _reach(tr):
    return mp.CONTACT_M + max(0.0, float(tr.get("r", 0.15)) - 0.15)


def _cv(tr, vx, vy, who):
    xs, ys = mp._cv_path(tr["x"], tr["y"], vx, vy)
    return xs, ys, _reach(tr), 1.0, who


def hypotheses(tracks, pts, robot_xy):
    """People paths (as manoeuvre_planner.people_of) under each behaviour: name -> list of paths."""
    moving = [tr for tr in tracks if tr.get("moving")]
    standing = [tr for tr in tracks if tr.get("person") and not tr.get("moving")
                and math.hypot(tr["x"] - robot_xy[0], tr["y"] - robot_xy[1]) <= mp.REACH_M]
    c, s = math.cos(TURN), math.sin(TURN)
    h = {"cv": [_cv(tr, tr["vx"], tr["vy"], i) for i, tr in enumerate(moving)],
         "stop": [_cv(tr, 0.0, 0.0, i) for i, tr in enumerate(moving)],
         "slow": [_cv(tr, 0.5 * tr["vx"], 0.5 * tr["vy"], i) for i, tr in enumerate(moving)],
         "fast": [_cv(tr, 1.5 * tr["vx"], 1.5 * tr["vy"], i) for i, tr in enumerate(moving)],
         "left": [_cv(tr, c * tr["vx"] - s * tr["vy"], s * tr["vx"] + c * tr["vy"], i) for i, tr in enumerate(moving)],
         "right": [_cv(tr, c * tr["vx"] + s * tr["vy"], -s * tr["vx"] + c * tr["vy"], i) for i, tr in enumerate(moving)]}
    go_a, go_b = [], []
    for i, tr in enumerate(standing):
        s_p = project(pts, (tr["x"], tr["y"]))[0]
        tx, ty = _tangent(pts, max(0, min(len(pts) - 1, int(round(s_p / STEP_M)))))
        go_a.append(_cv(tr, -ty * GO_MPS, tx * GO_MPS, 100 + i))
        go_b.append(_cv(tr, ty * GO_MPS, -tx * GO_MPS, 100 + i))
    h["go_a"], h["go_b"] = go_a, go_b
    return h, moving


def closest(drive, person, share, s_stop):
    """As manoeuvre_planner.rollout_each for one person: (gap, step of it, robot x, y then)."""
    xs, ys, ss, pv = drive.xs, drive.ys, drive.ss, drive.pivot
    last = len(xs) - 1
    best, f = (math.inf, 0, xs[0], ys[0]), 0.0
    for i in range(mp.STEPS + 1):
        k = int(f)
        px, py = xs[k], ys[k]
        left = s_stop - ss[k]
        if left <= mp.STOP_TOL_M:
            rate = 0.0
        else:
            rate = min(share, mp.WAIT_K * left / mp.V_NOMINAL)
            if pv[k] and rate > 0.0:
                rate = 1.0
        g = math.hypot(person[0][i] - px, person[1][i] - py) - person[2]
        if g < best[0]:
            best = (g, i, px, py)
        f = min(float(last), f + rate)
    return best


def extra(c, robot, v_now, hyp, moving):
    """The new inputs of one candidate (NAMES)."""
    drive = mp.execute(robot, c.dense, v_now)
    p = c.profile
    share = p.v / mp.V_NOMINAL if p.s_stop == math.inf else (1.0 if p.s_stop > 0.0 else 0.0)
    gaps = {}
    for name, people in hyp.items():
        g, _m, _s = mp.rollout_each(drive, people, share, p.s_stop)
        gaps[name] = min(g) if g else math.inf
    go = min(gaps["go_a"], gaps["go_b"])
    worst = min(gaps["cv"], gaps["stop"], gaps["slow"], gaps["fast"], gaps["left"], gaps["right"], go)
    ahead, t_close = 0.0, 1.0
    if hyp["cv"]:
        res = [(closest(drive, person, share, p.s_stop), person, tr) for person, tr in zip(hyp["cv"], moving)]
        (g, i, rx, ry), person, tr = min(res, key=lambda r: r[0][0])
        dx, dy = rx - person[0][i], ry - person[1][i]
        v = math.hypot(tr["vx"], tr["vy"])
        dd = math.hypot(dx, dy)
        if v > 1e-6 and dd > 1e-6:
            ahead = (dx * tr["vx"] + dy * tr["vy"]) / (v * dd)
        t_close = i * mp.DT_S / mp.HORIZON_S
    return [_clip(gaps["cv"]), _clip(gaps["stop"]), _clip(gaps["slow"]), _clip(gaps["fast"]), _clip(gaps["left"]),
            _clip(gaps["right"]), _clip(go), _clip(worst), ahead, t_close, len(moving) / 5.0]
