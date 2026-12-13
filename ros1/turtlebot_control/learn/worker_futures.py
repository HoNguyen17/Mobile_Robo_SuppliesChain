"""Futures of the workers that the robot cannot tell apart (ADR-050). Pure Python, no ROS.

A worker of the benchmark is a scripted walk (`scenario_harness.random_workers`), and part of the script is hidden from
the robot: how long a stopped worker waits and which way it leaves, the speed and start of a worker it has not seen,
and whether a worker reacts to it at all. At a searched decision, `redraw` draws that hidden remainder again in a copy
of the run, from the generator's own ranges, and keeps every worker's past and present position exactly. Averaging a
candidate's outcome over such futures scores it by what the robot could know, not by the one future that happened.

`rebase` is the tool for that: the same walk, restarted at a moment, so its future can be changed without moving the
worker now.
"""
import copy
import math
import os
import sys

_SRC = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "warehouse_eval", "src"))
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

from warehouse_eval import scenario_geometry as geo  # noqa: E402
from warehouse_eval import worker_model as wsim  # noqa: E402

# the ranges of scenario_harness.random_workers
WAIT_S = (3.0, 15.0)
SPEED_MPS = (0.3, 1.0)
ONCOMING_MAX_MPS = 0.8
END_M = (2.0, 3.5)
START_S = 4.0
# a worker reacts with this probability: half the training runs are mixed, and 70 % of their workers react
REACTS = 0.5 * 0.7
# a worker with the robot this close ahead in its way has shown whether it reacts (the reactive ones keep a gap of
# 0.25 to 0.6 m and react within 1 s): it keeps what it has
REVEALED_M = 1.0
TRIES = 20


def rebase(worker, tau):
    """The walk of a worker (mode 'once') seen from tau seconds after its start: position_at(rebase(w, tau), s) is
    position_at(w, tau + s) for every s >= 0. A copy; the worker itself is not changed."""
    assert worker.get("mode", "once") == "once", "only walks done once"
    w = copy.deepcopy(worker)
    wps = w["waypoints"]
    speed = float(w["speed_mps"])
    t = max(0.0, float(tau))
    for i, wp in enumerate(wps):
        if i == len(wps) - 1:
            w["waypoints"] = [dict(wp, dwell_s=0.0)]
            return w
        dwell = wp["dwell_s"]
        if dwell < 0.0:                       # waits there for ever
            w["waypoints"] = [dict(wp)] + wps[i + 1:]
            return w
        if t < dwell:
            w["waypoints"] = [dict(wp, dwell_s=dwell - t)] + wps[i + 1:]
            return w
        t -= dwell
        nxt = wps[i + 1]
        leg = math.hypot(nxt["x"] - wp["x"], nxt["y"] - wp["y"]) / speed
        if t < leg:
            k = t / leg if leg > 0.0 else 1.0
            here = {"x": wp["x"] + (nxt["x"] - wp["x"]) * k, "y": wp["y"] + (nxt["y"] - wp["y"]) * k, "dwell_s": 0.0}
            w["waypoints"] = [here] + wps[i + 1:]
            return w
        t -= leg
    return w


def _walk_time(sim, wt, delay):
    """How far along its walk the worker is now (s), or below zero before it starts."""
    if sim.reaction is not None and sim._last_t is not None:
        return sim.clock
    return wt - delay


def _untouched(sim, wt, delay):
    """True while the robot has not changed this worker's walk: so far it walked as a scripted worker would."""
    if sim.reaction is None or sim._last_t is None:
        return True
    return abs(sim.side) < 1e-9 and abs(sim.clock - (wt - delay)) < 1e-3


def _revealed(worker, tau, robot_xy):
    """True when the robot stands in this worker's way, close ahead: whether it reacts is no longer hidden."""
    if robot_xy is None or tau < 0.0:
        return False
    from warehouse_eval.scenario_spec import position_at
    a, b = position_at(worker, tau), position_at(worker, tau + 0.2)
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    if d < 1e-6:
        return False
    hx, hy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
    ahead = (robot_xy[0] - a[0]) * hx + (robot_xy[1] - a[1]) * hy
    across = -(robot_xy[0] - a[0]) * hy + (robot_xy[1] - a[1]) * hx
    return 0.0 < ahead < REVEALED_M and abs(across) < wsim.CORRIDOR_HALF_M


def _new_stop(worker, tau, rng, route, free_line):
    """A stopping worker who has not left the stop: the total wait and the side it leaves to, drawn again."""
    wps = worker["waypoints"]
    if worker.get("kind") != "stop" or len(wps) != 3:
        return
    speed = float(worker["speed_mps"])
    arrive = wps[0]["dwell_s"] + math.hypot(wps[1]["x"] - wps[0]["x"], wps[1]["y"] - wps[0]["y"]) / speed
    wait = wps[1]["dwell_s"]
    if tau >= arrive + wait:                 # already walking to its end: the side is in plain view
        return
    waited = max(0.0, tau - arrive)
    lo = max(WAIT_S[0], waited)
    if lo < WAIT_S[1]:
        wps[1]["dwell_s"] = rng.uniform(lo, WAIT_S[1])
    stop = (wps[1]["x"], wps[1]["y"])
    f = geo.project(route, stop)[0] / geo.polyline_length(route)
    for _ in range(TRIES):
        end = geo.offset_point(route, f, rng.choice((-1.0, 1.0)) * rng.uniform(*END_M))
        if free_line is None or free_line(stop, end):
            wps[2]["x"], wps[2]["y"] = end
            return


def _reset(sim, reaction):
    """A worker whose walk the robot has not changed yet, given a reaction again: it starts its reactive state anew
    (its position is the same either way)."""
    sim.reaction = reaction
    sim._last_t, sim.clock, sim.side, sim.stopped_s, sim.rounding, sim.heading = None, 0.0, 0.0, 0.0, False, None
    sim._seen.clear()


def redraw(sims, delays, wt, seen, rng, route, free_line=None, robot_xy=None, reacts=REACTS):
    """Draw the hidden remainder of every worker again, in place: `sims` (worker_model.WorkerSim) and `delays` (their
    start, s after the robot departed) as the harness keeps them, `wt` the time since the robot departed, `seen` the
    indices of the workers the robot has seen (the harness's first_seen), `route` the robot's route, `free_line(a, b)`
    whether a walk is clear of racks, `robot_xy` where the robot is. Every worker is where it was; only what follows
    changes (ADR-050, decision 1)."""
    for k, sim in enumerate(sims):
        d = delays[k]
        tau = _walk_time(sim, wt, d)
        w = copy.deepcopy(sim.worker)
        untouched = _untouched(sim, wt, d) and not _revealed(sim.worker, tau, robot_xy)
        react = (wsim.random_reaction(rng, 1.0) if rng.random() < reacts else None) if untouched else sim.reaction
        _new_stop(w, tau, rng, route, free_line)
        speed = None
        if k not in seen:
            speed = rng.uniform(SPEED_MPS[0], ONCOMING_MAX_MPS if w.get("kind") == "oncoming" else SPEED_MPS[1])
        if tau < 0.0:                         # not started: when it starts, and how fast
            if speed is not None:
                w["speed_mps"] = speed
            delays[k] = max(wt + 1e-3, d + rng.uniform(-START_S, START_S))
            sim.worker = w
        else:                                 # on its way: the same walk from here on
            w = rebase(w, tau)
            if speed is not None:
                w["speed_mps"] = speed
            sim.worker = w
            delays[k] = wt
            if not untouched:
                sim.clock = 0.0
        if untouched:
            _reset(sim, react)
