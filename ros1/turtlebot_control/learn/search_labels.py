"""Labels for the manoeuvre choice by search (ADR-049). Linux only (it copies the process with os.fork): run in WSL.

For each run of the current policy (the manoeuvre planner when no --policy): a first pass finds the problems (contacts,
first approaches closer than NEAR_M) and chooses the decisions to search (`to_search`). A second pass drives the
same run again (the harness is deterministic); at each chosen decision every candidate is tried in a copy of the
process: taken, held HOLD_S, then the current policy, for HORIZON_S. Its outcome is the reward of ADR-048 without the
change-of-manoeuvre term (`Outcome`). The parent goes on with the policy's own choice.

    python3 ros1/turtlebot_control/learn/search_labels.py --out <folder> --round 1 [--policy p.json] [--runs 800]
        [--jobs 4] [--seed 1]

Writes <folder>/labels_round<r>.npz: per searched decision its situation, candidates, hand costs, the policy's choice
and the outcome of every candidate (train_from_search.py reads it).
"""
import argparse
import json
import math
import multiprocessing
import os
import random
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROS1 = os.path.abspath(os.path.join(HERE, "..", ".."))
PATHS = [os.path.join(ROS1, "turtlebot_control", "test"), os.path.join(ROS1, "turtlebot_control", "scripts"),
         os.path.join(ROS1, "warehouse_eval", "src"), os.path.join(ROS1, "warehouse_mission", "src")]
for _p in PATHS:
    if _p not in sys.path:
        sys.path.insert(0, _p)

import escape_moves as em  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402
import worker_futures as wf  # noqa: E402
from lane_shift import project, resample  # noqa: E402

# the reward of ADR-048 (decision 4), without the change-of-manoeuvre term
V_NOMINAL = 0.26
CONTACT_R = -50.0
CLOSE_R, CLOSE_M = -5.0, 0.4
SPIN_R, ABORT_R = -0.5, -50.0
ROBOT_R = 0.257
# the search (ADR-049, decisions 2 and 3)
HOLD_S, HORIZON_S = 2.0, 8.0
BEFORE_S, AFTER_S, EVERY_S, NEAR_M = 5.0, 0.1, 0.6, 0.1
OTHERS, MAX_PER_RUN = 2, 12
TRAIN_MAPS = (1000, 2000)
# ADR-056 B: escape moves by direct commands, tried besides the candidates (an upper bound, not a robot ability)
PRIMS = ("exit_left", "exit_right", "reverse")
PRIM_S = 4.5                 # each held up to this long, then the planner (ADR-056 amendment: 3 s only turned)
EXIT_DEG = em.EXIT_DEG       # exit heading: the threatening person's walking direction turned by this much
TURN_RAD_S, TURN_K, DRIVE_TOL = em.TURN_RAD_S, em.TURN_K, em.DRIVE_TOL
assert PRIM_S == em.MOVE_S and V_NOMINAL == em.V_FULL   # the moves live in escape_moves (ADR-058)


def threat_of(tracks, robot, v_now, horizon=8.0, dt=0.2):
    """The unit direction u of the person whose constant-velocity path comes closest to the robot driving straight on:
    their walking direction, or for a standing person the direction from them to the robot. None without people."""
    x, y, yaw = robot[0], robot[1], robot[2]
    rvx, rvy = v_now * math.cos(yaw), v_now * math.sin(yaw)
    best = None
    for tr in tracks:
        if not (tr.get("person") or tr.get("moving")):
            continue
        vx, vy = (tr.get("vx", 0.0), tr.get("vy", 0.0)) if tr.get("moving") else (0.0, 0.0)
        d = min(math.hypot(tr["x"] + vx * k * dt - x - rvx * k * dt, tr["y"] + vy * k * dt - y - rvy * k * dt)
                for k in range(int(horizon / dt) + 1))
        if best is None or d < best[0]:
            best = (d, tr, vx, vy)
    if best is None:
        return None
    _d, tr, vx, vy = best
    s = math.hypot(vx, vy)
    if s > 0.2:
        return vx / s, vy / s
    dx, dy = x - tr["x"], y - tr["y"]
    n = math.hypot(dx, dy)
    return (dx / n, dy / n) if n > 1e-6 else (-math.cos(yaw), -math.sin(yaw))


def prim_spec(kind, u, robot, t0):
    """What an escape move needs while it runs (the code moved to escape_moves.move_spec for ADR-058, unchanged)."""
    return em.move_spec(kind, u, robot, t0)


def prim_command(spec, t, pose, free):
    """(v, w) of an escape move at time t, or None once it is over (escape_moves.move_command, unchanged). ADR-056 B
    drives it without the safety pass: an upper bound, not a robot ability."""
    return em.move_command(spec, t, pose, free, PRIM_S)


def gap_to(robot, workers):
    return min((math.hypot(wx - robot.x, wy - robot.y) - ROBOT_R - r for wx, wy, r in workers), default=math.inf)


class Outcome:
    """The reward summed over control steps from the first call on."""

    def __init__(self, route):
        self.route, self.s, self.t, self.c, self.total = route, None, None, 0, 0.0

    def step(self, t, robot, workers, contacts):
        s = project(self.route, (robot.x, robot.y))[0]
        if self.s is not None:
            dt = t - self.t
            gap = gap_to(robot, workers)
            self.total += -(dt - (s - self.s) / V_NOMINAL) + CLOSE_R * max(0.0, CLOSE_M - max(0.0, gap)) / CLOSE_M * dt
            if abs(robot.cmd[0]) < 0.02 and abs(robot.cmd[1]) > 0.3:
                self.total += SPIN_R * dt
            self.total += CONTACT_R * (contacts - self.c)
        self.s, self.t, self.c = s, t, contacts


def to_search(times, problems, rng, others=OTHERS, max_per_run=MAX_PER_RUN, before=BEFORE_S, after=AFTER_S):
    """Indices of the decisions to search: those `before` to `after` seconds before a problem (ADR-049: 5 to 0.1;
    ADR-052: 6 to 2), at least EVERY_S apart, and `others` more at random among the rest; at most `max_per_run`."""
    near, last = [], -math.inf
    for n, t in enumerate(times):
        if any(tp - before <= t <= tp - after for tp in problems) and t - last >= EVERY_S - 1e-6:
            near.append(n)
            last = t
    rest = [n for n, t in enumerate(times) if not any(tp - before <= t <= tp for tp in problems)]
    picked = rng.sample(rest, min(others, len(rest)))
    if len(near) + len(picked) > max_per_run:
        near = sorted(rng.sample(near, max(0, max_per_run - len(picked))))
    return sorted(near + picked)


class Brancher(mpol.Chooser):
    """The current policy (greedy); at the decisions `at`, every candidate is tried in a copy of the process: in the
    run's own future, and with `futures` > 0 also in that many futures re-drawn by `worker_futures.redraw` (ADR-050),
    the same draws for every candidate. With `speeds` (shares of full speed, ADR-051), each is also tried as a speed
    cap on the policy's own path, held HOLD_S; their outcomes go to `speed_labels`. In a copy, `child` is (action,
    time of the fork, pipe, Outcome, speed cap or None)."""

    def __init__(self, policy, at, route, futures=0, site_route=None, free_line=None, seed=0, speeds=(), prims=False):
        super().__init__(policy, record=True)
        self.at, self.route = set(at), route
        self.speeds = tuple(speeds)
        self.prims = bool(prims)        # ADR-056 B: also try the escape moves of PRIMS
        self.prim_labels = {}           # decision index -> outcome of each escape move
        self.prim = None                # in a copy trying an escape move: prim_spec
        self.speed_labels = {}  # decision index -> outcome of each speed cap (the run's own future)
        self.futures, self.site_route, self.free_line, self.seed = futures, site_route or route, free_line, seed
        self.child = None
        self.labels = {}       # decision index -> outcome of every candidate (rows) in each future (columns)
        self.gaps = []         # (t, gap) per control step, in the parent
        self.workers = None    # (sims, delays, first_seen, clock) of the harness, when it binds them

    def bind(self, sims, delays, first_seen, clock):
        self.workers = (sims, delays, first_seen, clock)

    def _redraw(self, n, k, robot):
        sims, delays, first_seen, clock = self.workers
        rng = random.Random(self.seed * 1000003 + n * 101 + k)     # the same draw for every candidate
        wf.redraw(sims, delays, clock(), first_seen, rng, self.site_route, self.free_line, robot_xy=(robot[0], robot[1]))

    def cap(self, t):
        """In a copy trying a speed cap: the cap while it is held (the harness's chooser.cap)."""
        if self.child is not None and self.child[4] is not None and t < self.child[1] + HOLD_S:
            return self.child[4] * V_NOMINAL
        return None

    def override(self, t, pose, free):
        """In a copy trying an escape move: its command while it runs (the harness's chooser.override)."""
        return prim_command(self.prim, t, pose, free) if self.child is not None else None

    def _fork(self, action, cap, redraw_k, n, robot, prim=None):
        """Try one action in a copy: the copy returns True (it goes on driving), the parent the outcome."""
        r, w = os.pipe()
        pid = os.fork()
        if pid == 0:
            os.close(r)
            if redraw_k > 0:
                self._redraw(n, redraw_k, robot)
            self.child = (action, self.t, w, Outcome(self.route), cap)
            self.prim = prim
            return True, None
        os.close(w)
        with os.fdopen(r) as f:
            txt = f.read()
        os.waitpid(pid, 0)
        return False, (float(txt) if txt else np.nan)

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now):
        n = len(self.log)
        a = super().__call__(planner, cands, robot, pts, tracks, free, v_now)
        if self.child is not None:
            if self.child[4] is not None or self.prim is not None:
                return a                                         # a speed cap or an escape move: the policy's own path
            return 0 if self.t < self.child[1] + HOLD_S else a     # the candidate taken stays committed
        if n in self.at:
            q = np.full((len(cands), 1 + self.futures), np.nan)
            for i in range(len(cands)):
                for k in range(1 + self.futures):
                    child, out = self._fork(i, None, k, n, robot)
                    if child:
                        return i
                    q[i, k] = out
            self.labels[n] = q
            qs = np.full(len(self.speeds), np.nan)
            for j, share in enumerate(self.speeds):
                child, out = self._fork(-1 - j, share, 0, n, robot)
                if child:
                    return a
                qs[j] = out
            self.speed_labels[n] = qs
            if self.prims:
                u = threat_of(tracks, robot, v_now)
                qp = np.full(len(PRIMS), np.nan)
                for j, kind in enumerate(PRIMS):
                    child, out = self._fork(-100 - j, None, 0, n, robot, prim_spec(kind, u, robot, self.t))
                    if child:
                        return a
                    qp[j] = out
                self.prim_labels[n] = qp
        return a

    def watch(self, t, robot, workers, contacts):
        if self.child is None:
            self.gaps.append((t, gap_to(robot, workers)))
            return
        self.child[3].step(t, robot, workers, contacts)
        if t >= self.child[1] + HORIZON_S:
            self.finish()

    def finish(self, extra=0.0):
        """In a copy: report the outcome and end the process."""
        os.write(self.child[2], repr(self.child[3].total + extra).encode())
        os._exit(0)


def contact_times(keep):
    return sorted(tc for (tc, _w), _v in keep["contacts"])


def time_to_contact(t, contacts):
    """Seconds from a decision at t to the next contact of the run (the lead of ADR-053), inf when none follows."""
    return min((tc - t for tc in contacts if tc >= t), default=math.inf)


def map_seeds(rng, n, exclude=()):
    """n training map seeds (TRAIN_MAPS), none in `exclude` (ADR-054: 1900 to 1909 stay unseen for the closed loop)."""
    out = []
    while len(out) < n:
        m = rng.randrange(*TRAIN_MAPS)
        if m not in exclude:
            out.append(m)
    return out


def problems_of(keep, gaps, contacts_only=False):
    """Contact times and the times of each first approach closer than NEAR_M (only the contacts with
    `contacts_only`, ADR-054)."""
    out = contact_times(keep)
    if contacts_only:
        return out
    was = False
    for t, g in gaps:
        if g < NEAR_M and not was:
            out.append(t)
        was = g < NEAR_M
    return sorted(out)


def drive(job):
    """job: (map, situation, class, policy file or None, rng seed[, options]) -> the labelled decisions of one run, or
    None. options: {"futures": K, "others": n, "max_per_run": n, "speeds": (..), "before": s, "after": s} (ADR-050
    to ADR-052; ADR-049's values when left out)."""
    import benchmark_v2 as bv
    import scenario_harness as sh
    from warehouse_eval import scenario_geometry as geo
    m, k, mode, policy, rng_seed = job[:5]
    opts = job[5] if len(job) > 5 else {}
    try:
        site = bv.make_site(m)
    except RuntimeError:
        return None
    seed = m * 1000 + k
    ws = bv.situation(site, seed, mode)
    limit = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    route = resample(site.route)
    pol = mpol.Policy.load(policy) if policy else None
    first, keep = Brancher(pol, (), route), {}
    res = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre', chooser=first,
                 keep=keep)
    out = {"job": job, "contacts": res["contacts"], "ok": res["ok"], "n_decisions": len(first.log),
           "hit_kinds": list(res.get("hit_kinds", []))}
    times = [e[0] for e in first.log]
    at = to_search(times, problems_of(keep, first.gaps, opts.get("contacts_only", False)), random.Random(rng_seed),
                   opts.get("others", OTHERS),
                   opts.get("max_per_run", MAX_PER_RUN), opts.get("before", BEFORE_S), opts.get("after", AFTER_S))
    if not at:
        out["decisions"] = []
        return out
    again = Brancher(pol, at, route, opts.get("futures", 0), site.route, lambda a, b: sh._free_line(a, b, site=site),
                     rng_seed, opts.get("speeds", ()), opts.get("prims", False))
    try:
        res2 = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre',
                      chooser=again)
    except BaseException:
        if again.child is not None:
            os._exit(1)
        raise
    if again.child is not None:                  # a copy whose run ended before the horizon
        again.finish(ABORT_R if res2.get("why") == "recovery" else 0.0)
    out["same"] = [e[0] for e in again.log] == times     # the second pass followed the first
    contacts = contact_times(keep)
    out["decisions"] = [{"t": again.log[n][0], "ttc": time_to_contact(again.log[n][0], contacts),
                         "ctx": again.log[n][1], "cands": again.log[n][2],
                         "costs": again.log[n][3], "a": again.log[n][4], "q": again.labels[n][:, 0],
                         "qk": again.labels[n][:, 1:], "qs": again.speed_labels.get(n),
                         "qp": again.prim_labels.get(n)}
                        for n in sorted(again.labels)]
    return out


def save(path, runs, round_):
    decs = [(h, d) for h, r in enumerate(runs) for d in r["decisions"]]
    if not decs:
        return 0
    k = np.array([len(d["q"]) for _h, d in decs])
    extra = {}
    if decs[0][1].get("qk") is not None and decs[0][1]["qk"].shape[1] > 0:   # outcomes in re-drawn futures (ADR-050)
        extra["qk"] = np.concatenate([d["qk"] for _h, d in decs]).astype(np.float32)
    if decs[0][1].get("qs") is not None and len(decs[0][1]["qs"]) > 0:   # outcomes of the speed caps (ADR-051)
        extra["qs"] = np.array([d["qs"] for _h, d in decs], np.float32)
    if decs[0][1].get("qp") is not None:                                   # outcomes of the escape moves (ADR-056 B)
        extra["qp"] = np.array([d["qp"] for _h, d in decs], np.float32)
        extra["run_contacts"] = np.array([r["contacts"] for r in runs])
        extra["run_kinds"] = np.array([";".join(r.get("hit_kinds", [])) for r in runs])
        extra["prims"] = np.array(PRIMS)
    np.savez_compressed(
        path + ".tmp.npz", **extra, ctx=np.array([d["ctx"] for _h, d in decs], np.float32),
        cands=np.concatenate([d["cands"] for _h, d in decs]).astype(np.float32),
        costs=np.concatenate([d["costs"] for _h, d in decs]).astype(np.float32),
        q=np.concatenate([d["q"] for _h, d in decs]).astype(np.float32),
        start=np.concatenate([[0], np.cumsum(k)]), a=np.array([d["a"] for _h, d in decs]),
        run=np.array([h for h, _d in decs]), t=np.array([d["t"] for _h, d in decs], np.float32),
        jobs=np.array([list(r["job"][:3]) for r in runs], dtype=object).astype(str), round=round_)
    os.replace(path + ".tmp.npz", path)
    # the lead per decision, where train_dense_gate.py looks for it (ADR-054; inf when no contact follows)
    np.save(os.path.splitext(path)[0] + "_ttp.npy", np.array([d.get("ttc", math.inf) for _h, d in decs], np.float64))
    return len(decs)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--round", type=int, required=True)
    p.add_argument("--policy", default=None)
    p.add_argument("--runs", type=int, default=800)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--stop-at", type=float, default=None,
                   help="Unix time: no more runs after it; what is done is saved (an overnight budget)")
    p.add_argument("--futures", type=int, default=0,
                   help="also drive every candidate in this many re-drawn futures (ADR-050); saved as qk")
    p.add_argument("--others", type=int, default=OTHERS, help="decisions searched at random per run")
    p.add_argument("--max-per-run", type=int, default=MAX_PER_RUN)
    p.add_argument("--speeds", default="", help="speed caps to try as well, shares of full speed (ADR-051), e.g. 0.5,0")
    p.add_argument("--before", type=float, default=BEFORE_S,
                   help="search the decisions from this many seconds before a problem (ADR-052: 6)")
    p.add_argument("--after", type=float, default=AFTER_S,
                   help="... up to this many seconds before it (ADR-052: 2)")
    p.add_argument("--contacts-only", action="store_true",
                   help="search before contacts only, not before near approaches (ADR-054)")
    p.add_argument("--exclude-maps", default="",
                   help="map seeds never driven, as first:last inclusive (ADR-054: 1900:1909)")
    p.add_argument("--prims", action="store_true", help="also try the escape moves of PRIMS (ADR-056 B); saved as qp")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = random.Random(args.seed * 1000 + args.round)
    opts = {"futures": args.futures, "others": args.others, "max_per_run": args.max_per_run,
            "speeds": tuple(float(x) for x in args.speeds.split(",") if x.strip()), "before": args.before,
            "after": args.after, "contacts_only": args.contacts_only, "prims": args.prims}
    exclude = ()
    if args.exclude_maps:
        lo, hi = (int(x) for x in args.exclude_maps.split(":"))
        exclude = range(lo, hi + 1)
    if exclude:
        maps = map_seeds(rng, args.runs, exclude)
        jobs = [(maps[j], rng.randrange(1000), ("blind", "mixed")[j % 2], args.policy, rng.randrange(1 << 30), opts)
                for j in range(args.runs)]
    else:                                    # unchanged draws, so earlier label rounds can be driven again
        jobs = [(rng.randrange(*TRAIN_MAPS), rng.randrange(1000), ("blind", "mixed")[j % 2], args.policy,
                 rng.randrange(1 << 30), opts) for j in range(args.runs)]
    path = os.path.join(args.out, "labels_round%d.npz" % args.round)
    t0, runs = time.time(), []
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        for r in pool.imap_unordered(drive, jobs):
            if r is not None:
                runs.append(r)
                if len(runs) % 50 == 0:
                    n = save(path, runs, args.round)
                    print("%d runs, %d decisions searched (%.0f s)" % (len(runs), n, time.time() - t0), flush=True)
            if args.stop_at is not None and time.time() >= args.stop_at:
                print("stopped at the time limit after %d runs" % len(runs), flush=True)
                pool.terminate()
                break
    n = save(path, runs, args.round)
    # what the labels say: where the policy's own choice is not among the best
    regret, worse, saved = [], 0, 0
    for r in runs:
        for d in r["decisions"]:
            q = d["q"]
            if not np.isfinite(q).any():
                continue
            best = np.nanmax(q)
            regret.append(best - q[d["a"]])
            worse += q[d["a"]] < best - 2.0
            saved += q[d["a"]] <= CONTACT_R / 2 < best
    summary = {"round": args.round, "policy": args.policy, "runs": len(runs),
               "contact_runs": sum(1 for r in runs if r["contacts"]), "decisions": n,
               "not_followed_identically": sum(1 for r in runs if r["decisions"] and not r.get("same", True)),
               "regret_mean": float(np.mean(regret)) if regret else 0.0, "choice_not_good": int(worse),
               "contact_avoidable_by_another": int(saved), "seconds": round(time.time() - t0)}
    with open(os.path.join(args.out, "labels_round%d.json" % args.round), "w") as f:
        json.dump(summary, f, indent=1)
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
