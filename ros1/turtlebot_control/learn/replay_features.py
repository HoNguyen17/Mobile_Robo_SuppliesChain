"""New inputs for the manoeuvre choice, computed by replaying labelled runs. Linux or WSL (the harness), numpy.

The labels of `search_labels.py` keep the situation as the ADR-048 features only. The harness is deterministic, so a
labelled run driven again with the same policy reaches the same decisions; there each candidate gets `extra`
inputs: the smallest gap of its rollout (its own speed profile, the planner's model) under other behaviours of the
people the robot sees, not only constant velocity, and where the robot is against the closest walking person.

    python3 ros1/turtlebot_control/learn/replay_features.py <labels_roundN.npz> [--jobs 6]

Writes <labels>_extra.npz: `extra` (one row per candidate row of the labels), `found` (per decision: replayed and its
costs equal the stored ones).
"""
import argparse
import json
import math
import multiprocessing
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import search_labels as sl  # noqa: E402  (sets the paths of the harness)
import manoeuvre_policy as mpol  # noqa: E402
from people_hypotheses import NAMES, extra, hypotheses  # noqa: E402,F401

class Done(Exception):
    pass


class Replayer(mpol.Chooser):
    """The policy of the labelled run; at the decisions near the target times, the new inputs of every candidate."""

    def __init__(self, policy, targets):
        super().__init__(policy)
        self.targets = sorted(targets, key=lambda x: x[1])   # (label index, time)
        self.out = {}

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now):
        a = super().__call__(planner, cands, robot, pts, tracks, free, v_now)
        for idx, tt in self.targets:
            if idx not in self.out and abs(self.t - tt) < 0.01:
                cs = cands[:mpol.MAX_CANDS]
                hyp, moving = hypotheses(tracks, pts, robot[:2])
                self.out[idx] = (np.array([extra(c, robot, v_now, hyp, moving) for c in cs], np.float32),
                                 np.array([c.cost for c in cs], np.float64))
        if len(self.out) == len(self.targets):
            raise Done()
        return a


def replay(job):
    m, k, mode, policy, targets = job
    import benchmark_v2 as bv
    import scenario_harness as sh
    from warehouse_eval import scenario_geometry as geo
    site = bv.make_site(m)
    seed = m * 1000 + k
    ws = bv.situation(site, seed, mode)
    limit = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    ch = Replayer(mpol.Policy.load(policy) if policy else None, targets)
    try:
        sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre', chooser=ch)
    except Done:
        pass
    return ch.out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("labels")
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--runs", type=int, default=None, help="only the first runs (a check)")
    args = p.parse_args()
    d = dict(np.load(args.labels, allow_pickle=True))
    with open(os.path.splitext(args.labels)[0] + ".json") as f:
        policy = json.load(f).get("policy")
    st = d["start"]
    by_run = {}
    for i in range(len(d["a"])):
        by_run.setdefault(int(d["run"][i]), []).append((i, float(d["t"][i])))
    jobs = []
    for h, targets in sorted(by_run.items()):
        m, k, mode = d["jobs"][h]
        jobs.append((int(m), int(k), str(mode), policy, targets))
    jobs = jobs[:args.runs]
    extra_rows = np.full((len(d["q"]), len(NAMES)), np.nan, np.float32)
    found = np.zeros(len(d["a"]), bool)
    t0 = time.time()
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        for n, out in enumerate(pool.imap_unordered(replay, jobs)):
            for i, (feats, costs) in out.items():
                sl_ = slice(st[i], st[i + 1])
                if len(costs) == st[i + 1] - st[i] and np.allclose(costs, d["costs"][sl_], rtol=1e-4, atol=1e-3):
                    extra_rows[sl_] = feats
                    found[i] = True
            if (n + 1) % 100 == 0:
                print("%d of %d runs, %d decisions found (%.0f s)" % (n + 1, len(jobs), found.sum(), time.time() - t0),
                      flush=True)
    path = os.path.splitext(args.labels)[0] + ("_extra.npz" if args.runs is None else "_extra_check.npz")
    np.savez_compressed(path, extra=extra_rows, found=found, names=np.array(NAMES))
    print("%s: %d of %d decisions found and matching (%.0f s)" % (path, found.sum(), len(found), time.time() - t0))


if __name__ == "__main__":
    main()
