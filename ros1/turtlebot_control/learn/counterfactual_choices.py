"""Could another manoeuvre have avoided the contact? (ADR-048, after its first training run.)

The offline harness is deterministic: the same situation with the same choices gives the same run. So a run of the
manoeuvre planner that ended in a contact can be driven again, identically up to one decision, where another
candidate is taken and held for `--hold` seconds; after that the planner chooses again. If the contact is then
avoided, a different choice at that moment was enough.

For each contact run: the decisions in the last `--before` seconds before the contact, every `--every` seconds, and at
each every candidate. Prints how many contact runs some single choice could have saved, and how early it had to be.

    %USERPROFILE%\\torch-env\\Scripts\\python.exe ros1\\turtlebot_control\\learn\\counterfactual_choices.py
        [--runs 400] [--jobs 6] [--before 4] [--every 0.8] [--hold 2] [--out cf.json]
"""
import argparse
import json
import math
import multiprocessing
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import train_manoeuvre_policy as T  # noqa: E402  (paths, _init)

import manoeuvre_policy as mpol  # noqa: E402

AFTER_S = 6.0        # a forked run is driven this long past the original contact


class Fork(mpol.Chooser):
    """The planner's own choice (the cost alone), except at decision number `at`: candidate `pick`, then the
    committed manoeuvre (index 0) for `hold` seconds."""

    def __init__(self, at=-1, pick=0, hold=0.0):
        super().__init__(None, record=True)
        self.at, self.pick, self.hold, self.t_fork, self.n_cands = at, pick, hold, None, None
        self.speed = None      # pick ("speed", v): the planner's own choice, at most v m/s for `hold` seconds

    def cap(self, t):
        if self.speed is None or self.t_fork is None or t >= self.t_fork + self.hold:
            return None
        return self.speed

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now):
        n = len(self.log)
        a = super().__call__(planner, cands, robot, pts, tracks, free, v_now)
        if n == self.at:
            self.t_fork, self.n_cands = self.t, len(cands)
            if isinstance(self.pick, (tuple, list)):
                self.speed = float(self.pick[1])
                return a
            a = self.pick if self.pick < len(cands) else a
        elif self.t_fork is not None and self.speed is not None:
            return a
        elif self.t_fork is not None and self.t < self.t_fork + self.hold:
            a = 0
        e = self.log[-1]
        self.log[-1] = e[:4] + (a,) + e[5:]
        return a


def drive(job):
    """job: (map, k, mode, at, pick, hold, limit or None) -> (contact times, n candidates at the fork, the log's
    decision times and candidate counts when at < 0, min gap after the fork)."""
    import benchmark_v2 as bv
    import scenario_harness as sh
    from warehouse_eval import scenario_geometry as geo
    m, k, mode, at, pick, hold, limit = job
    try:
        site = bv.make_site(m)
    except RuntimeError:
        return None
    seed = m * 1000 + k
    ws = bv.situation(site, seed, mode)
    full = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    ch = Fork(at, pick, hold)
    keep = {}
    res = sh.run('generated', seed, None, limit_s=min(full, limit) if limit else full, workers=ws, site=site,
                 interaction='manoeuvre', chooser=ch, keep=keep)
    contacts = [tc for (tc, _w), _v in keep['contacts']]
    out = {"job": job, "contacts": contacts, "ok": res["ok"], "t": res["t"], "n_cands": ch.n_cands,
           "verdicts": res["verdicts"]}
    if at < 0:
        out["decisions"] = [(e[0], len(e[3]), e[4]) for e in ch.log]
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--runs", type=int, default=400)
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--before", type=float, default=4.0)
    p.add_argument("--every", type=float, default=0.8)
    p.add_argument("--hold", type=float, default=2.0)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--out", default=None)
    args = p.parse_args()
    rng = random.Random(args.seed)
    base = [(rng.randrange(*T.TRAIN_MAPS), rng.randrange(1000), ("blind", "blind", "mixed")[j % 3], -1, 0, 0.0, None)
            for j in range(args.runs)]
    t0 = time.time()
    with multiprocessing.get_context("spawn").Pool(args.jobs, initializer=T._init) as pool:
        runs = [r for r in pool.map(drive, base, chunksize=1) if r is not None]
        hit = [r for r in runs if r["contacts"]]
        print("%d runs, %d with a contact (%.0f s)" % (len(runs), len(hit), time.time() - t0), flush=True)
        # the same run again, unforked: it must give the same contacts
        again = pool.map(drive, [r["job"] for r in hit[:6]], chunksize=1)
        same = sum(1 for a, b in zip(again, hit[:6]) if a["contacts"] == b["contacts"])
        print("replay: %d of %d identical" % (same, min(6, len(hit))), flush=True)
        forks, owner = [], []
        for h, r in enumerate(hit):
            tc = r["contacts"][0]
            last = -math.inf
            for n, (t, nc, a_hand) in enumerate(r["decisions"]):
                if tc - args.before <= t < tc - 0.1 and t - last >= args.every - 1e-6:
                    last = t
                    m, k, mode = r["job"][:3]
                    for i in list(range(nc)) + [("speed", 0.0), ("speed", 0.13)]:
                        forks.append((m, k, mode, n, i, args.hold, tc + AFTER_S))
                        owner.append((h, n, t, i, tc, i == a_hand))
        print("%d forked runs" % len(forks), flush=True)
        done = pool.map(drive, forks, chunksize=1)
    # a fork saves the run when it has no contact from the fork on, up to AFTER_S past the original contact
    saved, saved_other = {}, {}
    rows = []
    for (h, n, t, i, tc, own), f in zip(owner, done):
        if f is None:
            continue
        after = [c for c in f["contacts"] if c >= t - 1e-9]
        ok = not after
        kind = ("stop" if i[1] == 0.0 else "half speed") if isinstance(i, tuple) else ("own path" if own else "path")
        rows.append({"run": h, "decision": n, "t": t, "lead": tc - t, "pick": i if not isinstance(i, tuple) else -1,
                     "kind": kind, "own": own, "saved": ok, "contacts_after": len(after)})
        if ok and kind == "path":
            saved.setdefault(h, []).append(tc - t)
    n_hit = len(hit)
    by_kind = {}
    for x in rows:
        if x["saved"]:
            by_kind.setdefault(x["kind"], set()).add(x["run"])
    print("contact runs: %d, held %.1f s; saved by: another path %d, the planner's path held %d, stopping %d, "
          "half speed %d; by any of them %d" % (
              n_hit, args.hold, len(by_kind.get("path", ())), len(by_kind.get("own path", ())),
              len(by_kind.get("stop", ())), len(by_kind.get("half speed", ())),
              len(set().union(*by_kind.values())) if by_kind else 0))
    print("  (the rest of this report: another path)")
    for lo, hi in ((0.0, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 4.1)):
        k = sum(1 for leads in saved.values() if any(lo <= x < hi for x in leads))
        print("  saved by a choice %.0f to %.0f s before the contact: %d runs" % (lo, hi, k))
    by_mode = {}
    for h, r in enumerate(hit):
        by_mode.setdefault(r["job"][2], [0, 0])
        by_mode[r["job"][2]][0] += 1
        by_mode[r["job"][2]][1] += h in saved
    for mode, (a, b) in sorted(by_mode.items()):
        print("  %s: %d of %d saved" % (mode, b, a))
    verdict = {}
    for h, r in enumerate(hit):
        v = r["verdicts"][0] if r["verdicts"] else "?"
        verdict.setdefault(v, [0, 0])
        verdict[v][0] += 1
        verdict[v][1] += h in saved
    for v, (a, b) in sorted(verdict.items()):
        print("  first contact %s: %d of %d saved" % (v, b, a))
    paths = [x for x in rows if x["kind"] == "path"]
    share = [sum(1 for x in paths if x["run"] == h and x["decision"] == n and x["saved"]) /
             max(1, sum(1 for x in paths if x["run"] == h and x["decision"] == n))
             for h, n in sorted(set((x["run"], x["decision"]) for x in paths))]
    if share:
        print("  per decision, the share of candidates that save the run: median %.2f, mean %.2f" % (
            sorted(share)[len(share) // 2], sum(share) / len(share)))
    print("total %.0f s" % (time.time() - t0))
    if args.out:
        with open(args.out, "w") as f:
            json.dump({"args": vars(args), "hit": [{"job": r["job"], "contacts": r["contacts"],
                                                    "verdicts": r["verdicts"]} for r in hit], "forks": rows}, f)


if __name__ == "__main__":
    main()
