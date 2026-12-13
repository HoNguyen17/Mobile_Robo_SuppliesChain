"""Labels of ADR-058: the outcome of every option at the firings of the escape trigger. Linux only (os.fork): WSL.

Each run is driven by the manoeuvre planner with `EscapeChooser('off')` (it never escapes, it logs the trigger's
firings and their inputs). A first pass finds the firings and the run's contacts. A second pass drives the same run
again (the harness is deterministic) and, at firings at least EVERY_S apart (at most MAX_PER_RUN, drawn at random
when more), copies the process once per option of `escape_moves.OPTIONS`: the copy takes the option there, then the
planner, for HORIZON_S; its outcome is ADR-049's reward (a contact is -50; CONTACT or below counts as a contact).
Every run with a firing is labelled, with or without a contact. Results come back in job order and only that prefix
is kept, so a stop by the clock does not favour fast runs (ADR-058, labels).

    python3 ros1/turtlebot_control/learn/escape_labels.py --out <folder> [--runs 4000] [--jobs 7] [--seed 60]
        [--maps 1000:1400] [--stop-at <unix time>]
    python3 ros1/turtlebot_control/learn/escape_labels.py --report <folder>/labels.npz

Writes <folder>/labels.npz (saved as it goes) and prints the go / no-go of ADR-058 with --report (and at the end).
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
sys.path.insert(0, HERE)
import search_labels as sl  # noqa: E402  (sets the paths of the harness)
import escape_moves as em  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402

HORIZON_S = sl.HORIZON_S          # 8 s, as the search labels
EVERY_S, MAX_PER_RUN = 0.6, 12
MAX_TASKS = 10                    # a worker is replaced after 10 runs: they kept memory, and WSL crashed at 10 GB
CONTACT = -25.0                   # an outcome at or below this had a contact (one contact is -50)
GO_PER100 = 6.0                   # go / no-go: oracle saves at least this many blind contact runs per 100 blind runs
KINDS = ("oncoming", "stop", "cross")


class EscapeBrancher(mpol.EscapeChooser):
    """EscapeChooser('off'); at the firings `at` (indices into its log) every option is tried in a copy of the process.
    In a copy, `child` is (option, time of the fork, pipe, Outcome); the copy decides nothing more (mode 'off')."""

    def __init__(self, at, route):
        super().__init__("off")
        self.at, self.route = set(at), route
        self.child = None
        self.labels = {}     # firing index -> (inputs of h, firing features, outcome per option)

    def at_firing(self, n):
        if self.child is not None or n not in self.at:
            return None
        q = np.full(len(em.OPTIONS), np.nan)
        for j, option in enumerate(em.OPTIONS):
            r, w = os.pipe()
            pid = os.fork()
            if pid == 0:
                os.close(r)
                self.child = (option, self.t, w, sl.Outcome(self.route))
                return option
            os.close(w)
            with os.fdopen(r) as f:
                txt = f.read()
            os.waitpid(pid, 0)
            q[j] = float(txt) if txt else np.nan
        self.labels[n] = (self.last[0], self.last[1], q)
        return None

    def watch(self, t, robot, workers, contacts):
        if self.child is None:
            return
        self.child[3].step(t, robot, workers, contacts)
        if t >= self.child[1] + HORIZON_S:
            self.finish()

    def finish(self, extra=0.0):
        os.write(self.child[2], repr(self.child[3].total + extra).encode())
        os._exit(0)


def pick(times, rng, every=EVERY_S, most=MAX_PER_RUN):
    """Indices of the firings to label: at least `every` apart, at most `most` (drawn at random when more)."""
    out, last = [], -math.inf
    for n, t in enumerate(times):
        if t - last >= every - 1e-6:
            out.append(n)
            last = t
    if len(out) > most:
        out = sorted(rng.sample(out, most))
    return out


def drive(job):
    """job: (map, situation, class, rng seed) -> the run and its labelled firings, or None (no site)."""
    import benchmark_v2 as bv
    import scenario_harness as sh
    from warehouse_eval import scenario_geometry as geo
    m, k, mode, rng_seed = job
    try:
        site = bv.make_site(m)
    except RuntimeError:
        return {"job": job, "skip": True}
    seed = m * 1000 + k
    ws = bv.situation(site, seed, mode)
    limit = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    route = sl.resample(site.route)
    first, keep = mpol.EscapeChooser("off"), {}
    res = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre', chooser=first,
                 keep=keep)
    contacts = sl.contact_times(keep)
    out = {"job": job, "contacts": res["contacts"], "ok": res["ok"], "hit_kinds": list(res.get("hit_kinds", [])),
           "moving_contacts": sum(1 for v in res.get("verdicts", []) if v.endswith("moving")),
           "firings": len(first.log), "t": res["t"], "decisions": []}
    times = [e[0] for e in first.log]
    at = pick(times, random.Random(rng_seed))
    if not at:
        return out
    again = EscapeBrancher(at, route)
    try:
        res2 = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre',
                      chooser=again)
    except BaseException:
        if again.child is not None:
            os._exit(1)
        raise
    if again.child is not None:                  # a copy whose run ended before the horizon
        again.finish(sl.ABORT_R if res2.get("why") == "recovery" else 0.0)
    out["same"] = [e[0] for e in again.log] == times
    for n in sorted(again.labels):
        x_h, f, q = again.labels[n]
        t = again.log[n][0]
        out["decisions"].append({"t": t, "ttc": again.log[n][1], "lead": sl.time_to_contact(t, contacts),
                                 "x_h": x_h, "f": f, "q": q})
    return out


def load_runs(path):
    """The runs of a labels.npz back as the dicts `drive` returns (job holds the map and mode only), so `save` writes
    them again unchanged with new runs after them (resuming a run that stopped)."""
    with np.load(path, allow_pickle=False) as z:
        d = {k: z[k] for k in z.files}          # read each array once (indexing the npz decompresses it every time)
    runs =[{"job": (int(d["run_map"][h]), None, str(d["run_mode"][h])), "contacts": int(d["run_contacts"][h]),
             "ok": bool(d["run_ok"][h]), "hit_kinds": [k for k in str(d["run_kinds"][h]).split(";") if k],
             "moving_contacts": int(d["run_moving_contacts"][h]), "firings": int(d["run_firings"][h]),
             "same": bool(d["run_same"][h]), "decisions": []} for h in range(len(d["run_map"]))]
    for i in range(len(d["run"])):
        runs[int(d["run"][i])]["decisions"].append({"t": float(d["t"][i]), "ttc": float(d["ttc"][i]),
                                                    "lead": float(d["lead"][i]), "x_h": d["X"][i], "f": d["F"][i],
                                                    "q": d["q"][i]})
    return runs


def jobs_used(jobs, runs, skips):
    """How many jobs of the list the saved runs used: each saved run matches the next job by map and mode, and a job
    between them must be one `skips(job)` confirms was skipped (its warehouse has no site)."""
    j = 0
    for r in runs:
        while (jobs[j][0], jobs[j][2]) != (r["job"][0], r["job"][2]):
            if not skips(jobs[j]):
                raise ValueError("saved run %r does not follow job %d %r" % (r["job"], j, jobs[j]))
            j += 1
        j += 1
    return j


def _skips(job):
    try:
        bv.make_site(job[0])
    except RuntimeError:
        return True
    return False


def save(path, runs):
    decs = [(h, d) for h, r in enumerate(runs) for d in r["decisions"]]
    run_arr = dict(
        run_map=np.array([r["job"][0] for r in runs]), run_mode=np.array([r["job"][2] for r in runs]),
        run_contacts=np.array([r["contacts"] for r in runs]), run_ok=np.array([r["ok"] for r in runs]),
        run_kinds=np.array([";".join(r["hit_kinds"]) for r in runs]),
        run_moving_contacts=np.array([r["moving_contacts"] for r in runs]),
        run_firings=np.array([r["firings"] for r in runs]), run_same=np.array([r.get("same", True) for r in runs]),
        options=np.array(em.OPTIONS))
    if decs:
        dec_arr = dict(X=np.array([d["x_h"] for _h, d in decs], np.float32),
                       F=np.array([d["f"] for _h, d in decs], np.float32),
                       q=np.array([d["q"] for _h, d in decs], np.float32),
                       run=np.array([h for h, _d in decs]), t=np.array([d["t"] for _h, d in decs], np.float32),
                       ttc=np.array([d["ttc"] for _h, d in decs], np.float32),
                       lead=np.array([d["lead"] for _h, d in decs], np.float64))
    else:
        dec_arr = dict(X=np.zeros((0, 0), np.float32), F=np.zeros((0, em.N_FEATURES), np.float32),
                       q=np.zeros((0, len(em.OPTIONS)), np.float32), run=np.zeros(0, int), t=np.zeros(0),
                       ttc=np.zeros(0), lead=np.zeros(0))
    np.savez_compressed(path + ".tmp.npz", **run_arr, **dec_arr)
    os.replace(path + ".tmp.npz", path)
    return len(decs)


# ------------------------------------------------------------------------------- open-loop scoring (pre-check, numpy)
def rule_options(F):
    """Arm R's option per labelled firing, from the stored features (rooms are features 8 to 11, / ROOM_MAX_M)."""
    back, left, right = F[:, 8] * em.ROOM_MAX_M, F[:, 10] * em.ROOM_MAX_M, F[:, 11] * em.ROOM_MAX_M
    out = np.zeros(len(F), int)
    best = np.where(left >= right, 1, 2)
    out[np.maximum(left, right) >= em.EXIT_NEED_M] = best[np.maximum(left, right) >= em.EXIT_NEED_M]
    out[back >= em.REAR_NEED_M] = 3
    return out


def chance_options(p, delta):
    """Arm L's option per firing from the chances p (n x 4): the best escape when p[continue] - p[it] >= delta."""
    k = 1 + np.argmin(p[:, 1:], axis=1)
    act = p[:, 0] - p[np.arange(len(p)), k] >= delta
    return np.where(act, k, 0)


def score_runs(q, run, t, run_contacts, run_mode, runs, option):
    """Open loop, per run (ADR-058 pre-check): the robot takes `option` at the first labelled firing where it is an
    escape; the run's effect is the change in a contact within 8 s at that firing (continue against the option):
    saved when only continue ends in a contact, caused when only the option does. Firings with any outcome missing
    are skipped. Returns totals by class and escapes per run without a contact (every firing counted)."""
    out = {m: {"runs": 0, "saved": 0, "caused": 0, "acted": 0} for m in ("blind", "mixed")}
    calm_runs, calm_escapes = 0, 0
    order = np.lexsort((t, run))
    rows_of = {}
    for i in order:
        rows_of.setdefault(int(run[i]), []).append(i)
    for r in runs:
        o = out[str(run_mode[r])]
        o["runs"] += 1
        rows = [i for i in rows_of.get(int(r), []) if np.isfinite(q[i]).all()]
        if run_contacts[r] == 0:
            calm_runs += 1
            calm_escapes += sum(1 for i in rows if option[i] != 0)
        for i in rows:
            if option[i] != 0:
                o["acted"] += 1
                c0, ck = q[i, 0] <= CONTACT, q[i, option[i]] <= CONTACT
                o["saved"] += int(c0 and not ck)
                o["caused"] += int(ck and not c0)
                break
    return out, calm_escapes / max(1, calm_runs)


def kind_of(s):
    for k in KINDS:
        if k in s:
            return k
    return "other" if s else "none"


def report(path):
    """The go / no-go of ADR-058 and what the labels show; returns True on GO."""
    d = dict(np.load(path, allow_pickle=True))
    q, run, lead = d["q"].astype(float), d["run"], d["lead"]
    n_runs = len(d["run_contacts"])
    ok = np.isfinite(q).all(1)
    print("runs %d (blind %d, mixed %d), contact runs %d; labelled firings %d (all outcomes finite %d); second pass "
          "followed the first in %d of %d runs" % (
              n_runs, int((d["run_mode"] == "blind").sum()), int((d["run_mode"] == "mixed").sum()),
              int((d["run_contacts"] > 0).sum()), len(q), int(ok.sum()), int(d["run_same"].sum()), n_runs))
    calm = d["run_contacts"] == 0
    print("firings per run: calm runs mean %.2f (runs with any %d of %d), contact runs mean %.2f" % (
        d["run_firings"][calm].mean() if calm.any() else 0.0, int((d["run_firings"][calm] > 0).sum()), int(calm.sum()),
        d["run_firings"][~calm].mean() if (~calm).any() else 0.0))
    danger = ok & (q[:, 0] <= CONTACT)
    print("danger firings (continue ends in a contact within 8 s): %d" % int(danger.sum()))
    for j, name in enumerate(em.OPTIONS[1:], 1):
        print("  %-10s saves %5.1f %% of danger firings; on calm firings causes a contact %5.1f %%" % (
            name, 100 * np.mean(q[danger, j] > CONTACT) if danger.any() else float("nan"),
            100 * np.mean(q[ok & ~danger, j] <= CONTACT) if (ok & ~danger).any() else float("nan")))
    for lo, hi in ((0.0, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 5.0), (5.0, 8.0)):
        sub = danger & (lead >= lo) & (lead < hi)
        print("  lead %g-%g s: %4d danger firings, the best escape saves %5.1f %%" % (
            lo, hi, int(sub.sum()), 100 * np.mean(q[sub, 1:].max(1) > CONTACT) if sub.any() else float("nan")))
    out, per_kind = {}, {}
    for mode in ("blind", "mixed"):
        idx = [r for r in range(n_runs) if d["run_mode"][r] == mode]
        cr = [r for r in idx if d["run_contacts"][r] > 0]
        saved = nofire = floor = 0
        for r in cr:
            rows = np.where((run == r) & danger)[0]
            k = kind_of(str(d["run_kinds"][r]))
            pk = per_kind.setdefault((mode, k), [0, 0, 0, 0])
            pk[0] += 1
            if not len(rows):
                nofire += 1
                pk[2] += 1
                continue
            s = bool((q[rows, 1:].max(1) > CONTACT).any())
            saved += s
            floor += not s
            pk[1] += s
            pk[3] += not s
        per100 = 100.0 * saved / max(1, len(idx))
        out[mode] = per100
        print("%s: runs %d, contact runs %d (%.1f per 100); oracle saves %d (%.1f per 100 runs); no danger firing %d; "
              "nothing saves (floor of these options) %d" % (mode, len(idx), len(cr), 100.0 * len(cr) / max(1, len(idx)),
                                                              saved, per100, nofire, floor))
    for (mode, k), (n, s, nf, fl) in sorted(per_kind.items()):
        print("  %s %-8s contact runs %3d | oracle saves %3d | no danger firing %3d | nothing saves %3d" % (
            mode, k, n, s, nf, fl))
    go = out.get("blind", 0.0) >= GO_PER100
    print("ADR-058 go / no-go: the oracle saves %.1f blind contact runs per 100 blind runs (need %.1f) -> %s" % (
        out.get("blind", 0.0), GO_PER100, "GO" if go else "NO-GO"), flush=True)
    return go


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", default=None)
    p.add_argument("--report", default=None, help="print the go / no-go of a labels.npz and stop")
    p.add_argument("--runs", type=int, default=4000)
    p.add_argument("--jobs", type=int, default=7)
    p.add_argument("--seed", type=int, default=60)
    p.add_argument("--maps", default="1000:1400", help="map seeds first:end (end not included)")
    p.add_argument("--stop-at", type=float, default=None,
                   help="Unix time: stop then; the prefix of jobs done in order is saved")
    p.add_argument("--resume", action="store_true",
                   help="keep the runs already in <out>/labels.npz and continue the same job list after them")
    args = p.parse_args()
    if args.report:
        report(args.report)
        return
    os.makedirs(args.out, exist_ok=True)
    lo, hi = (int(x) for x in args.maps.split(":"))
    rng = random.Random(args.seed)
    jobs = [(rng.randrange(lo, hi), rng.randrange(1000), ("blind", "mixed")[j % 2], rng.randrange(1 << 30))
            for j in range(args.runs)]
    path = os.path.join(args.out, "labels.npz")
    t0, runs, start = time.time(), [], 0
    if args.resume and os.path.exists(path):
        runs = load_runs(path)
        start = jobs_used(jobs, runs, _skips)
        print("resuming after %d runs (%d jobs used)" % (len(runs), start), flush=True)
    with multiprocessing.get_context("fork").Pool(args.jobs, maxtasksperchild=MAX_TASKS) as pool:
        for r in pool.imap(drive, jobs[start:], chunksize=1):   # in job order: what is kept is a prefix
            if not r.get("skip"):
                runs.append(r)
            if len(runs) % 50 == 0 and runs:
                n = save(path, runs)
                print("%d runs, %d firings labelled (%.0f s)" % (len(runs), n, time.time() - t0), flush=True)
            if args.stop_at is not None and time.time() >= args.stop_at:
                print("stopped at the time limit after %d runs" % len(runs), flush=True)
                pool.terminate()
                break
    n = save(path, runs)
    with open(os.path.join(args.out, "labels.json"), "w") as f:
        json.dump({"runs": len(runs), "firings_labelled": n, "seconds": round(time.time() - t0), "seed": args.seed,
                   "maps": args.maps}, f, indent=1)
    report(path)


if __name__ == "__main__":
    main()
