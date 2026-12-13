"""ADR-060, the robot's warning to workers: the open-loop scoring of a learned warning on recorded runs (numpy, used by
train_warning_risk.py and tested anywhere), and the closed loop (Linux or WSL).

    python3 ros1/turtlebot_control/learn/warning_check.py --out <folder> [--policy warning.json] [--per-class 500]
        [--p 0.7] [--reaction full|weak] [--arms N A Z L] [--jobs 7] [--seed 60] [--maps 2150:2650] [--stop-at <unix time>]

Arms: N no warning, A always on, Z the zone rule, L the learned risk (needs --policy). The robot drives the manoeuvre
planner in every arm; L's RiskWatcher returns the planner's own choice. Writes <folder>/warning_check.json (every
run, saved as it goes) and <folder>/warning_summary.json, and prints the summary and ADR-060's verdict (with N, Z
and L at p = 0.7). The sweep is another call with --p and --arms A Z L --per-class 200 into another folder; the
summary then reads N from --paired-n (the main folder's warning_check.json).
"""
import argparse
import json
import multiprocessing
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

HOLD_S = 2.0          # warning_beacon.HOLD_S (kept equal by a test)
AHEAD_S = 2.0         # the go / no-go: the beacon on at least this long before the first contact
HORIZON_S = 8.0       # ... and within this window before it
GO_SHARE = 0.5        # ... in at least this share of the runs with a contact
CALM_ON_MAX = 0.10    # tau: the beacon on at most this share of the decisions of runs without a contact
TAU_GRID = [round(x, 2) for x in np.arange(0.05, 0.96, 0.05)] + [0.97, 0.98, 0.99, 1.01]
KEYS = ("contacts", "avoidable_moving", "ok", "t", "stopped_s", "spin_s", "hit_kinds", "verdicts", "contact_workers",
        "warning")
KINDS = ("oncoming", "stop", "cross")
MAX_TASKS = 10        # a pool worker is replaced after 10 runs (ADR-058: workers kept memory)
FEWER = 15            # bar 1: blind contact runs fall by at least 15 of 500
NUISANCE_SHARE = 0.5  # bar 2: L's nuisance warnings per run at most half of Z's
SAFETY_SLACK = 5      # bar 3: L's blind contact runs at most Z's + 5


# ------------------------------------------------------------------------------------- open loop (numpy, recorded runs)
def beacon_on(t, p, tau, hold=HOLD_S):
    """Per decision of one run (times t ascending, risks p): the beacon is on at that decision (a decision at or above
    tau at most `hold` seconds before it, itself included)."""
    t, p = np.asarray(t, float), np.asarray(p, float)
    on = np.zeros(len(t), bool)
    last = -np.inf
    for i in range(len(t)):
        if p[i] >= tau:
            last = t[i]
        on[i] = t[i] - last < hold
    return on


def first_contact(t, lead):
    """The time of a run's first contact from its decisions' leads (inf when no decision has one)."""
    t, lead = np.asarray(t, float), np.asarray(lead, float)
    ok = np.isfinite(lead)
    return float(np.min(t[ok] + lead[ok])) if ok.any() else np.inf


def warned_ahead(t, p, lead, tau, hold=HOLD_S, ahead=AHEAD_S, horizon=HORIZON_S):
    """(warned, lead of the first warning): the beacon was on at some time in [tc - horizon, tc - ahead] before the
    first contact tc; a run whose contact no decision saw counts as not warned."""
    tc = first_contact(t, lead)
    if not np.isfinite(tc):
        return False, np.nan
    t, p = np.asarray(t, float), np.asarray(p, float)
    hit = (p >= tau) & (t <= tc - ahead) & (t + hold >= tc - horizon)
    if not hit.any():
        return False, np.nan
    return True, float(tc - max(t[hit].min(), tc - horizon))


def calm_on_share(runs, tau, hold=HOLD_S):
    """Share of the decisions of runs without a contact at which the beacon is on. runs: (t, p, lead, contacts)."""
    on, n = 0, 0
    for t, p, _lead, c in runs:
        if not c:
            o = beacon_on(t, p, tau, hold)
            on, n = on + int(o.sum()), n + len(o)
    return on / max(1, n)


def choose_tau(runs, grid=TAU_GRID, hold=HOLD_S, max_share=CALM_ON_MAX):
    """The smallest tau of the grid with the beacon on at no more than `max_share` of calm decisions."""
    for tau in sorted(grid):
        if calm_on_share(runs, tau, hold) <= max_share:
            return tau
    return max(grid)


def go_nogo(runs, tau, hold=HOLD_S):
    """ADR-060's go / no-go on recorded runs: the share of runs with a contact warned AHEAD_S ahead, and the leads."""
    hits = [warned_ahead(t, p, lead, tau, hold) for t, p, lead, c in runs if c]
    share = float(np.mean([h[0] for h in hits])) if hits else 0.0
    leads = [h[1] for h in hits if h[0]]
    return {"contact_runs": len(hits), "warned_share": share, "go": share >= GO_SHARE,
            "lead_median": float(np.median(leads)) if leads else float("nan"),
            "calm_on_share": calm_on_share(runs, tau, hold),
            "contact_on_share": float(np.mean(np.concatenate([beacon_on(t, p, tau, hold) for t, p, _l, c in runs if c])))
            if hits else 0.0}


# ------------------------------------------------------------------------------------------------- closed loop (WSL)
def drive(job):
    import benchmark_v2 as bv
    import search_labels  # noqa: F401  (sets the paths of the harness)
    m, k, mode, arm, policy, warning = job
    try:
        r = bv.one(("train", m, k, mode, "manoeuvre", None, None, policy, False, False, False, warning))
    except RuntimeError:
        return None
    return {"m": m, "k": k, "mode": mode, "arm": arm, **{key: r.get(key) for key in KEYS}}


def arm_jobs(arms, p, policy, reaction="full"):
    """(arm, policy, warning) per arm. reaction: how a worker who notices reacts (warning_beacon.REACTIONS)."""
    out = []
    for a in arms:
        if a == "N":
            out.append(("N", None, None))
        elif a == "A":
            out.append(("A", None, ("always", p, reaction)))
        elif a == "Z":
            out.append(("Z", None, ("zone", p, reaction)))
        elif a == "L":
            assert policy, "arm L needs --policy"
            out.append(("L", policy, ("learned", p, reaction)))
    return out


def _p90(xs):
    xs = sorted(xs)
    return xs[int(0.9 * len(xs))] if xs else 0.0


def nuisance(r, n_run):
    """Workers the beacon reached in run r who had no contact in the paired run without a warning."""
    if not r.get("warning"):
        return 0
    touched = set(n_run.get("contact_workers") or [])
    return sum(1 for k in r["warning"]["warned"] if k not in touched)


def arm_row(rs, ns):
    """rs: the arm's runs; ns: the paired N runs in the same order."""
    n = max(1, len(rs))
    w = [r.get("warning") or {} for r in rs]
    return {"contact_runs": sum(1 for r in rs if r["contacts"]),
            "contact_runs_by_kind": {kind: sum(1 for r in rs if any(h.startswith(kind) for h in (r["hit_kinds"] or [])))
                                     for kind in KINDS},
            "moving_contact_runs": sum(1 for r in rs if any(v.endswith("/moving") for v in (r["verdicts"] or []))),
            "reached": sum(1 for r in rs if r["ok"]), "t_mean": float(np.mean([r["t"] for r in rs])) if rs else 0.0,
            "stopped_p90": _p90([r["stopped_s"] for r in rs]),
            "warned_per_run": sum(len(x.get("warned", [])) for x in w) / n,
            "nuisance_per_run": sum(nuisance(r, q) for r, q in zip(rs, ns)) / n,
            "noticed_per_run": sum(len(x.get("noticed", [])) for x in w) / n,
            "on_share_mean": float(np.mean([x.get("on_share", 0.0) for x in w])) if rs else 0.0}


def summary(runs, arms, n_runs=None):
    """Per class: each arm against the paired N runs (from `runs`, or `n_runs` for the sweep), and McNemar."""
    from shared_people_check import mcnemar_exact
    by = {}
    for r in list(runs) + list(n_runs or []):
        by.setdefault((r["m"], r["k"], r["mode"]), {})[r["arm"]] = r
    need = set(arms) | {"N"}
    pairs = [v for v in by.values() if need <= set(v)]
    out = {}
    for mode in ("blind", "mixed"):
        ps = [v for v in pairs if v["N"]["mode"] == mode]
        row = {"situations": len(ps)}
        for a in sorted(need, key="NAZL".index):
            row[a] = arm_row([v[a] for v in ps], [v["N"] for v in ps])
        for a, b in (("N", "A"), ("N", "Z"), ("N", "L"), ("Z", "L")):
            if a in need and b in need:
                x = sum(1 for v in ps if v[a]["contacts"] and not v[b]["contacts"])
                y = sum(1 for v in ps if v[b]["contacts"] and not v[a]["contacts"])
                row["%s_%s" % (a, b)] = {"only_%s" % a: x, "only_%s" % b: y, "mcnemar_p": mcnemar_exact(x, y)}
        out[mode] = row
    return out


def verdict(out):
    """ADR-060's rule for L (and whether Z alone meets bar 1)."""
    b, m = out["blind"], out["mixed"]

    def bar1(a):
        return ((b["N"]["contact_runs"] - b[a]["contact_runs"]) >= FEWER * b["situations"] / 500.0
                and b["N_" + a]["mcnemar_p"] < 0.05 and m[a]["contact_runs"] <= m["N"]["contact_runs"])

    v = {}
    if "L" in b:
        why = {"bar1_blind_fewer_and_mixed_not_up": bar1("L"),
               "bar2_nuisance_half_of_zone": all(out[c]["L"]["nuisance_per_run"] <=
                                                 NUISANCE_SHARE * out[c]["Z"]["nuisance_per_run"]
                                                 for c in ("blind", "mixed")),
               "bar3_safety_near_zone": b["L"]["contact_runs"] <= b["Z"]["contact_runs"] + SAFETY_SLACK}
        v["L"] = (all(why.values()), why)
    if "Z" in b:
        v["Z_bar1"] = bar1("Z")
    if "A" in b:
        v["A_bar1"] = bar1("A")
    v["goes_on"] = "L" if ("L" in v and v["L"][0]) else ("Z" if v.get("Z_bar1") else None)
    return v


def main():
    from shared_people_check import situations
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--policy", default=None, help="the learned warning risk (arm L)")
    ap.add_argument("--arms", nargs="+", default=["N", "A", "Z", "L"])
    ap.add_argument("--p", type=float, default=0.7)
    ap.add_argument("--reaction", default="full", choices=("full", "weak"),
                    help="how a worker who notices reacts (the sensitivity analysis of 2026-11-21)")
    ap.add_argument("--per-class", type=int, default=500)
    ap.add_argument("--jobs", type=int, default=7)
    ap.add_argument("--seed", type=int, default=60)
    ap.add_argument("--maps", default="2150:2650")
    ap.add_argument("--paired-n", default=None, help="warning_check.json holding the N runs (the sweep)")
    ap.add_argument("--of", type=int, default=None,
                    help="draw the situations of a set of this many per class and keep the first --per-class of each")
    ap.add_argument("--stop-at", type=float, default=None)
    args = ap.parse_args()
    arms = [a for a in args.arms if a != "L" or args.policy]
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "warning_check.json")
    maps = tuple(int(x) for x in args.maps.split(":"))
    sits = situations(args.of or args.per_class, args.seed, maps)   # --of: the first per-class of a larger set's
    sits = [s for mode in ("blind", "mixed") for s in [x for x in sits if x[2] == mode][:args.per_class]]
    jobs = [s + j for s in sits for j in arm_jobs(arms, args.p, args.policy, args.reaction)]
    t0, runs = time.time(), []
    with multiprocessing.get_context("fork").Pool(args.jobs, maxtasksperchild=MAX_TASKS) as pool:
        for r in pool.imap_unordered(drive, jobs, chunksize=1):
            if r is not None:
                runs.append(r)
                if len(runs) % 100 == 0:
                    with open(path + ".tmp", "w") as f:
                        json.dump(runs, f)
                    os.replace(path + ".tmp", path)
                    print("%d of %d runs (%.0f s)" % (len(runs), len(jobs), time.time() - t0), flush=True)
            if args.stop_at is not None and time.time() >= args.stop_at:
                print("stopped at the time limit after %d runs" % len(runs), flush=True)
                pool.terminate()
                break
    with open(path + ".tmp", "w") as f:
        json.dump(runs, f)
    os.replace(path + ".tmp", path)
    n_runs = None
    if args.paired_n:
        with open(args.paired_n) as f:
            n_runs = [r for r in json.load(f) if r["arm"] == "N"]
    out = summary(runs, tuple(arms), n_runs)
    v = verdict(out)
    print(json.dumps(out, indent=1))
    print("ADR-060 (p = %.2f): %s" % (args.p, {k: (list(x) if isinstance(x, tuple) else x) for k, x in v.items()}))
    with open(os.path.join(args.out, "warning_summary.json"), "w") as f:
        json.dump({"p": args.p, "reaction": args.reaction, "arms": arms, "summary": out,
                   "verdict": {k: (list(x) if isinstance(x, tuple) else x) for k, x in v.items()},
                   "runs": len(runs), "seconds": round(time.time() - t0)}, f, indent=1)


if __name__ == "__main__":
    main()
