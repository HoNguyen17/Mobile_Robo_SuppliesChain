"""The closed loop of ADR-058: each situation driven by the manoeuvre planner alone (P), with the trigger and the hand
rule (R), and with the trigger and the learned choice (L, when a policy file is given). Linux or WSL, numpy only.

    python3 ros1/turtlebot_control/learn/escape_check.py --out <folder> [--policy escape.json] [--per-class 500]
        [--jobs 7] [--seed 59] [--maps 1400:1900] [--stop-at <unix time>]

Writes <folder>/escape_check.json (every run, saved as it goes) and <folder>/escape_summary.json, and prints the
summary and the verdict of ADR-058's closed-loop rule.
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
import search_labels as sl  # noqa: E402,F401  (sets the paths of the harness)
from shared_people_check import mcnemar_exact, situations  # noqa: E402

KEYS = ("contacts", "avoidable_moving", "ok", "t", "stopped_s", "spin_s", "reversals", "hit_kinds", "verdicts",
        "firings", "escapes", "escape_kinds")
KINDS = ("oncoming", "stop", "cross")
MAX_TASKS = 10      # a worker is replaced after 10 runs (escape_labels: workers kept memory and WSL crashed at 10 GB)


def drive(job):
    import benchmark_v2 as bv
    m, k, mode, arm, policy = job
    try:
        r = bv.one(("train", m, k, mode, "manoeuvre", None, None, policy))
    except RuntimeError:
        return None
    return {"m": m, "k": k, "mode": mode, "arm": arm, **{key: r.get(key) for key in KEYS}}


def _p90(xs):
    xs = sorted(xs)
    return xs[int(0.9 * len(xs))] if xs else 0.0


def arm_row(rs):
    calm = [r for r in rs if not r["contacts"]]
    return {"contact_runs": sum(1 for r in rs if r["contacts"]),
            "contact_runs_by_kind": {kind: sum(1 for r in rs if any(h.startswith(kind) for h in (r["hit_kinds"] or [])))
                                     for kind in KINDS},
            "moving_contact_runs": sum(1 for r in rs if any(v.endswith("/moving") for v in (r["verdicts"] or []))),
            "avoidable_moving_runs": sum(1 for r in rs if r["avoidable_moving"]),
            "reached": sum(1 for r in rs if r["ok"]), "t_mean": float(np.mean([r["t"] for r in rs])) if rs else 0.0,
            "stopped_p90": _p90([r["stopped_s"] for r in rs]), "spin_p90": _p90([r["spin_s"] for r in rs]),
            "reversals_median": float(np.median([r["reversals"] for r in rs])) if rs else 0.0,
            "escapes_per_calm_run": (sum(r["escapes"] or 0 for r in calm) / len(calm)) if calm else 0.0,
            "escapes_per_contact_run": (sum(r["escapes"] or 0 for r in rs if r["contacts"]) /
                                        max(1, sum(1 for r in rs if r["contacts"]))),
            "escape_kinds": {k: sum((r["escape_kinds"] or []).count(k) for r in rs)
                             for k in ("exit_left", "exit_right", "reverse")}}


def discordant(pairs, a, b):
    """(only a touched, only b touched, exact McNemar p) over paired situations."""
    x = sum(1 for v in pairs if v[a]["contacts"] and not v[b]["contacts"])
    y = sum(1 for v in pairs if v[b]["contacts"] and not v[a]["contacts"])
    return x, y, mcnemar_exact(x, y)


def summary(runs, arms):
    by = {}
    for r in runs:
        by.setdefault((r["m"], r["k"], r["mode"]), {})[r["arm"]] = r
    pairs = [v for v in by.values() if all(a in v for a in arms)]
    out = {}
    for mode in ("blind", "mixed"):
        ps = [v for v in pairs if v["P"]["mode"] == mode]
        row = {"situations": len(ps)}
        for a in arms:
            row[a] = arm_row([v[a] for v in ps])
        for a, b in (("P", "R"), ("P", "L"), ("R", "L")):
            if a in arms and b in arms:
                row["%s_%s" % (a, b)] = dict(zip(("only_%s" % a, "only_%s" % b, "mcnemar_p"), discordant(ps, a, b)))
        out[mode] = row
    both = [v for v in pairs]
    if "L" in arms:
        out["both_R_L"] = dict(zip(("only_R", "only_L", "mcnemar_p"), discordant(both, "R", "L")))
    return out


def passes(out, arm):
    """ADR-058's closed-loop rule for `arm` against P."""
    b, m = out["blind"], out["mixed"]
    why = {}
    why["blind_fewer_15_per_500"] = (b["P"]["contact_runs"] - b[arm]["contact_runs"]) >= 0.03 * b["situations"]
    why["blind_mcnemar"] = b["P_" + arm]["mcnemar_p"] < 0.05 and b[arm]["contact_runs"] < b["P"]["contact_runs"]
    why["mixed_not_up"] = m[arm]["contact_runs"] <= m["P"]["contact_runs"]
    why["moving_not_up"] = all(out[c][arm]["moving_contact_runs"] <= out[c]["P"]["moving_contact_runs"]
                               for c in ("blind", "mixed"))
    why["time_10pct"] = all(out[c][arm]["t_mean"] <= 1.10 * out[c]["P"]["t_mean"] for c in ("blind", "mixed"))
    why["stopped_p90_1s"] = all(out[c][arm]["stopped_p90"] <= out[c]["P"]["stopped_p90"] + 1.0 for c in ("blind", "mixed"))
    why["spin_p90_2s"] = all(out[c][arm]["spin_p90"] <= out[c]["P"]["spin_p90"] + 2.0 for c in ("blind", "mixed"))
    calm = [out[c][arm]["escapes_per_calm_run"] for c in ("blind", "mixed")]
    why["escapes_calm_0.3"] = max(calm) <= 0.3
    return all(why.values()), why


def verdict(out, arms):
    v = {"R": passes(out, "R")}
    if "L" in arms:
        v["L"] = passes(out, "L")
        l_total = out["blind"]["L"]["contact_runs"] + out["mixed"]["L"]["contact_runs"]
        r_total = out["blind"]["R"]["contact_runs"] + out["mixed"]["R"]["contact_runs"]
        v["L_beats_R"] = l_total < r_total
        v["learning_significant"] = v["L_beats_R"] and out["both_R_L"]["mcnemar_p"] < 0.05
    if "L" in v and v["L"][0] and v["L_beats_R"]:
        v["goes_on"] = "L"
    elif v["R"][0]:
        v["goes_on"] = "R"
    else:
        v["goes_on"] = None
    return v


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--policy", default=None, help="the learned choice (arm L); without it P and R only")
    p.add_argument("--per-class", type=int, default=500)
    p.add_argument("--jobs", type=int, default=7)
    p.add_argument("--seed", type=int, default=59)
    p.add_argument("--maps", default="1400:1900")
    p.add_argument("--stop-at", type=float, default=None)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "escape_check.json")
    maps = tuple(int(x) for x in args.maps.split(":"))
    arms = {"P": None, "R": "escape:rule"}
    if args.policy:
        arms["L"] = args.policy
    jobs = [s + (a, pol) for s in situations(args.per_class, args.seed, maps) for a, pol in arms.items()]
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
    out = summary(runs, tuple(arms))
    v = verdict(out, tuple(arms))
    print(json.dumps(out, indent=1))
    for a in [x for x in ("R", "L") if x in v]:
        print("arm %s against P: %s %s" % (a, "PASS" if v[a][0] else "FAIL", v[a][1]))
    if "L" in v:
        print("L fewer contact runs than R over both classes: %s; learning significant (McNemar R-L p < 0.05): %s" % (
            v["L_beats_R"], v["learning_significant"]))
    print("ADR-058 closed loop: goes on: %s" % v["goes_on"], flush=True)
    with open(os.path.join(args.out, "escape_summary.json"), "w") as f:
        json.dump({"summary": out, "verdict": {k: (list(x) if isinstance(x, tuple) else x) for k, x in v.items()},
                   "runs": len(runs), "seconds": round(time.time() - t0)}, f, indent=1)


if __name__ == "__main__":
    main()
