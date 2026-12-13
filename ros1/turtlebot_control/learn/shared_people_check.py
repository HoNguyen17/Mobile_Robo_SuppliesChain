"""The paired comparison of ADR-055: each situation driven by the manoeuvre planner alone and with worker positions
shared by tags. Linux or WSL (the harness), numpy only.

    python3 ros1/turtlebot_control/learn/shared_people_check.py --out <folder> [--per-class 500] [--jobs 7]
        [--seed 55] [--stop-at <unix time>]

Writes <folder>/shared_check.json (every run, saved as it goes) and prints the summary and the rule's verdict.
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
import search_labels as sl  # noqa: E402,F401  (sets the paths of the harness)

MAPS = (1000, 1900)          # training warehouses, not 1900 to 1909 (ADR-055)
KEYS = ("contacts", "avoidable_moving", "ok", "t", "stopped_s", "warning_min_s", "hit_kinds")
ARMS = ("shared", "standing", "standing_net")   # ADR-055 tags; ADR-056 A true futures; ADR-057 learned futures


def situations(per_class, seed, maps=MAPS):
    rng = random.Random(seed)
    out = []
    for mode in ("blind", "mixed"):
        for _ in range(per_class):
            out.append((rng.randrange(*maps), rng.randrange(1000), mode))
    return out


def drive(job):
    import benchmark_v2 as bv
    m, k, mode, shared = job[:4]
    arm = job[4] if len(job) > 4 else "shared"
    net = job[5] if len(job) > 5 else None
    use_net = shared and arm == "standing_net"
    try:
        r = bv.one(("train", m, k, mode, "manoeuvre", None, net if use_net else None, None,
                    shared and arm == "shared", shared and arm == "standing", use_net))
    except RuntimeError:
        return None
    return {"m": m, "k": k, "mode": mode, "shared": shared, **{key: r.get(key) for key in KEYS}}


def mcnemar_exact(b, c):
    """Two-sided exact McNemar p from the discordant pairs b and c."""
    n = b + c
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2.0 ** n
    return min(1.0, 2.0 * tail)


def summary(runs):
    by = {}
    for r in runs:
        by.setdefault((r["m"], r["k"], r["mode"]), {})[r["shared"]] = r
    pairs = [v for v in by.values() if False in v and True in v]
    out, verdict = {}, {"fewer_both": True, "significant_one": False, "time_ok": True}
    for mode in ("blind", "mixed"):
        ps = [v for v in pairs if v[False]["mode"] == mode]
        row = {"pairs": len(ps)}
        for arm, name in ((False, "robot"), (True, "tags")):
            rs = [v[arm] for v in ps]
            st = sorted(r["stopped_s"] for r in rs)
            row[name] = {"contact_runs": sum(1 for r in rs if r["contacts"]),
                         "avoidable_moving_runs": sum(1 for r in rs if r["avoidable_moving"]),
                         "contact_runs_by_kind": {kind: sum(1 for r in rs if any(
                             h.startswith(kind) for h in (r.get("hit_kinds") or []))) for kind in
                             ("oncoming", "stop", "cross")},
                         "reached": sum(1 for r in rs if r["ok"]), "t_mean": float(np.mean([r["t"] for r in rs])),
                         "stopped_p90": st[int(0.9 * len(st))] if st else 0.0}
        b = sum(1 for v in ps if v[False]["contacts"] and not v[True]["contacts"])
        c = sum(1 for v in ps if v[True]["contacts"] and not v[False]["contacts"])
        row["only_robot_touched"], row["only_tags_touched"], row["mcnemar_p"] = b, c, mcnemar_exact(b, c)
        warn = [v[False]["warning_min_s"] for v in ps if v[False]["contacts"]]
        warn = [w for w in warn if w is not None and np.isfinite(w)]
        row["robot_contact_runs_seen_under_3s"] = sum(1 for w in warn if w < 3.0)
        row["robot_contact_runs_with_warning"] = len(warn)
        row["robot_warning_median_s"] = float(np.median(warn)) if warn else float("nan")
        out[mode] = row
        verdict["fewer_both"] &= row["tags"]["contact_runs"] < row["robot"]["contact_runs"]
        verdict["significant_one"] |= (row["mcnemar_p"] < 0.05 and row["tags"]["contact_runs"] < row["robot"]["contact_runs"])
        verdict["time_ok"] &= row["tags"]["t_mean"] <= 1.10 * row["robot"]["t_mean"]
    verdict["tags_help"] = verdict["fewer_both"] and verdict["significant_one"] and verdict["time_ok"]
    return out, verdict


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--per-class", type=int, default=500)
    p.add_argument("--jobs", type=int, default=7)
    p.add_argument("--seed", type=int, default=55)
    p.add_argument("--maps", default="1000:1900", help="map seeds first:end (end not included); ADR-057: 1400:1900")
    p.add_argument("--net", default=None, help="the people network for --arm standing_net (ADR-057)")
    p.add_argument("--arm", choices=ARMS, default="shared",
                   help="what the second run of each pair adds: tags (ADR-055) or true futures of standing workers "
                        "(ADR-056 A)")
    p.add_argument("--stop-at", type=float, default=None)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "shared_check.json")
    maps = tuple(int(x) for x in args.maps.split(":"))
    jobs = [s + (on, args.arm, args.net) for s in situations(args.per_class, args.seed, maps) for on in (False, True)]
    t0, runs = time.time(), []
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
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
    out, verdict = summary(runs)
    print(json.dumps(out, indent=1))
    if args.arm == "standing_net":    # ADR-057 closed-loop rule ("tags" in the summary = the run with learned futures)
        b, m = out["blind"], out["mixed"]
        fewer = b["robot"]["contact_runs"] - b["tags"]["contact_runs"]
        need = 0.03 * b["pairs"]
        dt_ok = all(out[c]["tags"]["t_mean"] <= 1.10 * out[c]["robot"]["t_mean"] for c in ("blind", "mixed"))
        stop_ok = b["tags"]["stopped_p90"] <= b["robot"]["stopped_p90"] + 1.0
        go = (fewer >= need and b["mcnemar_p"] < 0.05 and m["tags"]["contact_runs"] <= m["robot"]["contact_runs"]
              and dt_ok and stop_ok)
        verdict["standing_net_pass"] = bool(go)
        print("ADR-057 closed loop: blind fewer by %d (need %.0f), p %.4f, mixed %d -> %d, time ok %s, blind stopped p90 "
              "%.2f -> %.2f -> %s" % (fewer, need, b["mcnemar_p"], m["robot"]["contact_runs"], m["tags"]["contact_runs"],
                                      dt_ok, b["robot"]["stopped_p90"], b["tags"]["stopped_p90"],
                                      "PASS" if go else "FAIL"), flush=True)
    elif args.arm == "standing":    # ADR-056 rule A ("tags" in the summary = the run with true futures)
        b, m = out["blind"], out["mixed"]
        fewer = b["robot"]["contact_runs"] - b["tags"]["contact_runs"]
        need = 0.03 * b["pairs"]
        go = fewer >= need and b["mcnemar_p"] < 0.05 and m["tags"]["contact_runs"] <= m["robot"]["contact_runs"]
        verdict["standing_go"] = bool(go)
        print("ADR-056 rule A: blind contact runs fewer by %d (need %.0f), McNemar p %.4f, mixed %d -> %d -> %s" % (
            fewer, need, b["mcnemar_p"], m["robot"]["contact_runs"], m["tags"]["contact_runs"],
            "GO" if go else "NO-GO"), flush=True)
    else:
        print("ADR-055 rule: fewer contact runs in both classes %s, significant in one %s, time within 10 %% %s -> %s"
              % (verdict["fewer_both"], verdict["significant_one"], verdict["time_ok"],
                 "TAGS HELP" if verdict["tags_help"] else "TAGS DO NOT HELP"), flush=True)
    with open(os.path.join(args.out, "shared_summary.json"), "w") as f:
        json.dump({"summary": out, "verdict": verdict, "runs": len(runs), "seconds": round(time.time() - t0)}, f,
                  indent=1)


if __name__ == "__main__":
    main()
