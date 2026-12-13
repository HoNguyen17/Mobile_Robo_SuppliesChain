"""ADR-061 design, measurement only: the manoeuvre planner's motion-quality measures on training warehouses, with its
own weight table and with a few single-weight changes, the same situations for each (paired). How big is the per-run
spread, and do the weights move the measures at all? The numbers size the rule of ADR-061; nothing is tuned here.

    cd ros1/turtlebot_control && python3 learn/comfort_probe.py --out <dir> [--maps 1000:1050] [--per-map 2] [--jobs 7]
"""
import argparse
import json
import multiprocessing
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))

import benchmark_v2 as bv  # noqa: E402

KEEP = ("ok", "t", "contacts", "avoidable_moving", "contacts_moving", "stopped_s", "stops_n", "spin_s", "reversals",
        "lin_jerk_rms", "ang_acc_p95", "personal_space_s", "detour_ratio", "min_ttc_s", "speed_near_people_mps",
        "headon_n", "headon_keep_right", "crossing_n", "crossing_behind", "gap", "encounters_n")
ARMS = {"base": None, "left2": {"left": 2.0}, "restart3": {"restart": 3.0}, "turn2": {"turn": 2.0},
        "time0.5": {"time": 0.5}}
MAX_TASKS = 10


def drive(job):
    arm, m, k, mode, weights = job
    r = bv.one(("train", m, k, mode, "manoeuvre", weights))
    out = {key: r.get(key) for key in KEEP}
    out.update(arm=arm, m=m, k=k, mode=mode)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--maps", default="1000:1050")
    ap.add_argument("--per-map", type=int, default=2)
    ap.add_argument("--jobs", type=int, default=7)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    lo, hi = (int(x) for x in a.maps.split(":"))
    jobs = [(arm, m, k, mode, w) for m in range(lo, hi) for k in range(a.per_map) for mode in ("blind", "mixed")
            for arm, w in ARMS.items()]
    t0, runs = time.time(), []
    with multiprocessing.Pool(a.jobs, maxtasksperchild=MAX_TASKS) as pool:
        for r in pool.imap_unordered(drive, jobs, chunksize=1):
            runs.append(r)
            if len(runs) % 100 == 0:
                print("%d of %d runs (%.0f s)" % (len(runs), len(jobs), time.time() - t0), flush=True)
    with open(os.path.join(a.out, "comfort_probe.json"), "w") as f:
        json.dump(runs, f)
    print("done, %d runs in %.0f s" % (len(runs), time.time() - t0))


if __name__ == "__main__":
    main()
