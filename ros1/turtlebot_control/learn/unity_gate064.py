"""ADR-064's Unity gate (as amended, amendment 7): S-06 x 20 and S-04, S-07, S-12 x 10 with the commitment on,
against the phase-0 baseline on the same seeds.

Per run, from a matrix directory (`ab_matrix.py`): the run CSV (collisions, smallest worker gap, `spin_s`,
`path_switches`), the traces (the closest approach) and the planner's `Manoeuvre scan:` log lines (one decision
record per scan, with `locked` and `released`), counted as the harness counts them (`scenario_harness.commit_counts`)
within 7 s before to 1 s after the closest approach.

    python3 unity_gate064.py ~/ab_matrix/<S-06 matrix> ~/ab_matrix/<S-04,S-07,S-12 matrix> \\
        --baseline docs/benchmark-data/20261122_adr064_baseline/runs

Plain Python; run inside WSL.
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))

SCAN = re.compile(r"\[INFO\] \[[\d.]+, ([\d.]+)\]: Manoeuvre scan: (\{.*\})\s*$")
BEFORE_S, AFTER_S = 7.0, 1.0
# the gate, S-06 x 20 (ADR-064 "The rule", amended): no collision; no unforced flip after the commit point in at least
# 19 of 20; median spin_s at most 0.5 s; median path_switches at most 10; smallest gap at least 0.15 m in 18 of 20
S06_NO_UNFORCED, S06_SPIN, S06_SWITCHES, S06_GAP_M, S06_GAP_RUNS = 19, 0.5, 10, 0.15, 18
REGRESSION = ("S-04", "S-07", "S-12")


def _median(xs):
    xs = sorted(xs)
    if not xs:
        return None
    m = len(xs) // 2
    return xs[m] if len(xs) % 2 else 0.5 * (xs[m - 1] + xs[m])


def scans_of(log_lines):
    """[(sim time, decision record)] of the `Manoeuvre scan:` lines."""
    out = []
    for line in log_lines:
        m = SCAN.search(line)
        if m:
            try:
                out.append((float(m.group(1)), json.loads(m.group(2))))
            except ValueError:
                continue
    return out


def closest_approach(run):
    """The sim time of the smallest robot-worker centre distance in one run's traces (None without workers)."""
    poses, best = run.get("poses") or [], None
    if not poses:
        return None
    times = [p[0] for p in poses]
    k = 0
    for t, positions in run.get("workers") or []:
        while k + 1 < len(times) and times[k + 1] <= t:
            k += 1
        for w in positions or []:
            if w is None:
                continue
            d = math.hypot(w[0] - poses[k][1], w[1] - poses[k][2])
            if best is None or d < best[0]:
                best = (d, t)
    return best[1] if best else None


def run_commits(scans, t_closest):
    """The committed manoeuvre after each scan around the closest approach, as the harness records it:
    (t, kind, offset, side locked, released)."""
    out = []
    for t, rec in scans:
        if t_closest - BEFORE_S <= t <= t_closest + AFTER_S and rec.get("best"):
            b = rec["best"]
            out.append((t, b.get("kind"), round(float(b.get("d", 0.0)), 2), bool(rec.get("locked")),
                        bool(rec.get("released"))))
    return out


def cell_runs(matrix_dir, scenario, planner="astar"):
    """Per seed, the CSV row joined with the commit counts of its run (the last attempt that has the seed)."""
    import scenario_harness as sh
    out = {}
    for d in sorted(glob.glob(os.path.join(matrix_dir, "cells", "%s_%s" % (scenario, planner), "attempt*", "*", ""))):
        csv_path, tr_path = os.path.join(d, "%s_runs.csv" % planner), os.path.join(d, "traces_%s.jsonl" % planner)
        log_path = os.path.join(d, "bringup_%s.log" % planner)
        if not (os.path.exists(csv_path) and os.path.exists(tr_path)):
            continue
        rows = list(csv.DictReader(open(csv_path)))
        runs = [json.loads(line) for line in open(tr_path) if line.strip()]
        scans = scans_of(open(log_path, errors="replace").read().splitlines()) if os.path.exists(log_path) else []
        for row, run in zip(rows, runs):
            if row.get("invalid_reason"):
                continue
            tc = closest_approach(run)
            counts = sh.commit_counts(run_commits(scans, tc)) if tc is not None else {}
            out[row["seed"]] = dict(row, **counts)
    return out


def _f(row, key):
    try:
        return float(row.get(key, ""))
    except ValueError:
        return math.nan


def gate_s06(rows):
    """The S-06 items in order, each (name, value, bar, passed), and the first that fails."""
    n = len(rows)
    coll = sum(1 for r in rows if _f(r, "collisions") > 0)
    clean = sum(1 for r in rows if not r.get("unforced_flips_after_commit"))
    spin = _median([_f(r, "spin_s") for r in rows])
    sw = _median([_f(r, "path_switches") for r in rows])
    wide = sum(1 for r in rows if _f(r, "npc_min_gap_m") >= S06_GAP_M)
    items = [("runs", n, "20", n >= 20),
             ("runs with a collision", coll, "0", coll == 0),
             ("runs without an unforced flip after the commit point", clean, ">= %d" % S06_NO_UNFORCED, clean >= S06_NO_UNFORCED),
             ("median spin_s", spin, "<= %.1f s" % S06_SPIN, spin is not None and spin <= S06_SPIN),
             ("median path_switches", sw, "<= %d" % S06_SWITCHES, sw is not None and sw <= S06_SWITCHES),
             ("runs with gap >= 0.15 m", wide, ">= %d" % S06_GAP_RUNS, wide >= S06_GAP_RUNS)]
    return items, next((it[0] for it in items if not it[3]), None)


def regression(rows, base_rows):
    """S-04, S-07, S-12 against the baseline on the same seeds: no more runs with a collision, median spin_s not higher."""
    seeds = sorted(set(rows) & set(base_rows))
    c1 = sum(1 for s in seeds if _f(rows[s], "collisions") > 0)
    c0 = sum(1 for s in seeds if _f(base_rows[s], "collisions") > 0)
    m1, m0 = _median([_f(rows[s], "spin_s") for s in seeds]), _median([_f(base_rows[s], "spin_s") for s in seeds])
    items = [("paired seeds", len(seeds), "10", len(seeds) >= 10),
             ("runs with a collision", c1, "<= baseline %d" % c0, c1 <= c0),
             ("median spin_s", m1, "<= baseline %s" % m0, m1 is not None and m0 is not None and m1 <= m0 + 1e-9)]
    return items, next((it[0] for it in items if not it[3]), None)


def baseline_rows(path, scenario):
    f = os.path.join(path, "%s_astar_runs.csv" % scenario)
    return {r["seed"]: r for r in csv.DictReader(open(f)) if not r.get("invalid_reason")} if os.path.exists(f) else {}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("matrices", nargs="+", help="matrix directories holding the gate's cells")
    p.add_argument("--baseline", required=True, help="the phase-0 baseline run CSVs (<scenario>_astar_runs.csv)")
    p.add_argument("--out", default=None, help="write the result as JSON here")
    a = p.parse_args(argv)
    res = {}
    for scen in ("S-06",) + REGRESSION:
        rows = {}
        for m in a.matrices:
            rows.update(cell_runs(os.path.expanduser(m), scen))
        if not rows:
            continue
        if scen == "S-06":
            items, failed = gate_s06(list(rows.values()))
        else:
            items, failed = regression(rows, baseline_rows(a.baseline, scen))
        res[scen] = {"items": items, "failed_at": failed,
                     "releases": sum(r.get("releases", 0) for r in rows.values()),
                     "runs": {s: {k: r.get(k) for k in ("collisions", "npc_min_gap_m", "spin_s", "path_switches",
                                                        "side_flips", "releases", "unforced_flips_after_commit",
                                                        "relays")} for s, r in sorted(rows.items())}}
        print("== %s (releases %d)" % (scen, res[scen]["releases"]))
        for name, value, bar, ok in items:
            print("  %-4s %-55s %8s  %s" % ("ok" if ok else "FAIL", name, value if value is not None else "-", bar))
        print("  failed at: %s" % failed if failed else "  passes")
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
