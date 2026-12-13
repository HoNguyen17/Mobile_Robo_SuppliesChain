"""ADR-065 zero-run baseline split: which worker class the robot touched, from stored runs only.

    python3 learn/class_split.py <warning_check.json> [--arm N] [--out <folder>]

Reads the runs of one arm of an ADR-060 `warning_check.json` (arm N: no beacon, the robot alone). For each run of the
mixed class it re-draws the situation's workers with `benchmark_v2.situation` (the same seed, the same draw, no run)
and looks up whether each touched worker reacts. A run counts as "non-reactive touched" when at least one touched worker
never reacts. Also splits every contact by the harness's verdict (robot moving or standing at contact). Prints the
table and writes class_split.json. No robot run is made.
"""
import argparse
import collections
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "test"))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import benchmark_v2 as bv  # noqa: E402


def wilson(k, n, z=1.96):
    """Wilson 95 % interval of k of n, in per 100."""
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    den = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (100 * (mid - half), 100 * (mid + half))


def touched_classes(run):
    """The classes ('reactive' or 'non-reactive') of the workers this mixed run touched, re-drawn from its seed."""
    site = bv.make_site(run["m"])
    ws = bv.situation(site, run["m"] * 1000 + run["k"], run["mode"])
    return ["reactive" if ws[i].get("reaction") else "non-reactive" for i in run["contact_workers"]]


def split(runs, redraw=touched_classes):
    """Counts per mode: runs, contact runs, and (mixed) contact runs by touched class; contacts by verdict."""
    out = {}
    for mode in ("blind", "mixed"):
        rs = [r for r in runs if r["mode"] == mode]
        hit = [r for r in rs if r["contacts"] > 0]
        verdicts = collections.Counter(v for r in hit for v in r["verdicts"])
        row = {"runs": len(rs), "contact_runs": len(hit), "verdicts": dict(verdicts)}
        if mode == "mixed":
            by = collections.Counter()
            workers = collections.Counter()
            for r in hit:
                cls = redraw(r)
                workers.update(cls)
                by["non-reactive touched" if "non-reactive" in cls else "only reactive touched"] += 1
            row["by_class"] = dict(by)
            row["touched_workers"] = dict(workers)
        out[mode] = row
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("results")
    ap.add_argument("--arm", default="N")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    runs = [r for r in json.load(open(a.results)) if r.get("arm") == a.arm]
    res = split(runs)
    for mode, row in res.items():
        n, k = row["runs"], row["contact_runs"]
        lo, hi = wilson(k, n)
        print("%-6s %d runs, contact runs %d = %.1f per 100 [%.1f, %.1f]" % (mode, n, k, 100.0 * k / n, lo, hi))
        for name, c in sorted(row.get("by_class", {}).items()):
            lo, hi = wilson(c, n)
            print("       %-22s %3d = %.1f per 100 [%.1f, %.1f]" % (name, c, 100.0 * c / n, lo, hi))
        if "touched_workers" in row:
            print("       touched workers by class: %s" % row["touched_workers"])
        print("       contacts by verdict: %s" % dict(sorted(row["verdicts"].items())))
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, "class_split.json"), "w") as f:
            json.dump({"source": a.results, "arm": a.arm, "result": res}, f, indent=1)


if __name__ == "__main__":
    main()
