"""ADR-065 rule R3: Unity against the offline harness, per scenario and mix. Reads files only; runs nothing.

    python3 learn/r3_compare.py --harness docs/benchmark-data/20261123_r3_harness/runs.jsonl \\
        --unity ~/ab_matrix/<realistic matrix> ~/ab_matrix/<stress matrix> [--out <folder>]

Unity: every valid run of `data_all/<scenario>/astar_runs.csv` in each matrix folder (the mix comes from the `mix`
column), a contact run being one with `collisions_npc` > 0. The rule (ADR-065): the Unity contact-run rate lies inside
the harness's Wilson 95 % interval widened by Unity's own, read as "the two Wilson intervals overlap". With N = 10 in
Unity only gross disagreement can show. Also checks that Unity drew the same worker classes as the harness seed by seed.
"""
import argparse
import csv
import glob
import json
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import realistic_cells as rc  # noqa: E402


def unity_rows(dirs: Sequence[str]) -> List[Dict[str, str]]:
    rows = []
    for d in dirs:
        for path in sorted(glob.glob(os.path.join(os.path.expanduser(d), "data_all", "*", "*_runs.csv"))):
            with open(path, "r", encoding="utf-8", newline="") as fh:
                rows += [r for r in csv.DictReader(fh) if r.get("outcome") != "invalid"]
    return rows


def compare(harness: Sequence[Dict[str, Any]], unity: Sequence[Dict[str, str]]) -> Dict[str, Any]:
    cells = sorted({(r["scenario"], r["mix"]) for r in unity if r.get("mix")})
    out, class_mismatch = [], []
    h_by = {(r["scenario"], r["mix"], r["seed"]): r for r in harness}
    for sc, mix in cells:
        us = [r for r in unity if r["scenario"] == sc and r["mix"] == mix]
        hs = [r for r in harness if r["scenario"] == sc and r["mix"] == mix]
        uk = sum(1 for r in us if int(r["collisions_npc"] or 0) > 0)
        hk = sum(1 for r in hs if r["contacts"] > 0)
        uci, hci = rc.wilson(uk, len(us)), rc.wilson(hk, len(hs))
        agree = None if uci[0] is None or hci[0] is None else (uci[0] <= hci[1] and hci[0] <= uci[1])
        gaps = [float(r["npc_min_gap_m"]) for r in us if r.get("npc_min_gap_m")]
        times = [float(r["sim_time_to_goal_s"]) for r in us if r.get("sim_time_to_goal_s") and r["outcome"] == "succeeded"]
        for r in us:
            h = h_by.get((sc, mix, int(r["seed"])))
            if h is not None and r.get("worker_classes") and r["worker_classes"] != ";".join(h["classes"]):
                class_mismatch.append("%s %s seed %s: unity %s, harness %s" % (sc, mix, r["seed"], r["worker_classes"],
                                                                             ";".join(h["classes"])))
        by_class = {}
        for cls, col in (("reactive", "collisions_npc_reactive"), ("distracted", "collisions_npc_distracted"),
                         ("non-reactive", "collisions_npc_non_reactive")):
            vals = [r.get(col, "") for r in us]
            by_class[cls] = None if any(v == "" for v in vals) else sum(1 for v in vals if int(v) > 0)
        out.append({"scenario": sc, "mix": mix, "unity_n": len(us), "unity_contact_runs": uk, "unity_ci": uci,
                    "unity_touched_by_class": by_class,
                    "harness_n": len(hs), "harness_contact_runs": hk, "harness_ci": hci, "agree": agree,
                    "unity_gap_median_m": rc._median(gaps), "harness_gap_median_m": rc._median(r["gap"] for r in hs),
                    "unity_time_median_s": rc._median(times),
                    "harness_time_median_s": rc._median(r["t"] for r in hs if r["ok"]),
                    "unity_reached": sum(1 for r in us if r["outcome"] == "succeeded")})
    return {"cells": out, "class_mismatches": class_mismatch,
            "all_agree": all(c["agree"] for c in out if c["agree"] is not None) and bool(out)}


def markdown(res: Dict[str, Any]) -> str:
    def ci(c: Tuple[Optional[float], Optional[float]]) -> str:
        return "—" if c[0] is None else "[%.1f, %.1f]" % c

    lines = ["# ADR-065 R3: Unity against the harness", "",
             "| Scenario | Mix | Unity contact runs | Unity [95 %] | Harness contact runs | Harness [95 %] | Agree | "
             "Unity touched (reactive / distracted / non-reactive) | Gap med Unity / harness (m) | Time med Unity / harness (s) |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for c in res["cells"]:
        b = c["unity_touched_by_class"]
        touched = " / ".join("—" if b[k] is None else str(b[k]) for k in ("reactive", "distracted", "non-reactive"))
        lines.append("| %s | %s | %d of %d | %s | %d of %d | %s | %s | %s | %s / %s | %s / %s |" % (
            c["scenario"], c["mix"], c["unity_contact_runs"], c["unity_n"], ci(c["unity_ci"]), c["harness_contact_runs"],
            c["harness_n"], ci(c["harness_ci"]), {True: "yes", False: "**no**", None: "—"}[c["agree"]], touched,
            c["unity_gap_median_m"], c["harness_gap_median_m"], c["unity_time_median_s"], c["harness_time_median_s"]))
    lines += ["", "Worker classes drawn by Unity against the harness, seed by seed: %s." % (
        "identical" if not res["class_mismatches"] else "%d differ: %s" % (len(res["class_mismatches"]),
                                                                          "; ".join(res["class_mismatches"][:5]))),
              "", "R3 (intervals overlap in every cell): **%s**. N = 10 in Unity shows only gross disagreement." % (
                  "holds" if res["all_agree"] else "does not hold")]
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-065 R3: Unity against the harness")
    p.add_argument("--harness", required=True)
    p.add_argument("--unity", nargs="+", required=True)
    p.add_argument("--out", default=None)
    a = p.parse_args(argv)
    res = compare(rc.load_rows(a.harness), unity_rows(a.unity))
    text = markdown(res)
    print(text)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join(a.out, "r3_compare.json"), "w", encoding="utf-8") as fh:
            json.dump(res, fh, indent=1)
        with open(os.path.join(a.out, "r3_compare.md"), "w", encoding="utf-8") as fh:
            fh.write(text)
    return 0 if res["all_agree"] and not res["class_mismatches"] else 1


if __name__ == "__main__":
    sys.exit(main())
