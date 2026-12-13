"""ADR-066 Decision 1: why the robot does not stop in the S-13 blind-corner contacts. A diagnosis; the robot is unchanged.

    python3 learn/corner_diagnosis.py --out ~/manoeuvre_rl/diag066 [--r3 docs/benchmark-data/20261123_r3_harness/runs.jsonl]
                                      [--n 100] [--keep-awake]

1. Re-runs S-13 on its development seeds 1001 .. 1000+N in the blind, stress and realistic mixes with the traces kept,
   and checks that every run reproduces ADR-065's R3 record (contacts and smallest gap); a mismatch stops the diagnosis.
2. Classifies every contact with the robot moving by ADR-066's rule (fixed before any trace was read):
   D resumed into the person, A detected late, B1 not treated as walking, B2 predicted clear, C chose to go on;
   contacts with the robot standing are E.
3. Runs the diagnostics on the same seeds: 'oracle_stop', 'true_tracks', and a global speed cap of 0.15 and 0.10 m/s
   (with the stated confound: the worker starts by clock).
4. Applies ADR-066's decision rule and writes diagnosis.json and diagnosis.md.
Runs are appended to runs.jsonl as they finish; a second call resumes. Plain Python; run inside WSL.
"""
import argparse
import bisect
import json
import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import realistic_cells as rc  # noqa: E402  (also puts test/, scripts/ and warehouse_eval on the path)

SCENARIO = "S-13"
MIXES = ("blind", "stress", "realistic")
ARMS = (("base", None, 0.26), ("oracle_stop", "oracle_stop", 0.26), ("true_tracks", "true_tracks", 0.26),
        ("cap_0.15", None, 0.15), ("cap_0.10", None, 0.10))
STAND_V = 0.02        # commanded speed at or below this counts as standing (ADR-066)
STAND_MIN_S = 0.5     # D: stood at least this long, then moved
LATE_S = 0.5          # A, B1: before t_c minus this
WINDOW = (2.0, 0.5)   # B2: the window [t_c - 2.0, t_c - 0.5]
MATCH_M = 0.5         # the confirmed track within this of the worker's true position is its track
TWO_THIRDS = 2.0 / 3.0
ORACLE_REMOVES = 0.9


def _at(series: Sequence[Tuple[float, Any]], t: float) -> Any:
    """The value of a (time, value) series at time t (the last sample at or before t)."""
    times = [s[0] for s in series]
    i = bisect.bisect_right(times, t) - 1
    return series[max(0, i)][1] if series else None


def classify(keep: Dict[str, Any], k: int, tc: float, moving: bool) -> Dict[str, Any]:
    """ADR-066's class of one contact (worker k touched at tc), with the facts it rests on."""
    if not moving:
        return {"cls": "E"}
    workers = keep["workers"]           # [(t, [spot or None per worker])] at the control rate
    tracks = keep["tracks"]             # [(t, [track dicts])] per scan
    state = keep["state"]               # [(t, cmd.linear, v, hold, hard, gap, yielding, ..., terms)] at the control rate
    true_k = [(t, s[k]) for t, s in workers]

    def track_of(t: float, trs: Sequence[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
        p = _at(true_k, t)
        if p is None:
            return None
        best = [d for d in trs if d.get("confirmed") and math.hypot(d["x"] - p[0], d["y"] - p[1]) <= MATCH_M]
        return min(best, key=lambda d: math.hypot(d["x"] - p[0], d["y"] - p[1])) if best else None

    own = [(t, track_of(t, trs)) for t, trs in tracks if t <= tc]
    t_track = next((t for t, d in own if d is not None), None)
    t_moving = next((t for t, d in own if d is not None and d.get("moving")), None)
    first = keep["first_seen"].get(k)
    facts = {"t_c": round(tc, 2), "first_sight": round(first[0], 2) if first else None,
             "t_track": None if t_track is None else round(t_track, 2),
             "t_moving": None if t_moving is None else round(t_moving, 2)}
    # D: stood (commanded) at least STAND_MIN_S after the track appeared, then moved again before the contact
    if t_track is not None:
        run_start, stood = None, False
        for row in state:
            t, v = row[0], row[2]
            if t < t_track or t >= tc:
                continue
            if v <= STAND_V:
                run_start = t if run_start is None else run_start
                if t - run_start >= STAND_MIN_S:
                    stood = True
            else:
                if stood:
                    facts["resumed_at"] = round(t, 2)
                    return dict(facts, cls="D")
                run_start = None
    if t_track is None or t_track > tc - LATE_S:
        return dict(facts, cls="A")
    if t_moving is None or t_moving > tc - LATE_S:
        return dict(facts, cls="B1")
    window = [row for row in state if tc - WINDOW[0] <= row[0] <= tc - WINDOW[1]]
    clear = sum(1 for row in window if row[5] is not None and row[5] >= 0.0)
    facts["window_steps"], facts["window_clear"] = len(window), clear
    terms = [row[10] for row in window if len(row) > 10 and row[10] is not None]
    if terms:   # which cap was lowest, most often, in the window (descriptive, not part of the rule)
        names = ("path", "field", "people", "safe")
        counts = {}  # type: Dict[str, int]
        for tm in terms:
            vals = [(x if x is not None else math.inf) for x in tm]
            counts[names[vals.index(min(vals))]] = counts.get(names[vals.index(min(vals))], 0) + 1
        facts["binding"] = max(counts, key=counts.get)
    if window and clear > len(window) / 2.0:
        return dict(facts, cls="B2")
    return dict(facts, cls="C")


def run_arm(seed: int, mix: str, arm: Tuple[str, Optional[str], float], maps: Any, cfg: Dict[str, Any]) -> Dict[str, Any]:
    import copy
    import scenario_harness as sh
    name, diagnostic, max_lin = arm
    ws = rc.cell_workers(cfg, SCENARIO, seed, mix)
    keep = {} if name == "base" else None
    res = sh.run(SCENARIO, seed, maps, limit_s=float(cfg["scenarios"][SCENARIO].get("leg_timeout_s", 90.0)),
                 workers=copy.deepcopy(ws), keep=keep, diagnostic=diagnostic, max_lin=max_lin)
    row = rc.row_of(SCENARIO, seed, mix, ws, res)
    row["arm"] = name
    if keep is not None:
        row["classes_of_contacts"] = [dict(classify(keep, k, tc, mv), worker=k, worker_class=row["classes"][k])
                                      for (tc, k), (_v, mv) in keep["contacts"]]
    return row


def decide(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """ADR-066's decision rule, pooled over the mixes."""
    base = [r for r in rows if r["arm"] == "base"]
    moving = [c for r in base for c in r.get("classes_of_contacts", []) if c["cls"] != "E"]
    counts = {c: sum(1 for x in moving if x["cls"] == c) for c in ("A", "B1", "B2", "C", "D")}
    counts["E"] = sum(1 for r in base for c in r.get("classes_of_contacts", []) if c["cls"] == "E")
    n_moving = len(moving)
    reaction = counts["B1"] + counts["B2"] + counts["C"] + counts["D"]
    oracle_moving = sum(r["contacts_moving"] for r in rows if r["arm"] == "oracle_stop")
    base_moving = sum(r["contacts_moving"] for r in base)
    removed = (1.0 - oracle_moving / base_moving) if base_moving else None
    if n_moving and reaction >= TWO_THIRDS * n_moving and removed is not None and removed >= ORACLE_REMOVES:
        verdict = "reaction policy"
    elif n_moving and (counts["A"] > n_moving / 3.0 or (removed is not None and removed < ORACLE_REMOVES)):
        verdict = "occlusion-aware speed limit"
    else:
        verdict = "no mechanism named"
    return {"counts": counts, "moving_contacts": n_moving, "reaction_share": (reaction / n_moving) if n_moving else None,
            "oracle_moving_contacts": oracle_moving, "base_moving_contacts": base_moving, "oracle_removed": removed,
            "verdict": verdict}


def arm_table(rows: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    out = []
    for name, _d, _v in ARMS:
        for mix in MIXES:
            rs = [r for r in rows if r["arm"] == name and r["mix"] == mix]
            if not rs:
                continue
            n = len(rs)
            k = sum(1 for r in rs if r["contacts"] > 0)
            out.append({"arm": name, "mix": mix, "n": n, "contact_runs": k, "ci": rc.wilson(k, n),
                        "moving_runs": sum(1 for r in rs if r["contacts_moving"] > 0),
                        "reached": sum(1 for r in rs if r["ok"]),
                        "time_median_s": rc._median(r["t"] for r in rs if r["ok"]),
                        "stopped_median_s": rc._median(r["stopped_s"] for r in rs)})
    return out


def markdown(dec: Dict[str, Any], table: Sequence[Dict[str, Any]], mismatches: int) -> str:
    c = dec["counts"]
    lines = ["# ADR-066 Decision 1: S-13 diagnosis", "",
             "Re-runs reproduce ADR-065 R3: %s." % ("yes, every run" if mismatches == 0 else "NO, %d mismatches" % mismatches), "",
             "| Class | Contacts |", "|---|---|"]
    for key, label in (("D", "D resumed into the person"), ("A", "A detected late"), ("B1", "B1 not treated as walking"),
                       ("B2", "B2 predicted clear"), ("C", "C chose to go on"), ("E", "E robot standing (not classified)")):
        lines.append("| %s | %d |" % (label, c[key]))
    share = dec["reaction_share"]
    removed = dec["oracle_removed"]
    lines += ["", "Moving contacts %d; reaction classes (B1+B2+C+D) %s; oracle stop removes %s of the moving contacts "
              "(%d -> %d). **Rule: %s.**" % (dec["moving_contacts"], "—" if share is None else "%.0f %%" % (100 * share),
                                            "—" if removed is None else "%.0f %%" % (100 * removed),
                                            dec["base_moving_contacts"], dec["oracle_moving_contacts"], dec["verdict"]),
              "", "| Arm | Mix | n | contact runs | per 100 [95 %] | moving | reached | time med (s) | stopped med (s) |",
              "|---|---|---|---|---|---|---|---|---|"]
    for e in table:
        ci = "—" if e["ci"][0] is None else "[%.1f, %.1f]" % e["ci"]
        lines.append("| %s | %s | %d | %d | %.1f %s | %d | %d | %s | %s |" % (
            e["arm"], e["mix"], e["n"], e["contact_runs"], 100.0 * e["contact_runs"] / max(1, e["n"]), ci, e["moving_runs"],
            e["reached"], e["time_median_s"], e["stopped_median_s"]))
    lines += ["", "The speed caps carry the stated confound: S-13's worker starts by clock, so a slower robot meets it "
              "at another phase. They are reported, not used in the rule."]
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-066: diagnose the S-13 contacts")
    p.add_argument("--out", required=True)
    p.add_argument("--r3", default=os.path.join(HERE, "..", "..", "..", "docs", "benchmark-data", "20261123_r3_harness",
                                                "runs.jsonl"))
    p.add_argument("--n", type=int, default=100)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    cfg = rc.spec.load_config()
    r3 = {(r["mix"], r["seed"]): r for r in rc.load_rows(a.r3) if r["scenario"] == SCENARIO}
    runs_path = os.path.join(out, "runs.jsonl")
    rows = rc.load_rows(runs_path)
    done = {(r["arm"], r["mix"], r["seed"]) for r in rows}
    seeds = [rc.SEED_BASE + k for k in range(1, a.n + 1)]
    todo = [(arm, m, s) for arm in ARMS for m in MIXES for s in seeds if (arm[0], m, s) not in done]
    log.log("ADR-066 diagnosis: %d done, %d to run" % (len(done), len(todo)))
    awake = None
    if a.keep_awake and todo:
        import run_all
        awake = run_all.KeepAwake(out, log)
        awake.start()
    try:
        import scenario_harness as sh
        from grid_planner import InflatedMaps
        maps = InflatedMaps(sh.GRID)
        t0 = time.time()
        for i, (arm, m, s) in enumerate(todo):
            row = run_arm(s, m, arm, maps, cfg)
            if arm[0] == "base":
                ref = r3.get((m, s))
                if ref is not None and (ref["contacts"] != row["contacts"] or ref["gap"] != row["gap"]):
                    log.log("MISMATCH with R3: %s seed %d: contacts %d vs %d, gap %s vs %s; the diagnosis stops" % (
                        m, s, row["contacts"], ref["contacts"], row["gap"], ref["gap"]))
                    return 2
            with open(runs_path, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(row) + "\n")
            rows.append(row)
            if (i + 1) % 50 == 0 or i + 1 == len(todo):
                rate = (time.time() - t0) / (i + 1)
                log.log("%d of %d (%s %s %d), %.1f s per run, about %.0f min left" % (
                    i + 1, len(todo), arm[0], m, s, rate, rate * (len(todo) - i - 1) / 60.0))
    finally:
        if awake is not None:
            awake.stop()
    mismatches = sum(1 for r in rows if r["arm"] == "base" and (r["mix"], r["seed"]) in r3
                     and (r3[(r["mix"], r["seed"])]["contacts"], r3[(r["mix"], r["seed"])]["gap"]) != (r["contacts"], r["gap"]))
    dec = decide(rows)
    table = arm_table(rows)
    with open(os.path.join(out, "diagnosis.json"), "w", encoding="utf-8") as fh:
        json.dump({"decision": dec, "arms": table, "mismatches": mismatches}, fh, indent=1)
    text = markdown(dec, table, mismatches)
    with open(os.path.join(out, "diagnosis.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("done\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
