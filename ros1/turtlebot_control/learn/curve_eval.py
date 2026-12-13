"""ADR-081: judge the curved lane change and passing bay (lane_shift.CURVE_R_M = 0.5) against the robot as launched.
ADR-082 reuses it (`--design adr082`, arm c82: the curve only when it fits before the meeting, CURVE_NEEDS_TIME) on its
own fresh seeds (DESIGNS).

    python3 learn/curve_eval.py judge  --out ~/manoeuvre_rl/curve081 [--design adr081] [--workers 7] [--keep-awake]
    python3 learn/curve_eval.py report --out ~/manoeuvre_rl/curve081 [--design adr081]

The situations and bars of learn/after_you_eval.py (corners, generated warehouses, shipped scenarios; safety,
naturalness, efficiency, harm), on fresh seeds, every run paired by seed:
  corners    S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress x seeds 30001-30400
  generated  benchmark_v2's generated warehouses 31000-31149, 4 situations each, x realistic, stress, blind
  shipped    S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 30401-30500
with two changes, because this ADR is about how the robot moves, not about whom it touches:
  benefit    turning on the spot falls: over every pair of the three sets, realistic and stress, the runs that turn
             on the spot more than SPIN_EPS_S less outnumber those that turn more (one-sided sign test, p < 0.05),
             and the mean time turning on the spot per run falls by at least SPIN_DROP.
  safety     adds to after_you_eval's bars: runs touching a reacting worker, corners and generated, realistic and
             stress, do not rise (harmful one-sided sign test not significant at p < 0.05).
Plain Python; run inside WSL.
"""
import argparse
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import after_you_eval as ay  # noqa: E402
import realistic_cells as rc  # noqa: E402
from reach_eval import mcnemar_one_sided  # noqa: E402

TITLE = "ADR-081"
ARMS = ("cbase", "c50")
CURVES = {"cbase": None, "c50": 0.5, "c82": 0.5}           # lane_shift.CURVE_R_M per arm
NEEDS_TIME = {"cbase": True, "c50": False, "c82": True}    # lane_shift.CURVE_NEEDS_TIME per arm (c50: ADR-081 as judged)
SPIN_EPS_S = 0.1                           # a pair differs in turning on the spot when by more than this
SPIN_DROP = 0.15                           # ADR-081: the mean time turning on the spot falls by at least this share
DESIGN = {"title": TITLE, "arms": ARMS, "corner_seeds": range(30001, 30401), "gen_maps": range(31000, 31150),
          "shipped_seeds": range(30401, 30501), "stopped_p90_margin_s": 2.0, "spin_drop": SPIN_DROP}
DESIGNS = {"adr081": DESIGN,
           # ADR-082: fresh again (corners 30501-30900, generated 31600-31749, shipped 31801-31900; development used
           # 1001-1040 and generated 31500-31539); the bar on the drop is set in docs/ADR-082 before judging
           # (ADR-082 was withdrawn before judging; ADR-083 judges on these seeds, learn/leave_eval.py)
           "adr082": {"title": "ADR-082", "arms": ("cbase", "c82"), "corner_seeds": range(30501, 30901),
                      "gen_maps": range(31600, 31750), "shipped_seeds": range(31801, 31901),
                      "stopped_p90_margin_s": 2.0, "spin_drop": 0.10}}
for _name, _d in DESIGNS.items():
    ay.DESIGNS.setdefault(_name, _d)
# the start brake as launched (ADR-079 and ADR-080 adopted) in every arm
for _arm in CURVES:
    ay.ARM_SETTINGS.setdefault(_arm, {"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.15})


def run_task(task: Tuple[str, str, int, str]) -> Dict[str, Any]:
    import lane_shift
    lane_shift.CURVE_R_M = CURVES[task[3]]
    lane_shift.CURVE_NEEDS_TIME = NEEDS_TIME[task[3]]
    row = ay.run_task(task)
    row["curve_r_m"] = lane_shift.CURVE_R_M
    row["curve_needs_time"] = lane_shift.CURVE_NEEDS_TIME
    return row


def tasks(design: str = "adr081") -> List[Tuple[str, str, int, str]]:
    return ay.tasks(design)


def sign_test(b: int, c: int) -> float:
    """Exact one-sided sign test P(X >= b), X ~ Binomial(b + c, 1/2), in integers (reach_eval's float version
    overflows past about a thousand discordant pairs, which turning on the spot can reach)."""
    import math
    n = b + c
    if n == 0:
        return 1.0
    return sum(math.comb(n, k) for k in range(b, n + 1)) / (2 ** n)


def spin_benefit(rows: Sequence[Dict[str, Any]], design: str = "adr081") -> Dict[str, Any]:
    arms, bar = DESIGNS[design]["arms"], DESIGNS[design]["spin_drop"]
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    pairs = [(by[k[:3] + (arms[0],)], by[k]) for k in by if k[3] == arms[1] and k[1] in ("realistic", "stress")
             and k[:3] + (arms[0],) in by]
    spin = lambda r: r.get("spin_s") or 0.0   # noqa: E731
    less = sum(1 for x, y in pairs if spin(y) < spin(x) - SPIN_EPS_S)
    more = sum(1 for x, y in pairs if spin(y) > spin(x) + SPIN_EPS_S)
    mb = sum(spin(x) for x, _ in pairs) / max(1, len(pairs))
    mc = sum(spin(y) for _, y in pairs) / max(1, len(pairs))
    p = sign_test(less, more)
    drop = (mb - mc) / mb if mb > 0 else 0.0
    return {"pairs": len(pairs), "less": less, "more": more, "p": p, "mean_spin_s": (round(mb, 3), round(mc, 3)),
            "drop": round(drop, 3), "bar": bar, "pass": bool(pairs) and p < ay.ALPHA and drop >= bar}


def report(rows: Sequence[Dict[str, Any]], design: str = "adr081") -> Dict[str, Any]:
    rep = ay.report(rows, design)
    b = rep.pop("benefit")
    # runs touching a reacting worker, as a safety bar: harmful direction not significant
    p_react = mcnemar_one_sided(b["reacting_only_afteryou"], b["reacting_only_base"])
    rep["reacting"] = {"runs": b["reacting_runs"], "only_base": b["reacting_only_base"],
                       "only_curves": b["reacting_only_afteryou"], "p_harm": p_react, "pass": p_react >= ay.ALPHA}
    rep["benefit"] = spin_benefit(rows, design)
    rep["adopt"] = (rep["benefit"]["pass"] and rep["reacting"]["pass"] and rep["safety"]["pass"]
                    and rep["naturalness"]["pass"] and all(e["pass"] for e in rep["efficiency"])
                    and all(h["pass"] for h in rep["harm"]))
    return rep


def markdown(rep: Dict[str, Any]) -> str:
    yes = lambda v: "pass" if v else "FAIL"   # noqa: E731
    b, r = rep["benefit"], rep["reacting"]
    base = dict(rep, benefit={"pass": b["pass"], "reacting_runs": r["runs"], "reacting_only_base": r["only_base"],
                              "reacting_only_afteryou": r["only_curves"], "p_benefit": r["p_harm"]})
    text = ay.markdown(base).replace("after-you", "curves")
    lines = text.splitlines()
    i = next(k for k, line in enumerate(lines) if line.startswith("**Benefit"))
    lines[i] = ("**Benefit: %s.** Turning on the spot, all three sets, realistic and stress (%d pairs): less with the "
                "curves in %d, more in %d (beneficial p = %.3g); mean per run %.3f -> %.3f s (%.0f %% less; bar %.0f %%)."
                % (yes(b["pass"]), b["pairs"], b["less"], b["more"], b["p"], b["mean_spin_s"][0],
                   b["mean_spin_s"][1], 100 * b["drop"], 100 * b["bar"]))
    lines.insert(i + 1, "")
    lines.insert(i + 2, "**Reacting workers (safety): %s.** Runs touching a reacting worker, corners and generated, "
                        "realistic and stress: %d -> %d; only with the base %d, only with the curves %d (harmful "
                        "p = %.3g)." % (yes(r["pass"]), r["runs"][0], r["runs"][1], r["only_base"], r["only_curves"],
                                        r["p_harm"]))
    k = next(k for k, line in enumerate(lines) if line.startswith("**Rule"))
    lines[k] = "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")
    return "\n".join(line for line in lines if not line.startswith("After-you holds")) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    import json
    p = argparse.ArgumentParser(description="ADR-081/082: judge the curved lane change and passing bay")
    p.add_argument("stage", choices=("judge", "report"))
    p.add_argument("--design", choices=sorted(DESIGNS), default="adr081")
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=7)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    path = os.path.join(out, "runs.jsonl")
    rows = rc.load_rows(path)
    if a.stage == "judge":
        ay.run_judge(out, log, path, rows, tasks(a.design), run_task, a.workers, a.keep_awake,
                     DESIGNS[a.design]["title"])
    rep = report(rows, a.design)
    with open(os.path.join(out, "judgement.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    text = markdown(rep)
    with open(os.path.join(out, "judgement.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("report\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
