"""ADR-083: judge "a person the robot would only move away from does not hold it" (start_brake.LEAVE_RELEASE) against
the robot as launched.

    python3 learn/leave_eval.py judge  --out ~/manoeuvre_rl/leave083 [--workers 7] [--keep-awake]
    python3 learn/leave_eval.py report --out ~/manoeuvre_rl/leave083

The situations and bars of learn/after_you_eval.py (corners, generated warehouses, shipped scenarios; safety,
naturalness, efficiency, harm), on fresh seeds, every run paired by seed:
  corners    S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress x seeds 30501-30900
  generated  benchmark_v2's generated warehouses 31600-31749, 4 situations each, x realistic, stress, blind
  shipped    S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 31801-31900
(the seeds reserved for ADR-082, which was withdrawn before any judging run: never run), with two changes, because
this ADR is about how long the robot stands, not about whom it touches:
  benefit    standing still falls: over every pair of the three sets, realistic and stress, the runs that stand more
             than STOP_EPS_S less outnumber those that stand more (one-sided sign test, p < 0.05), and the mean time
             standing still per run falls by at least STOP_DROP.
  safety     adds to after_you_eval's bars: runs touching a reacting worker, corners and generated, realistic and
             stress, do not rise (harmful one-sided sign test not significant at p < 0.05).
Plain Python; run inside WSL.
"""
import argparse
import json
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import after_you_eval as ay  # noqa: E402
import realistic_cells as rc  # noqa: E402
from curve_eval import sign_test  # noqa: E402
from reach_eval import mcnemar_one_sided  # noqa: E402

TITLE = "ADR-083"
ARMS = ("lbase", "leave")
STOP_EPS_S = 0.5      # a pair differs in standing still when by more than this
STOP_DROP = 0.02      # the mean time standing still per run falls by at least this share (development: 4 %)
DESIGN = {"title": TITLE, "arms": ARMS, "corner_seeds": range(30501, 30901), "gen_maps": range(31600, 31750),
          "shipped_seeds": range(31801, 31901), "stopped_p90_margin_s": 2.0}
ay.DESIGNS.setdefault("adr083", DESIGN)
# the start brake as launched (ADR-079 and ADR-080 adopted) in both arms; only LEAVE_RELEASE differs
# (BRAKE_LEAVE_S None: ADR-084 did not exist when ADR-083 was judged)
ay.ARM_SETTINGS.setdefault("lbase", {"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.15, "LEAVE_RELEASE": False,
                                     "BRAKE_LEAVE_S": None})
ay.ARM_SETTINGS.setdefault("leave", {"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.15, "LEAVE_RELEASE": True,
                                     "BRAKE_LEAVE_S": None})


def run_task(task: Tuple[str, str, int, str]) -> Dict[str, Any]:
    import start_brake as sbk
    row = ay.run_task(task)
    row["leave_release"] = sbk.LEAVE_RELEASE
    return row


def tasks() -> List[Tuple[str, str, int, str]]:
    return ay.tasks("adr083")


def stop_benefit(rows: Sequence[Dict[str, Any]], arms: Sequence[str] = ARMS, bar: float = STOP_DROP) -> Dict[str, Any]:
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    pairs = [(by[k[:3] + (arms[0],)], by[k]) for k in by if k[3] == arms[1] and k[1] in ("realistic", "stress")
             and k[:3] + (arms[0],) in by]
    st = lambda r: r.get("stopped_s") or 0.0   # noqa: E731
    less = sum(1 for x, y in pairs if st(y) < st(x) - STOP_EPS_S)
    more = sum(1 for x, y in pairs if st(y) > st(x) + STOP_EPS_S)
    mb = sum(st(x) for x, _ in pairs) / max(1, len(pairs))
    ml = sum(st(y) for _, y in pairs) / max(1, len(pairs))
    p = sign_test(less, more)
    drop = (mb - ml) / mb if mb > 0 else 0.0
    return {"pairs": len(pairs), "less": less, "more": more, "p": p, "mean_stopped_s": (round(mb, 3), round(ml, 3)),
            "drop": round(drop, 3), "bar": bar, "pass": bool(pairs) and p < ay.ALPHA and drop >= bar}


def report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    rep = ay.report(rows, "adr083")
    b = rep.pop("benefit")
    p_react = mcnemar_one_sided(b["reacting_only_afteryou"], b["reacting_only_base"])
    rep["reacting"] = {"runs": b["reacting_runs"], "only_base": b["reacting_only_base"],
                       "only_leave": b["reacting_only_afteryou"], "p_harm": p_react, "pass": p_react >= ay.ALPHA}
    rep["benefit"] = stop_benefit(rows)
    rep["adopt"] = (rep["benefit"]["pass"] and rep["reacting"]["pass"] and rep["safety"]["pass"]
                    and rep["naturalness"]["pass"] and all(e["pass"] for e in rep["efficiency"])
                    and all(h["pass"] for h in rep["harm"]))
    return rep


def markdown(rep: Dict[str, Any]) -> str:
    yes = lambda v: "pass" if v else "FAIL"   # noqa: E731
    b, r = rep["benefit"], rep["reacting"]
    base = dict(rep, benefit={"pass": b["pass"], "reacting_runs": r["runs"], "reacting_only_base": r["only_base"],
                              "reacting_only_afteryou": r["only_leave"], "p_benefit": r["p_harm"]})
    text = ay.markdown(base).replace("after-you", "leaving")
    lines = text.splitlines()
    i = next(k for k, line in enumerate(lines) if line.startswith("**Benefit"))
    lines[i] = ("**Benefit: %s.** Standing still, all three sets, realistic and stress (%d pairs): less with the release "
                "in %d, more in %d (beneficial p = %.3g); mean per run %.3f -> %.3f s (%.1f %% less; bar %.0f %%)."
                % (yes(b["pass"]), b["pairs"], b["less"], b["more"], b["p"], b["mean_stopped_s"][0],
                   b["mean_stopped_s"][1], 100 * b["drop"], 100 * b["bar"]))
    lines.insert(i + 1, "")
    lines.insert(i + 2, "**Reacting workers (safety): %s.** Runs touching a reacting worker, corners and generated, "
                        "realistic and stress: %d -> %d; only with the base %d, only with the release %d (harmful "
                        "p = %.3g)." % (yes(r["pass"]), r["runs"][0], r["runs"][1], r["only_base"], r["only_leave"],
                                        r["p_harm"]))
    k = next(k for k, line in enumerate(lines) if line.startswith("**Rule"))
    lines[k] = "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")
    return "\n".join(line for line in lines if not line.startswith("After-you holds")) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-083: judge the release for a person the robot moves away from")
    p.add_argument("stage", choices=("judge", "report"))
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
        ay.run_judge(out, log, path, rows, tasks(), run_task, a.workers, a.keep_awake, TITLE)
    rep = report(rows)
    with open(os.path.join(out, "judgement.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    text = markdown(rep)
    with open(os.path.join(out, "judgement.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("report\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
