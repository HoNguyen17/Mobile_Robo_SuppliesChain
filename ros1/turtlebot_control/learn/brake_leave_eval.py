"""ADR-084: judge "the start brake lets go of a person it leaves behind, after a dwell; after-you untouched"
(start_brake.BRAKE_LEAVE_S) against the robot as launched.

    python3 learn/brake_leave_eval.py judge  --out ~/manoeuvre_rl/brake084 [--workers 7] [--keep-awake]
    python3 learn/brake_leave_eval.py report --out ~/manoeuvre_rl/brake084

ADR-083's sets, bars and benefit (learn/leave_eval.py) on fresh seeds, every run paired by seed:
  corners    S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress x seeds 32201-32600
  generated  benchmark_v2's generated warehouses 32800-32949, 4 situations each, x realistic, stress, blind
  shipped    S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 32601-32700
with three bars added before any judging run, because ADR-083 cut "after you" short and the repeated holds that
followed were hidden in the time standing still (reports/Resuming after yielding to people.md):
  re-hold    runs with a hold (start brake or after-you) for a person within start_brake.REHOLD_S of a hold for them
             ending, corners and shipped, realistic: do not rise (harmful-direction test not significant at p < 0.05).
  after-you  no after-you hold ends "leaving" (zero tolerance).
  close harm close-pass runs rise by at most PER_100 per 100 in each scenario of the corners and shipped sets.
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
import leave_eval as le  # noqa: E402
import realistic_cells as rc  # noqa: E402
from reach_eval import mcnemar_one_sided  # noqa: E402
from worker_fix_eval import close_pass  # noqa: E402

TITLE = "ADR-084"
ARMS = ("bbase", "bleave")
DWELL_S = 1.0
STOP_DROP = 0.01      # the mean time standing still per run falls by at least this share (see ADR-084)
DESIGN = {"title": TITLE, "arms": ARMS, "corner_seeds": range(32201, 32601), "gen_maps": range(32800, 32950),
          "shipped_seeds": range(32601, 32701), "stopped_p90_margin_s": 2.0}
ay.DESIGNS.setdefault("adr084", DESIGN)
# the start brake as launched when judged (ADR-079, ADR-080 adopted; ADR-083 not) in both arms; only BRAKE_LEAVE_S
# differs (ADR-084 adopted 2026-12-04: bleave is now the robot as launched)
_BASE = {"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.15, "LEAVE_RELEASE": False, "BRAKE_LEAVE_S": None}
ay.ARM_SETTINGS.setdefault("bbase", _BASE)
ay.ARM_SETTINGS.setdefault("bleave", dict(_BASE, BRAKE_LEAVE_S=DWELL_S))


def run_task(task: Tuple[str, str, int, str]) -> Dict[str, Any]:
    import start_brake as sbk
    row = ay.run_task(task)
    row["brake_leave_s"] = sbk.BRAKE_LEAVE_S
    return row


def tasks() -> List[Tuple[str, str, int, str]]:
    return ay.tasks("adr084")


def _paired(rows: Sequence[Dict[str, Any]], keep) -> List[Tuple[Dict[str, Any], Dict[str, Any]]]:
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    return [(by[k[:3] + (ARMS[0],)], by[k]) for k in by if k[3] == ARMS[1] and k[:3] + (ARMS[0],) in by and keep(k)]


def report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    rep = ay.report(rows, "adr084")
    b = rep.pop("benefit")
    p_react = mcnemar_one_sided(b["reacting_only_afteryou"], b["reacting_only_base"])
    rep["reacting"] = {"runs": b["reacting_runs"], "only_base": b["reacting_only_base"],
                       "only_leave": b["reacting_only_afteryou"], "p_harm": p_react, "pass": p_react >= ay.ALPHA}
    rep["benefit"] = le.stop_benefit(rows, ARMS, STOP_DROP)
    # re-hold guard: corners and shipped, realistic
    seeds = {sc: set(DESIGN["corner_seeds"]) for sc in ay.CORNERS}
    seeds.update({sc: set(DESIGN["shipped_seeds"]) for sc in ay.SHIPPED})
    nat = _paired(rows, lambda k: k[1] == "realistic" and k[2] in seeds.get(k[0], ()))
    re_ = lambda r: (r.get("reholds") or 0) > 0   # noqa: E731
    ob, oa = sum(1 for x, y in nat if re_(x) and not re_(y)), sum(1 for x, y in nat if re_(y) and not re_(x))
    p_re = mcnemar_one_sided(oa, ob)
    rep["rehold"] = {"runs": (sum(1 for x, _ in nat if re_(x)), sum(1 for _, y in nat if re_(y))), "only_base": ob,
                     "only_leave": oa, "p_harm": p_re, "pass": bool(nat) and p_re >= ay.ALPHA}
    # after-you invariant: never ended "leaving"
    n_ay = sum(((r.get("after_you") or {}).get("reasons") or {}).get("leaving", 0) for r in rows if r["arm"] == ARMS[1])
    rep["after_you_leaving"] = {"ended_leaving": n_ay, "pass": n_ay == 0}
    # close-pass harm per scenario of the corners and shipped sets
    close_harm = []
    for sc in ay.CORNERS + ay.SHIPPED:
        ps = _paired(rows, lambda k, sc=sc: k[0] == sc and k[2] in seeds[sc])
        if not ps:
            continue
        cb, cl = sum(1 for x, _ in ps if close_pass(x)), sum(1 for _, y in ps if close_pass(y))
        rise = 100.0 * (cl - cb) / len(ps)
        close_harm.append({"scenario": sc, "n": len(ps), "close": (cb, cl), "rise_per_100": round(rise, 2),
                           "pass": rise <= ay.PER_100})
    rep["close_harm"] = close_harm
    reasons = {}  # type: Dict[str, int]
    for r in rows:
        if r["arm"] == ARMS[1]:
            for k, v in (r.get("brake_reasons") or {}).items():
                reasons[k] = reasons.get(k, 0) + v
    rep["brake_reasons"] = reasons
    rep["adopt"] = (rep["benefit"]["pass"] and rep["reacting"]["pass"] and rep["safety"]["pass"]
                    and rep["naturalness"]["pass"] and rep["rehold"]["pass"] and rep["after_you_leaving"]["pass"]
                    and all(e["pass"] for e in rep["efficiency"]) and all(h["pass"] for h in rep["harm"])
                    and all(c["pass"] for c in close_harm))
    return rep


def markdown(rep: Dict[str, Any]) -> str:
    yes = lambda v: "pass" if v else "FAIL"   # noqa: E731
    text = le.markdown(rep).replace("ADR-083", TITLE)
    lines = text.splitlines()
    k = next(k for k, line in enumerate(lines) if line.startswith("**Rule"))
    r, a = rep["rehold"], rep["after_you_leaving"]
    bad = [c for c in rep["close_harm"] if not c["pass"]]
    add = ["**Re-hold: %s.** Runs with a hold for a person within 5 s of a hold for them ending, corners and shipped, "
           "realistic: %d -> %d; only with the base %d, only with the release %d (harmful p = %.3g)."
           % (yes(r["pass"]), r["runs"][0], r["runs"][1], r["only_base"], r["only_leave"], r["p_harm"]), "",
           "**After-you untouched: %s.** After-you holds ended \"leaving\": %d." % (yes(a["pass"]), a["ended_leaving"]),
           "", "**Close-pass harm: %s.** Close-pass runs per scenario rise by at most 2 per 100%s." % (
               yes(not bad), "" if not bad else ": " + ", ".join("%s %+.2f" % (c["scenario"], c["rise_per_100"])
                                                                  for c in bad)),
           "", "Start-brake release reasons with the release: %s." % rep["brake_reasons"], ""]
    lines[k:k] = add
    lines[k + len(add)] = "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-084: judge the start brake's release for a person left behind")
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
