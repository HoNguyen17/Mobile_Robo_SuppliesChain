"""ADR-061 re-analysis (2026-11-21), no new runs: the confirmation as a vector of measures with paired 95 % intervals and
the contact non-inferiority bounds; the search's trade-off of hesitancy against contacts; what a model-based pick
(lowest predicted score among points feasible with probability >= 0.95) would have chosen; the Gaussian process along
`turn`, the weight that ended at its bound. Diagnostic only: nothing here is confirmed on 2650-3149 again.

    cd ros1/turtlebot_control
    python3 learn/comfort_review.py --out %USERPROFILE%/manoeuvre_rl/comfort1/search
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))

import comfort_search as cs  # noqa: E402
import guarded_search as gs  # noqa: E402

MEASURES = (("hesitancy score (s)", cs.score), ("stopped (s)", lambda r: r["stopped_s"]),
            ("spin on the spot (s)", lambda r: r["spin_s"]), ("stops", lambda r: r["stops_n"]),
            ("turn reversals", lambda r: r["reversals"]), ("closest gap (m)", gs.gap),
            ("personal-space time (s)", lambda r: r["personal_space_s"]),
            ("jerk RMS", lambda r: r["lin_jerk_rms"]), ("min TTC (s)", lambda r: r["min_ttc_s"]),
            ("time to goal (s)", lambda r: r["t"]))


def vector(hand, pick):
    """Per class and measure: hand mean, pick mean, paired difference and its 95 % interval."""
    out = {}
    for mode in ("blind", "mixed"):
        h = [r for r in hand if r["mode"] == mode]
        p = [r for r in pick if r["mode"] == mode]
        rows = []
        for name, f in MEASURES:
            pairs = [(f(a), f(b)) for a, b in zip(h, p)
                     if f(a) is not None and f(b) is not None and math.isfinite(f(a)) and math.isfinite(f(b))]
            mean, lo, hi = cs.paired_ci([b - a for a, b in pairs])
            rows.append({"measure": name, "n": len(pairs), "hand": float(np.mean([a for a, _ in pairs])),
                         "pick": float(np.mean([b for _, b in pairs])), "diff": mean, "lo": lo, "hi": hi})
        out[mode] = rows
    return out


def safe_repick(evals, limit_c, limit_m, conf=0.95):
    """The model's pick: lowest predicted score among evaluated points whose contact and moving-contact counts are
    within their limits with probability >= conf under their Gaussian processes."""
    x = np.array([e["u"] for e in evals])
    ms, _ = cs.GP(x, [e["score"] for e in evals]).predict(x)
    mc, sc = cs.GP(x, [e["contact_runs"] for e in evals]).predict(x)
    mm, sm = cs.GP(x, [e["moving_runs"] for e in evals]).predict(x)
    pc = cs.prob_at_most(mc, sc, limit_c + 0.5)
    pm = cs.prob_at_most(mm, sm, limit_m + 0.5)
    rows = [{"n": e["n"], "observed": e["score"], "predicted": float(ms[i]), "contacts": e["contact_runs"],
             "pred_contacts": float(mc[i]), "p_feasible": float(pc[i] * pm[i])} for i, e in enumerate(evals)]
    ok = [r for r in rows if r["p_feasible"] >= conf]
    return (min(ok, key=lambda r: r["predicted"]) if ok else None), rows


def turn_slice(evals, at, steps=9):
    """Predicted score and contact runs along `turn` (unit scale), all other weights at `at`."""
    x = np.array([e["u"] for e in evals])
    g_s = cs.GP(x, [e["score"] for e in evals])
    g_c = cs.GP(x, [e["contact_runs"] for e in evals])
    j = cs.NAMES.index("turn")
    out = []
    for t in np.linspace(0.0, 1.0, steps):
        u = np.array(at, float)
        u[j] = t
        ms, ss = g_s.predict(u[None])
        mc, sc = g_c.predict(u[None])
        out.append({"turn": cs.from_unit(u)["turn"], "score": float(ms[0]), "score_sd": float(ss[0]),
                    "contacts": float(mc[0]), "contacts_sd": float(sc[0])})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    evals = cs.read_log(os.path.join(a.out, "search_log.jsonl"))
    runs = json.load(open(os.path.join(a.out, "confirm_runs.json")))
    lim_c, lim_m = evals[0]["contact_runs"] + cs.CONTACT_SLACK, evals[0]["moving_runs"] + cs.MOVING_SLACK
    best, rows = safe_repick(evals, lim_c, lim_m)
    used = cs.pick(evals)
    doc = {"vector": vector(runs["hand"], runs["pick"]),
           "guards": gs.guard_compare(runs["hand"], runs["pick"]),
           "tradeoff": [{"n": e["n"], "score": round(e["score"], 3), "contact_runs": e["contact_runs"],
                         "moving_runs": e["moving_runs"], "feasible": cs.feasible(e, (lim_c, lim_m))} for e in evals],
           "limits": [lim_c, lim_m], "used_pick": used["n"], "model_pick": best,
           "used_pick_model": [r for r in rows if r["n"] == used["n"]][0],
           "turn_slice": turn_slice(evals, used["u"])}
    with open(os.path.join(a.out, "review.json"), "w") as f:
        json.dump(doc, f, indent=1)
    for mode in ("blind", "mixed"):
        print(mode)
        for r in doc["vector"][mode]:
            print("  %-24s hand %7.3f pick %7.3f diff %+7.3f [%+7.3f, %+7.3f]" % (
                r["measure"], r["hand"], r["pick"], r["diff"], r["lo"], r["hi"]))
        for k in ("contact", "moving"):
            g = doc["guards"][mode][k]
            print("  %-24s %d -> %d (only hand %d, only pick %d), difference %+.1f points, upper 95 %% bound %+.1f" % (
                k + " runs", g["hand"], g["pick"], g["only_hand"], g["only_pick"], 100 * g["diff_share"],
                100 * g["upper_share"]))
    print("used pick %d: %s" % (used["n"], doc["used_pick_model"]))
    print("model pick: %s" % best)
    print("feasible points %d of %d" % (sum(t["feasible"] for t in doc["tradeoff"]), len(evals)))
    for t in doc["turn_slice"]:
        print("  turn %6.2f: score %.2f +- %.2f, contacts %.1f +- %.1f" % (
            t["turn"], t["score"], 2 * t["score_sd"], t["contacts"], 2 * t["contacts_sd"]))


if __name__ == "__main__":
    main()
