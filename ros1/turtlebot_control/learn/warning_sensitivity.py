"""ADR-060's sensitivity to the human response (2026-11-21): the noticing curve of Z and L, each trigger's break-even p,
the cry-wolf comparison (L at p 0.2 against Z at p 0.1, each trigger's blind precision) and the weak reaction. Reads the
warning_check.json files of the main run and the sweeps; numpy only.

    python3 ros1/turtlebot_control/learn/warning_sensitivity.py --root %USERPROFILE%/manoeuvre_rl/warn1
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

GRID = (0.1, 0.2, 0.3, 0.5, 0.7, 1.0)
FULL = {0.1: "sens_full_0.1", 0.2: "sens_full_0.2", 0.3: "sweep_0.3", 0.5: "sens_full_0.5", 0.7: "main",
        1.0: "sweep_1.0"}
WEAK = {0.7: "sens_weak_0.7", 1.0: "sens_weak_1.0"}
CRY_WOLF = {"L": 0.2, "Z": 0.1}      # each trigger's blind precision (20.7 % and 9.5 %), rounded to the grid
PREDICTED_MARGIN = 5                 # fixed before the runs: L at least this many fewer blind contact runs than Z


def index(runs):
    """(m, k, mode) -> {arm: contact (bool)}"""
    out = {}
    for r in runs:
        out.setdefault((r["m"], r["k"], r["mode"]), {})[r["arm"]] = bool(r["contacts"])
    return out


def paired(a, b):
    """Exact McNemar on two {situation: contact} maps over their common situations: (n, a's, b's, only a, only b, p)."""
    from shared_people_check import mcnemar_exact
    keys = sorted(set(a) & set(b))
    x = sum(1 for s in keys if a[s] and not b[s])
    y = sum(1 for s in keys if b[s] and not a[s])
    return {"n": len(keys), "a": sum(a[s] for s in keys), "b": sum(b[s] for s in keys), "only_a": x, "only_b": y,
            "p": mcnemar_exact(x, y)}


def arm(ix, name, mode, keys):
    return {s: ix[s][name] for s in keys if s in ix and name in ix[s] and s[2] == mode}


def break_even(curve):
    """The smallest p on the grid whose McNemar against N is below 0.05 (None if none)."""
    for p in sorted(curve):
        if curve[p]["p"] < 0.05 and curve[p]["b"] < curve[p]["a"]:
            return p
    return None


def analyse(root):
    main = index(json.load(open(os.path.join(root, "main", "warning_check.json"))))
    sweep = {p: index(json.load(open(os.path.join(root, d, "warning_check.json"))))
             for p, d in FULL.items() if d != "main" and os.path.exists(os.path.join(root, d, "warning_check.json"))}
    keys = set(sweep[0.3])                  # the first 200 per class of the main set (the complete sweep of ADR-060)
    full = dict(sweep)
    full[0.7] = main
    out = {"curve": {}, "break_even": {}, "weak": {}}
    for mode in ("blind", "mixed"):
        n = arm(main, "N", mode, keys)
        for a in ("Z", "L"):
            curve = {p: paired(n, arm(full[p], a, mode, keys)) for p in GRID if p in full}
            out["curve"]["%s/%s" % (mode, a)] = curve
            out["break_even"]["%s/%s" % (mode, a)] = break_even(curve)
            for p, d in WEAK.items():
                path = os.path.join(root, d, "warning_check.json")
                if os.path.exists(path):
                    w = index(json.load(open(path)))
                    out["weak"]["%s/%s/%.1f" % (mode, a, p)] = paired(n, arm(w, a, mode, keys))
        for p, d in WEAK.items():
            path = os.path.join(root, d, "warning_check.json")
            if os.path.exists(path):
                w = index(json.load(open(path)))
                out["weak"]["%s/Z_vs_L/%.1f" % (mode, p)] = paired(arm(w, "Z", mode, keys), arm(w, "L", mode, keys))
    if CRY_WOLF["L"] in full and CRY_WOLF["Z"] in full:
        z = arm(full[CRY_WOLF["Z"]], "Z", "blind", keys)
        l_ = arm(full[CRY_WOLF["L"]], "L", "blind", keys)
        c = paired(z, l_)
        out["cry_wolf"] = dict(c, prediction_holds=c["b"] <= c["a"] - PREDICTED_MARGIN)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    a = ap.parse_args()
    out = analyse(a.root)
    with open(os.path.join(a.root, "sensitivity.json"), "w") as f:
        json.dump(out, f, indent=1)
    for key, curve in out["curve"].items():
        print("%-8s N %d | %s | break-even p %s" % (
            key, next(iter(curve.values()))["a"],
            "  ".join("p %.1f: %d (p %.3f)" % (p, c["b"], c["p"]) for p, c in sorted(curve.items())),
            out["break_even"][key]))
    for key, c in sorted(out["weak"].items()):
        print("weak %-16s %d -> %d (only first %d, only second %d, p %.3f)" % (key, c["a"], c["b"], c["only_a"],
                                                                         c["only_b"], c["p"]))
    if "cry_wolf" in out:
        c = out["cry_wolf"]
        print("cry wolf (blind): Z at p 0.1 %d, L at p 0.2 %d (only Z %d, only L %d, p %.3f); prediction L <= Z - %d: %s"
              % (c["a"], c["b"], c["only_a"], c["only_b"], c["p"], PREDICTED_MARGIN, c["prediction_holds"]))


if __name__ == "__main__":
    main()
