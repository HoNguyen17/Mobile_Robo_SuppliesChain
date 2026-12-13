"""ADR-063: re-measure a shortlist of ADR-062's tables on fresh situations, pick the one most likely to pass, confirm it
once with powered guardrails (a fixed sequence of tests; every non-inferiority bound one-sided 95 %).

    cd ros1/turtlebot_control
    python3 learn/shortlist_check.py stage2  --search-log <ADR-062 search_log.jsonl> --out <dir> [--jobs 7]
    python3 learn/shortlist_check.py confirm --out <dir> [--jobs 7]     # once, after stage2
    python3 learn/shortlist_check.py all     --search-log <...> --out <dir>

Every arm's runs are saved per table (a second call resumes). Plain numpy; the harness and score come from
comfort_search (ADR-061), the capped closest gap from guarded_search (ADR-062).
"""
import argparse
import json
import math
import multiprocessing
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import comfort_search as cs  # noqa: E402
import guarded_search as gs  # noqa: E402

SHORTLIST = (34, 40, 60, 25, 31, 23)       # ADR-062 search points, fixed from the search data only (36 excluded)
STAGE2_MAPS, CONFIRM_MAPS, PER_MAP = (6000, 6800), (7000, 10200), 1   # 800 and 3200 per class, never used before
MARGINS = {"gap": 0.015, "ps": 0.05, "jerk": 0.05}       # gap in m; personal space and jerk as shares of the hand's
OLD_MARGINS = {"gap": 0.01, "ps": 0.03, "jerk": 0.05}    # ADR-062's, report only
SCREEN = 2.0                 # per-class screen: each class's bound within twice the margin
CONTACT_POINTS = 0.02        # contact-run share at most +2 points per class (upper one-sided bound)
TIME_SHARE = 0.03            # mean time to the goal at most +3 % per class
HESITANCY_BAR = 0.10         # pooled hesitancy at least 10 % lower
FUTILITY = 0.2               # no confirmation if the best predicted chance of passing is below this
Z1, Z2 = 1.645, 1.96         # one-sided 95 % (non-inferiority); two-sided 95 % (superiority, per class)
MODES = ("blind", "mixed")


def _cdf(z):
    return 0.5 * (1.0 + math.erf(z / math.sqrt(2.0)))


def _mean_se(d):
    d = np.asarray(d, float)
    return float(d.mean()), (float(d.std(ddof=1) / math.sqrt(len(d))) if len(d) > 1 else 0.0)


def _pairs(hand, cand, mode=None):
    h = [r for r in hand if mode is None or r["mode"] == mode]
    c = [r for r in cand if mode is None or r["mode"] == mode]
    assert [(r["m"], r["k"], r["mode"]) for r in h] == [(r["m"], r["k"], r["mode"]) for r in c]
    return h, c


def _ps(r):
    return gs._num(r, "personal_space_s")


def _jerk(r):
    return gs._num(r, "lin_jerk_rms")


def guard_z(kind, h, c, margin):
    """Per pair, the exact paired linear statistic that is >= 0 on average when the guardrail holds."""
    if kind == "gap":
        return [gs.gap(b) - gs.gap(a) + margin for a, b in zip(h, c)]
    f = _ps if kind == "ps" else _jerk
    return [(1.0 + margin) * f(a) - f(b) for a, b in zip(h, c)]


def _hit(kind, r):
    return bool(r["contacts"]) if kind == "contact" else (r["contacts_moving"] or 0) > 0


def contact_stats(h, c, kind):
    """Paired difference in the share of runs with a contact (or with a contact while moving): (d, se, b, c)."""
    n = len(h)
    b = sum(1 for x, y in zip(h, c) if _hit(kind, x) and not _hit(kind, y))
    k = sum(1 for x, y in zip(h, c) if _hit(kind, y) and not _hit(kind, x))
    d = (k - b) / n
    se = math.sqrt(max((b + k) - (k - b) ** 2 / n, 0.0)) / n
    return d, se, b, k


def tests(hand, cand, margins=None):
    """Every test of the rule as (step, name, kind, value, se, room, z) with the pass condition
    value - z*se >= room for 'lower' tests and value + z*se <= room for 'upper' tests; see `passes`."""
    margins = margins or MARGINS
    out = []
    for mode in MODES:                                       # step 1: contacts per class
        h, c = _pairs(hand, cand, mode)
        for kind in ("contact", "moving"):
            d, se, _, _ = contact_stats(h, c, kind)
            out.append((1, "%s/%s" % (kind, mode), "upper", d, se, CONTACT_POINTS, Z1))
    h, c = _pairs(hand, cand)                                # step 2: comfort guardrails, pooled, then per class
    for kind in ("gap", "ps", "jerk"):
        m, se = _mean_se(guard_z(kind, h, c, margins[kind]))
        out.append((2, "%s/pooled" % kind, "lower", m, se, 0.0, Z1))
    for mode in MODES:
        hm, cm = _pairs(hand, cand, mode)
        for kind in ("gap", "ps", "jerk"):
            m, se = _mean_se(guard_z(kind, hm, cm, SCREEN * margins[kind]))
            out.append((2, "%s/%s" % (kind, mode), "lower", m, se, 0.0, Z1))
    for mode in MODES:                                       # step 3: time per class (point estimate)
        hm, cm = _pairs(hand, cand, mode)
        m, se = _mean_se([(1.0 + TIME_SHARE) * a["t"] - b["t"] for a, b in zip(hm, cm)])
        out.append((3, "time/%s" % mode, "lower", m, se, 0.0, 0.0))
    hs = np.mean([cs.score(r) for r in h])                    # step 4: hesitancy pooled, then per class
    m, se = _mean_se([cs.score(a) - cs.score(b) for a, b in zip(h, c)])
    out.append((4, "hesitancy/pooled", "lower", m / hs, se / hs, HESITANCY_BAR, 0.0))
    for mode in MODES:
        hm, cm = _pairs(hand, cand, mode)
        m, se = _mean_se([cs.score(a) - cs.score(b) for a, b in zip(hm, cm)])
        out.append((4, "hesitancy/%s" % mode, "lower", m, se, 0.0, Z2))
    return out


def passes(t):
    _, _, side, v, se, room, z = t
    return v - z * se >= room if side == "lower" else v + z * se <= room


def verdict(hand, cand, margins=None):
    """The fixed sequence: steps 1 to 4 in order; adopt only if all pass; claims stop at the first failure."""
    ts = tests(hand, cand, margins)
    steps = {}
    for t in ts:
        steps.setdefault(t[0], []).append({"name": t[1], "value": t[3], "se": t[4], "room": t[5], "z": t[6],
                                           "pass": passes(t)})
    failed = next((s for s in sorted(steps) if not all(x["pass"] for x in steps[s])), None)
    return {"adopt": failed is None, "failed_at": failed, "steps": steps}


def predicted_pass(hand, cand, n_confirm):
    """The chance of passing every test at the confirmation size (per class), from these runs only:
    each test passes with Phi(+-(value - room) - z*s3) / sqrt(s2^2 + s3^2)), s3 = s2 * sqrt(n_here / n_confirm)."""
    n_here = sum(1 for r in hand if r["mode"] == MODES[0])
    k = math.sqrt(n_here / float(n_confirm))
    p, parts = 1.0, {}
    for t in tests(hand, cand):
        _, name, side, v, s2, room, z = t
        s3 = s2 * k
        s = math.sqrt(s2 * s2 + s3 * s3)
        lead = (v - room) if side == "lower" else (room - v)
        q = (1.0 if lead - z * s3 >= 0 else 0.0) if s == 0 else _cdf((lead - z * s3) / s)
        parts[name] = q
        p *= q
    return p, parts


def choose(cands):
    """cands: [(name, predicted chance, pooled hesitancy reduction)]. The highest chance, ties to the lower
    hesitancy; None if the best chance is below FUTILITY."""
    if not cands:
        return None
    best = max(cands, key=lambda x: (x[1], x[2]))
    return best if best[1] >= FUTILITY else None


def report(hand, cand):
    """Report only: the paired guardrail differences (cm and %), against both margin sets, and extras."""
    out = {}
    for mode in MODES + ("pooled",):
        h, c = _pairs(hand, cand, None if mode == "pooled" else mode)
        g, gse = _mean_se([gs.gap(b) - gs.gap(a) for a, b in zip(h, c)])
        hp, hj = np.mean([_ps(r) for r in h]), np.mean([_jerk(r) for r in h])
        p, pse = _mean_se([_ps(b) - _ps(a) for a, b in zip(h, c)])
        j, jse = _mean_se([_jerk(b) - _jerk(a) for a, b in zip(h, c)])
        ttc = [[r["min_ttc_s"] for r in x if r.get("min_ttc_s") is not None and math.isfinite(r["min_ttc_s"])]
               for x in (h, c)]
        out[mode] = {"gap_cm": [100 * g, 100 * gse], "ps_pct": [100 * p / hp, 100 * pse / hp],
                     "jerk_pct": [100 * j / hj, 100 * jse / hj],
                     "score": [float(np.mean([cs.score(r) for r in h])), float(np.mean([cs.score(r) for r in c]))],
                     "contact_runs": [sum(1 for r in x if r["contacts"]) for x in (h, c)],
                     "gap_under_0.2m": [sum(1 for r in x if gs.gap(r) < 0.2) for x in (h, c)],
                     "median_min_ttc_s": [float(np.median(v)) if v else None for v in ttc]}
    return out


# ---------------- running ----------------
def _arm(pool, out, name, table, sits):
    path = os.path.join(out, "runs_%s.json" % name)
    if os.path.exists(path):
        return json.load(open(path))
    t0 = time.time()
    runs = cs.evaluate(pool, table, sits, tag=name)
    with open(path, "w") as f:
        json.dump({"table": table, "runs": runs}, f)
    print("%s %s done (%.0f s)" % (time.strftime("%H:%M"), name, time.time() - t0), flush=True)
    return {"table": table, "runs": runs}


def shortlist_tables(search_log):
    evals = {e["n"]: e for e in cs.read_log(search_log)}
    return {"p%d" % n: {"table": evals[n]["table"], "search_score": evals[n]["score"],
                        "search_reduction": 1.0 - evals[n]["score"] / evals[0]["score"]} for n in SHORTLIST}


def stage2(a):
    out = os.path.join(a.out, "stage2")
    os.makedirs(out, exist_ok=True)
    tables = shortlist_tables(a.search_log)
    sits = cs.situations(STAGE2_MAPS, PER_MAP)
    with multiprocessing.Pool(a.jobs, maxtasksperchild=cs.MAX_TASKS) as pool:
        hand = _arm(pool, out, "hand", dict(gs.HAND), sits)["runs"]
        res = {name: _arm(pool, out, name, v["table"], sits)["runs"] for name, v in tables.items()}
    n3 = (CONFIRM_MAPS[1] - CONFIRM_MAPS[0]) * PER_MAP
    rows, cands = {}, []
    for name, runs in res.items():
        p, parts = predicted_pass(hand, runs, n3)
        red = [t for t in tests(hand, runs) if t[1] == "hesitancy/pooled"][0][3]
        rows[name] = {"predicted_pass": p, "parts": parts, "stage2_reduction": red,
                      "search_reduction": tables[name]["search_reduction"], "table": tables[name]["table"],
                      "report": report(hand, runs), "verdict_at_stage2": verdict(hand, runs)["failed_at"]}
        cands.append((name, p, red))
        print("%s: predicted pass %.3f | hesitancy %.1f %% (search %.1f %%) | gap %+.2f cm ps %+.1f %% jerk %+.1f %%"
              % (name, p, 100 * red, 100 * tables[name]["search_reduction"], rows[name]["report"]["pooled"]["gap_cm"][0],
                 rows[name]["report"]["pooled"]["ps_pct"][0], rows[name]["report"]["pooled"]["jerk_pct"][0]),
              flush=True)
    best = choose(cands)
    doc = {"pick": best and best[0], "futile": best is None, "candidates": rows,
           "best_chance": max(c[1] for c in cands)}
    with open(os.path.join(a.out, "stage2.json"), "w") as f:
        json.dump(doc, f, indent=1)
    print("pick: %s (best predicted chance %.3f)" % (doc["pick"], doc["best_chance"]), flush=True)
    return doc


def confirm(a):
    s2 = json.load(open(os.path.join(a.out, "stage2.json")))
    if s2["futile"]:
        doc = {"pick": None, "skipped": "futility: best predicted chance %.3f < %.1f" % (s2["best_chance"], FUTILITY)}
    else:
        name = s2["pick"]
        out = os.path.join(a.out, "confirm")
        os.makedirs(out, exist_ok=True)
        sits = cs.situations(CONFIRM_MAPS, PER_MAP)
        t0 = time.time()
        with multiprocessing.Pool(a.jobs, maxtasksperchild=cs.MAX_TASKS) as pool:
            hand = _arm(pool, out, "hand", dict(gs.HAND), sits)["runs"]
            mine = _arm(pool, out, name, s2["candidates"][name]["table"], sits)["runs"]
        v = verdict(hand, mine)
        c = s2["candidates"][name]
        doc = {"pick": name, "table": c["table"], "verdict": v, "verdict_old_margins": verdict(hand, mine, OLD_MARGINS),
               "report": report(hand, mine), "compare": cs.compare(hand, mine),
               "reduction": {"search": c["search_reduction"], "stage2": c["stage2_reduction"],
                             "confirmation": [t for t in tests(hand, mine) if t[1] == "hesitancy/pooled"][0][3]},
               "seconds": round(time.time() - t0)}
    with open(os.path.join(a.out, "confirm.json"), "w") as f:
        json.dump(doc, f, indent=1)
    print(json.dumps({k: doc[k] for k in doc if k not in ("compare",)}, indent=1), flush=True)
    return doc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("stage2", "confirm", "all"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--search-log", default=None)
    ap.add_argument("--jobs", type=int, default=7)
    a = ap.parse_args()
    if a.what in ("stage2", "all"):
        assert a.search_log, "--search-log is required"
        stage2(a)
    if a.what in ("confirm", "all"):
        confirm(a)


if __name__ == "__main__":
    main()
