"""ADR-062: guarded comfort tuning of the manoeuvre planner's weight table.

ADR-061's search with guardrails: the hesitancy score (ADR-061's score) is the objective; the closest gap to a person,
the time inside a person's personal space and the jerk are constraints relative to the hand weights on the same
situations, like contacts. The pick is made by the model, among points whose guardrails hold at the one-sided 95 %
bound, not by the best noisy observation. Plain numpy; the Gaussian process, the harness and the score come from
comfort_search (ADR-061). Every evaluation is appended to a log, so a second call continues where the first stopped.

    cd ros1/turtlebot_control
    python3 learn/guarded_search.py search --out <dir> [--max-evals 61] [--until "2026-11-21 21:30"] [--jobs 7]
    python3 learn/guarded_search.py pick --out <dir>               # the model's pick and the trade-off of all points
    python3 learn/guarded_search.py confirm --out <dir> [--jobs 7]   # once: pick vs hand weights on 4000-5599
"""
import argparse
import datetime
import json
import math
import multiprocessing
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))

import comfort_search as cs  # noqa: E402

BOUNDS = dict(cs.BOUNDS, turn=(0.1, 32.0))       # ADR-061's pick ended at turn's upper bound (8): widened
NAMES = cs.NAMES
HAND = dict(cs.HAND)
SEARCH_MAPS, SEARCH_PER_MAP = cs.SEARCH_MAPS, cs.SEARCH_PER_MAP      # 200 per class on 1000-1099, as ADR-061
CONFIRM_MAPS, CONFIRM_PER_MAP = (4000, 5600), 1                      # 1600 per class, never used before
N_INIT, MAX_EVALS, SEED = 10, 61, 62
GAP_CAP_M = 2.0                  # a closest gap beyond this is "nobody near" (and an unseen person is no gap at all)
GAP_MARGIN_M = 0.01              # the closest gap may be at most 1 cm smaller
PS_SHARE, JERK_SHARE = 0.03, 0.05  # personal-space time at most +3 %, jerk at most +5 % of the hand weights'
CONTACT_SLACK = MOVING_SLACK = 4   # of 400, as ADR-061
Z1, Z2 = 1.645, 1.96             # one-sided and two-sided 95 %
GUARDS = ("c_gap", "c_ps", "c_jerk", "c_contact", "c_moving")   # each feasible at <= 0


def to_unit(table):
    return np.array([(math.log(table[n]) - math.log(BOUNDS[n][0])) / (math.log(BOUNDS[n][1]) - math.log(BOUNDS[n][0]))
                     for n in NAMES])


def from_unit(u):
    u = np.clip(np.asarray(u, float), 0.0, 1.0)
    return {n: float(math.exp(math.log(BOUNDS[n][0]) + x * (math.log(BOUNDS[n][1]) - math.log(BOUNDS[n][0]))))
            for n, x in zip(NAMES, u)}


def gap(r):
    """The run's closest gap to a person (edge to edge), capped; no person ever near counts as the cap."""
    g = r.get("gap")
    if g is None or not math.isfinite(g):
        return GAP_CAP_M
    return min(float(g), GAP_CAP_M)


def _num(r, key):
    v = r.get(key)
    return float(v) if v is not None and math.isfinite(v) else 0.0


def _mean_se(d):
    d = np.asarray(d, float)
    return float(d.mean()), (float(d.std(ddof=1) / math.sqrt(len(d))) if len(d) > 1 else 0.0)


def _check_pairs(runs, hand_runs):
    assert [(r["m"], r["k"], r["mode"]) for r in runs] == [(r["m"], r["k"], r["mode"]) for r in hand_runs]


def guard_values(runs, hand_runs):
    """The guardrails of one table against the hand weights on the same situations (search set). c_* <= 0 is
    feasible; `confident` says whether the gap, personal-space and jerk guardrails hold at the one-sided 95 % bound."""
    _check_pairs(runs, hand_runs)
    g, gse = _mean_se([gap(b) - gap(a) for a, b in zip(hand_runs, runs)])
    p, pse = _mean_se([_num(b, "personal_space_s") - _num(a, "personal_space_s") for a, b in zip(hand_runs, runs)])
    j, jse = _mean_se([_num(b, "lin_jerk_rms") - _num(a, "lin_jerk_rms") for a, b in zip(hand_runs, runs)])
    hand_ps = float(np.mean([_num(a, "personal_space_s") for a in hand_runs]))
    hand_jerk = float(np.mean([_num(a, "lin_jerk_rms") for a in hand_runs]))
    ps_lim, jerk_lim = PS_SHARE * hand_ps, JERK_SHARE * hand_jerk
    contacts = sum(1 for r in runs if r["contacts"])
    moving = sum(1 for r in runs if (r["contacts_moving"] or 0) > 0)
    hc = sum(1 for r in hand_runs if r["contacts"])
    hm = sum(1 for r in hand_runs if (r["contacts_moving"] or 0) > 0)
    return {"d_gap": g, "d_gap_se": gse, "d_ps": p, "d_ps_se": pse, "d_jerk": j, "d_jerk_se": jse,
            "hand_ps": hand_ps, "hand_jerk": hand_jerk,
            "gap_mean": float(np.mean([gap(r) for r in runs])),
            "ps_mean": float(np.mean([_num(r, "personal_space_s") for r in runs])),
            "jerk_mean": float(np.mean([_num(r, "lin_jerk_rms") for r in runs])),
            "c_gap": -g - GAP_MARGIN_M, "c_ps": p - ps_lim, "c_jerk": j - jerk_lim,
            "c_contact": contacts - (hc + CONTACT_SLACK), "c_moving": moving - (hm + MOVING_SLACK),
            "confident": bool(g - Z1 * gse >= -GAP_MARGIN_M and p + Z1 * pse <= ps_lim and j + Z1 * jse <= jerk_lim)}


def observed_feasible(e):
    return all(e[c] <= 0 for c in GUARDS)


def propose(evals, rng, n_random=4000, n_local=1000):
    """The next point: expected improvement of the hesitancy score x the chance that every guardrail holds (one
    Gaussian process each), over random points and small steps around the best observed-feasible point."""
    x = np.array([e["u"] for e in evals])
    gs = cs.GP(x, [e["score"] for e in evals])
    ok = [e for e in evals if observed_feasible(e)]
    best = min(ok, key=lambda e: e["score"]) if ok else min(evals, key=lambda e: e["score"])
    cand = np.vstack([rng.random_sample((n_random, x.shape[1])),
                      np.clip(np.asarray(best["u"]) + 0.08 * rng.standard_normal((n_local, x.shape[1])), 0.0, 1.0)])
    m, s = gs.predict(cand)
    a = cs.expected_improvement(m, s, best["score"])
    for c in GUARDS:
        gc = cs.GP(x, [e[c] for e in evals])
        mc, sc = gc.predict(cand)
        a = a * cs.prob_at_most(mc, sc, 0.5 if c in ("c_contact", "c_moving") else 0.0)
    return cand[int(np.argmax(a))]


def pick(evals):
    """ADR-062's pick: among points whose gap, personal-space and jerk guardrails hold at the one-sided 95 % bound and
    whose contact counts hold at the Gaussian process's prediction, the lowest predicted hesitancy score. Returns
    (the evaluation, its predictions) or (None, None) if no point qualifies."""
    x = np.array([e["u"] for e in evals])
    ms, _ = cs.GP(x, [e["score"] for e in evals]).predict(x)
    mc, _ = cs.GP(x, [e["c_contact"] for e in evals]).predict(x)
    mm, _ = cs.GP(x, [e["c_moving"] for e in evals]).predict(x)
    ok = [i for i, e in enumerate(evals) if e["confident"] and mc[i] <= 0.0 and mm[i] <= 0.0]
    if not ok:
        return None, None
    i = min(ok, key=lambda j: ms[j])
    return evals[i], {"score": float(ms[i]), "c_contact": float(mc[i]), "c_moving": float(mm[i]),
                      "eligible": len(ok)}


def tradeoff(evals):
    """Every evaluated point: hesitancy score against clearance and contacts (report only)."""
    return [{"n": e["n"], "score": round(e["score"], 3), "d_gap_cm": round(100 * e["d_gap"], 2),
             "d_ps_pct": round(100 * e["d_ps"] / max(e["hand_ps"], 1e-9), 1),
             "d_jerk_pct": round(100 * e["d_jerk"] / max(e["hand_jerk"], 1e-9), 1),
             "contact_runs": e["contact_runs"], "moving_runs": e["moving_runs"],
             "observed_feasible": observed_feasible(e), "confident": e["confident"]} for e in evals]


def plan_points(rng):
    return [to_unit(HAND)] + list(cs.latin_hypercube(N_INIT, len(NAMES), rng))


def search(a):
    os.makedirs(a.out, exist_ok=True)
    log = os.path.join(a.out, "search_log.jsonl")
    hand_path = os.path.join(a.out, "hand_runs.json")
    evals = cs.read_log(log)
    fixed = plan_points(np.random.RandomState(SEED))
    sits = cs.situations(SEARCH_MAPS, SEARCH_PER_MAP)
    hand_runs = json.load(open(hand_path)) if (evals and os.path.exists(hand_path)) else None
    until = datetime.datetime.strptime(a.until, "%Y-%m-%d %H:%M").timestamp() if a.until else None
    with multiprocessing.Pool(a.jobs, maxtasksperchild=cs.MAX_TASKS) as pool:
        while len(evals) < a.max_evals:
            if until is not None and time.time() >= until:
                print("stopped at the time limit after %d points" % len(evals), flush=True)
                break
            n = len(evals)
            u = fixed[n] if n < len(fixed) else propose(evals, np.random.RandomState(SEED * 1000 + n))
            table = dict(HAND) if n == 0 else from_unit(u)
            t0 = time.time()
            runs = cs.evaluate(pool, table, sits, tag="g%d" % n)
            if n == 0:
                hand_runs = runs
                with open(hand_path, "w") as f:
                    json.dump(runs, f)
            e = dict(cs.sums(runs), **guard_values(runs, hand_runs))
            e.update(n=n, u=[float(v) for v in to_unit(table)], table=table, seconds=round(time.time() - t0))
            evals.append(e)
            with open(log, "a") as f:
                f.write(json.dumps(e) + "\n")
            print("%s point %d: score %.3f contacts %d moving %d | gap %+.1f cm ps %+.1f %% jerk %+.1f %% %s%s"
                  % (time.strftime("%H:%M"), n, e["score"], e["contact_runs"], e["moving_runs"], 100 * e["d_gap"],
                     100 * e["d_ps"] / max(e["hand_ps"], 1e-9), 100 * e["d_jerk"] / max(e["hand_jerk"], 1e-9),
                     "ok" if observed_feasible(e) else "INFEASIBLE", " (confident)" if e["confident"] else ""),
                  flush=True)


# ---------------- the confirmation and the rule ----------------
def guard_compare(hand_runs, pick_runs):
    """Per class: the paired guardrail differences with their 95 % intervals and the contact non-inferiority bounds."""
    out = {}
    for mode in ("blind", "mixed"):
        h = [r for r in hand_runs if r["mode"] == mode]
        p = [r for r in pick_runs if r["mode"] == mode]
        _check_pairs(p, h)
        n = len(h)
        row = {}
        for key, f in (("gap", gap), ("ps", lambda r: _num(r, "personal_space_s")),
                       ("jerk", lambda r: _num(r, "lin_jerk_rms"))):
            mean, se = _mean_se([f(b) - f(a) for a, b in zip(h, p)])
            row[key] = {"hand": float(np.mean([f(r) for r in h])), "pick": float(np.mean([f(r) for r in p])),
                        "diff": mean, "lo": mean - Z2 * se, "hi": mean + Z2 * se}
        for key, hit in (("contact", lambda r: bool(r["contacts"])),
                         ("moving", lambda r: (r["contacts_moving"] or 0) > 0)):
            b = sum(1 for x, y in zip(h, p) if hit(x) and not hit(y))      # only the hand weights
            c = sum(1 for x, y in zip(h, p) if hit(y) and not hit(x))      # only the pick
            d = (c - b) / n
            se = math.sqrt(max((b + c) - (c - b) ** 2 / n, 0.0)) / n
            row[key] = {"hand": sum(1 for x in h if hit(x)), "pick": sum(1 for y in p if hit(y)), "only_hand": b,
                        "only_pick": c, "diff_share": d, "upper_share": d + Z1 * se}
        out[mode] = row
    return out


def verdict(out, guards, search_reduction):
    """The five bars of ADR-062."""
    c = [out[m] for m in ("blind", "mixed")]
    g = [guards[m] for m in ("blind", "mixed")]
    bars = {
        "bar1_hesitancy": out["pooled_reduction"] >= 0.10 and all(r["diff_hi"] < 0.0 for r in c),
        "bar2_clearance": all(r["gap"]["lo"] >= -GAP_MARGIN_M and r["ps"]["hi"] <= PS_SHARE * r["ps"]["hand"] and
                              r["jerk"]["hi"] <= JERK_SHARE * r["jerk"]["hand"] for r in g),
        "bar3_contacts": all(r["contact"]["upper_share"] <= 0.02 and r["moving"]["upper_share"] <= 0.02 for r in g),
        "bar4_time": all(r["t_pick"] <= 1.03 * r["t_hand"] for r in c),
        "bar5_not_overfit": out["pooled_reduction"] >= 0.5 * search_reduction,
    }
    return {"adopt": all(bars.values()), "bars": bars, "search_reduction": search_reduction,
            "held_out_reduction": out["pooled_reduction"]}


def confirm(a):
    evals = cs.read_log(os.path.join(a.out, "search_log.jsonl"))
    p, pred = pick(evals)
    if p is None or p["n"] == 0:
        doc = {"pick": None if p is None else 0, "verdict": {"adopt": False, "why": "no point beats the hand weights "
                                                             "with its guardrails held"}}
        with open(os.path.join(a.out, "confirm.json"), "w") as f:
            json.dump(doc, f, indent=1)
        print(json.dumps(doc, indent=1))
        return
    search_reduction = 1.0 - p["score"] / evals[0]["score"]
    sits = cs.situations(CONFIRM_MAPS, CONFIRM_PER_MAP)
    t0 = time.time()
    with multiprocessing.Pool(a.jobs, maxtasksperchild=cs.MAX_TASKS) as pool:
        hand = cs.evaluate(pool, dict(HAND), sits, tag="hand")
        print("hand weights done (%.0f s)" % (time.time() - t0), flush=True)
        mine = cs.evaluate(pool, p["table"], sits, tag="pick")
    with open(os.path.join(a.out, "confirm_runs.json"), "w") as f:
        json.dump({"hand": hand, "pick": mine}, f)
    out = cs.compare(hand, mine)
    guards = guard_compare(hand, mine)
    v = verdict(out, guards, search_reduction)
    doc = {"pick": p["n"], "table": p["table"], "hand": HAND, "predicted": pred,
           "search_score": [evals[0]["score"], p["score"]], "compare": out, "guards": guards, "verdict": v,
           "seconds": round(time.time() - t0)}
    with open(os.path.join(a.out, "confirm.json"), "w") as f:
        json.dump(doc, f, indent=1)
    print(json.dumps(doc, indent=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("search", "pick", "confirm"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-evals", type=int, default=MAX_EVALS)
    ap.add_argument("--until", default=None)
    ap.add_argument("--jobs", type=int, default=7)
    a = ap.parse_args()
    if a.what == "search":
        search(a)
    elif a.what == "pick":
        evals = cs.read_log(os.path.join(a.out, "search_log.jsonl"))
        p, pred = pick(evals)
        print(json.dumps({"pick": p and p["n"], "observed_score": p and p["score"], "predicted": pred,
                          "hand_score": evals[0]["score"], "table": p and p["table"],
                          "tradeoff": tradeoff(evals)}, indent=1))
    else:
        confirm(a)


if __name__ == "__main__":
    main()
