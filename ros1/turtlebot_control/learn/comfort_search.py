"""ADR-061: learned comfort tuning of the manoeuvre planner's weight table by Bayesian optimisation.

Every candidate table is driven on the same situations (common random numbers); the score is comfort only (seconds of
awkward motion per run); contacts are a separate constraint, modelled by their own Gaussian processes (expected
improvement x the chance of being feasible). Plain numpy (WSL has no pip). Every evaluation is appended to a log, so a
second call continues where the first stopped.

    cd ros1/turtlebot_control
    python3 learn/comfort_search.py search --out <dir> [--max-evals 61] [--until "2026-11-21 07:30"] [--jobs 7]
    python3 learn/comfort_search.py pick --out <dir>              # the feasible point with the lowest score
    python3 learn/comfort_search.py confirm --out <dir> [--jobs 7]  # once: pick vs hand weights on 2650-3149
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
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))

# the tuned weights and their ranges (log scale); everything else in the table, and the safety layer, stays as it is
BOUNDS = {"time": (0.5, 4.0), "lateral": (0.25, 6.0), "left": (0.1, 8.0), "turn": (0.1, 8.0), "switch": (0.25, 6.0),
          "side": (2.5, 40.0), "restart": (0.25, 6.0), "comfort": (12.5, 50.0)}
NAMES = tuple(BOUNDS)
HAND = {"time": 1.0, "lateral": 1.5, "left": 0.5, "turn": 0.5, "switch": 1.5, "side": 10.0, "restart": 1.0,
        "comfort": 25.0}
SEARCH_MAPS, SEARCH_PER_MAP = (1000, 1100), 2      # 200 situations per class
CONFIRM_MAPS, CONFIRM_PER_MAP = (2650, 3150), 1    # 500 per class, never used before
N_INIT, MAX_EVALS = 10, 61
CONTACT_SLACK, MOVING_SLACK = 4, 4                 # feasible in the search: at most the hand weights' + these (of 400)
SEED = 61
MAX_TASKS = 10
STOP_S, REVERSAL_S, LEFT_S = 0.5, 0.5, 2.0         # the score's prices, seconds
KEEP = ("ok", "t", "contacts", "contacts_moving", "avoidable_moving", "stopped_s", "stops_n", "spin_s", "reversals",
        "lin_jerk_rms", "personal_space_s", "min_ttc_s", "headon_n", "headon_keep_right", "gap")


# ---------------- the score and the table ----------------
def score(r):
    """Seconds of awkward motion in one run: stopped + spinning + 0.5 s per stop and per turn reversal + 2 s per
    head-on meeting passed on the left."""
    left = (r.get("headon_n") or 0) - (r.get("headon_keep_right") or 0)
    return (r["stopped_s"] + r["spin_s"] + STOP_S * (r["stops_n"] + r["reversals"]) + LEFT_S * left)


def to_unit(table):
    """Weights -> [0, 1]^8 on a log scale."""
    return np.array([(math.log(table[n]) - math.log(BOUNDS[n][0])) / (math.log(BOUNDS[n][1]) - math.log(BOUNDS[n][0]))
                     for n in NAMES])


def from_unit(u):
    u = np.clip(np.asarray(u, float), 0.0, 1.0)
    return {n: float(math.exp(math.log(BOUNDS[n][0]) + x * (math.log(BOUNDS[n][1]) - math.log(BOUNDS[n][0]))))
            for n, x in zip(NAMES, u)}


def latin_hypercube(n, d, rng):
    """n points in [0, 1]^d, one in each of n strata per dimension."""
    out = np.empty((n, d))
    for j in range(d):
        out[:, j] = (rng.permutation(n) + rng.random_sample(n)) / n
    return out


# ---------------- the Gaussian process ----------------
def matern52(a, b, ls):
    d = np.sqrt(np.maximum(((a[:, None, :] - b[None, :, :]) ** 2).sum(-1), 0.0)) / ls
    return (1.0 + math.sqrt(5.0) * d + 5.0 / 3.0 * d * d) * np.exp(-math.sqrt(5.0) * d)


class GP:
    """A Gaussian process on standardised targets, Matérn 5/2, one length scale and a noise share chosen on a grid by
    marginal likelihood."""
    LS = (0.1, 0.15, 0.2, 0.3, 0.45, 0.7, 1.0, 1.5, 2.5)
    NOISE = (1e-6, 1e-3, 1e-2, 0.05, 0.15, 0.4)

    def __init__(self, x, y):
        self.x = np.asarray(x, float)
        y = np.asarray(y, float)
        self.mu, self.sd = float(y.mean()), float(y.std()) or 1.0
        z = (y - self.mu) / self.sd
        best = None
        for ls in self.LS:
            k0 = matern52(self.x, self.x, ls)
            for nz in self.NOISE:
                k = k0 + nz * np.eye(len(z))
                try:
                    c = np.linalg.cholesky(k)
                except np.linalg.LinAlgError:
                    continue
                al = np.linalg.solve(c.T, np.linalg.solve(c, z))
                ll = -0.5 * z @ al - np.log(np.diag(c)).sum()
                if best is None or ll > best[0]:
                    best = (ll, ls, nz, c, al)
        _ll, self.ls, self.noise, self.c, self.al = best

    def predict(self, xs):
        """Mean and standard deviation, in the target's units."""
        ks = matern52(np.asarray(xs, float), self.x, self.ls)
        m = ks @ self.al
        v = np.linalg.solve(self.c, ks.T)
        var = np.maximum(1.0 - (v * v).sum(0), 1e-12)
        return self.mu + self.sd * m, self.sd * np.sqrt(var)


def _phi(z):
    return np.exp(-0.5 * z * z) / math.sqrt(2.0 * math.pi)


def _cdf(z):
    return 0.5 * (1.0 + np.vectorize(math.erf)(z / math.sqrt(2.0)))


def expected_improvement(m, s, best):
    """For minimising."""
    z = (best - m) / s
    return (best - m) * _cdf(z) + s * _phi(z)


def prob_at_most(m, s, limit):
    return _cdf((limit - m) / s)


def propose(evals, limits, rng, n_random=4000, n_local=1000):
    """The next point: the most expected improvement x the chance that both contact counts stay within their limits,
    over random points and small steps around the best feasible point so far. evals: dicts with 'u', 'score',
    'contact_runs', 'moving_runs'."""
    x = np.array([e["u"] for e in evals])
    gs = GP(x, [e["score"] for e in evals])
    gc = GP(x, [e["contact_runs"] for e in evals])
    gm = GP(x, [e["moving_runs"] for e in evals])
    ok = [e for e in evals if feasible(e, limits)]
    best = min(ok, key=lambda e: e["score"]) if ok else min(evals, key=lambda e: e["score"])
    cand = np.vstack([rng.random_sample((n_random, x.shape[1])),
                      np.clip(np.asarray(best["u"]) + 0.08 * rng.standard_normal((n_local, x.shape[1])), 0.0, 1.0)])
    m, s = gs.predict(cand)
    a = expected_improvement(m, s, best["score"])
    mc, sc = gc.predict(cand)
    mm, sm = gm.predict(cand)
    a = a * prob_at_most(mc, sc, limits[0] + 0.5) * prob_at_most(mm, sm, limits[1] + 0.5)
    return cand[int(np.argmax(a))]


def feasible(e, limits):
    return e["contact_runs"] <= limits[0] and e["moving_runs"] <= limits[1]


# ---------------- driving ----------------
def drive(job):
    import benchmark_v2 as bv
    tag, m, k, mode, weights = job
    r = bv.one(("train", m, k, mode, "manoeuvre", weights))
    out = {key: r.get(key) for key in KEEP}
    out.update(tag=tag, m=m, k=k, mode=mode)
    return out


def situations(maps, per_map):
    return [(m, k, mode) for mode in ("blind", "mixed") for m in range(*maps) for k in range(per_map)]


def evaluate(pool, table, sits, tag="x"):
    """The runs of one table on these situations, in the order of `sits`."""
    jobs = [(tag, m, k, mode, dict(HAND, **table)) for m, k, mode in sits]
    res = {(r["m"], r["k"], r["mode"]): r for r in pool.imap_unordered(drive, jobs, chunksize=1)}
    return [res[s] for s in sits]


def sums(runs):
    """Score (pooled mean), per class, contact runs, runs with a contact while moving, mean time."""
    out = {"score": float(np.mean([score(r) for r in runs])),
           "contact_runs": sum(1 for r in runs if r["contacts"]),
           "moving_runs": sum(1 for r in runs if (r["contacts_moving"] or 0) > 0)}
    for mode in ("blind", "mixed"):
        rs = [r for r in runs if r["mode"] == mode]
        out[mode] = {"score": float(np.mean([score(r) for r in rs])), "t": float(np.mean([r["t"] for r in rs])),
                     "contact_runs": sum(1 for r in rs if r["contacts"])}
    return out


def read_log(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def plan_points(rng):
    """The hand weights, then N_INIT Latin hypercube points (fixed by the seed, so a resumed search makes the same)."""
    return [to_unit(HAND)] + list(latin_hypercube(N_INIT, len(NAMES), rng))


def search(a):
    os.makedirs(a.out, exist_ok=True)
    log = os.path.join(a.out, "search_log.jsonl")
    evals = read_log(log)
    rng = np.random.RandomState(SEED)
    fixed = plan_points(rng)
    sits = situations(SEARCH_MAPS, SEARCH_PER_MAP)
    until = datetime.datetime.strptime(a.until, "%Y-%m-%d %H:%M").timestamp() if a.until else None
    with multiprocessing.Pool(a.jobs, maxtasksperchild=MAX_TASKS) as pool:
        while len(evals) < a.max_evals:
            if until is not None and time.time() >= until:
                print("stopped at the time limit after %d points" % len(evals), flush=True)
                break
            n = len(evals)
            if n < len(fixed):
                u = fixed[n]
            else:
                limits = (evals[0]["contact_runs"] + CONTACT_SLACK, evals[0]["moving_runs"] + MOVING_SLACK)
                rng_n = np.random.RandomState(SEED * 1000 + n)    # each proposal seeded by its index (resumable)
                u = propose(evals, limits, rng_n)
            t0 = time.time()
            table = from_unit(u) if n else dict(HAND)
            runs = evaluate(pool, table, sits, tag="p%d" % n)
            e = dict(sums(runs), n=n, u=[float(v) for v in (to_unit(table) if n == 0 else u)], table=table,
                     seconds=round(time.time() - t0))
            evals.append(e)
            with open(log, "a") as f:
                f.write(json.dumps(e) + "\n")
            lim = (evals[0]["contact_runs"] + CONTACT_SLACK, evals[0]["moving_runs"] + MOVING_SLACK)
            ok = [x for x in evals if feasible(x, lim)]
            bst = min(ok, key=lambda x: x["score"]) if ok else None
            print("%s point %d: score %.3f (blind %.3f, mixed %.3f) contact runs %d moving %d %s | best feasible %s"
                  % (time.strftime("%H:%M"), n, e["score"], e["blind"]["score"], e["mixed"]["score"], e["contact_runs"],
                     e["moving_runs"], "ok" if feasible(e, lim) else "INFEASIBLE",
                     "%d (%.3f)" % (bst["n"], bst["score"]) if bst else "-"), flush=True)


def pick(evals):
    """The feasible point with the lowest score on the search set (never the hand weights' own entry unless it wins)."""
    lim = (evals[0]["contact_runs"] + CONTACT_SLACK, evals[0]["moving_runs"] + MOVING_SLACK)
    ok = [e for e in evals if feasible(e, lim)]
    return min(ok, key=lambda e: e["score"])


# ---------------- the confirmation and the rule ----------------
def paired_ci(d):
    d = np.asarray(d, float)
    se = d.std(ddof=1) / math.sqrt(len(d))
    return float(d.mean()), float(d.mean() - 1.96 * se), float(d.mean() + 1.96 * se)


def compare(hand_runs, pick_runs):
    """Per class: the paired score difference with its 95 % interval, contact runs, McNemar, moving runs, time."""
    from shared_people_check import mcnemar_exact
    out = {}
    for mode in ("blind", "mixed"):
        h = [r for r in hand_runs if r["mode"] == mode]
        p = [r for r in pick_runs if r["mode"] == mode]
        assert [(r["m"], r["k"]) for r in h] == [(r["m"], r["k"]) for r in p]
        mean, lo, hi = paired_ci([score(b) - score(a) for a, b in zip(h, p)])
        only_h = sum(1 for a, b in zip(h, p) if a["contacts"] and not b["contacts"])
        only_p = sum(1 for a, b in zip(h, p) if b["contacts"] and not a["contacts"])
        row = {"situations": len(h), "score_hand": float(np.mean([score(r) for r in h])),
               "score_pick": float(np.mean([score(r) for r in p])), "diff": mean, "diff_lo": lo, "diff_hi": hi,
               "contact_runs_hand": sum(1 for r in h if r["contacts"]),
               "contact_runs_pick": sum(1 for r in p if r["contacts"]),
               "only_hand": only_h, "only_pick": only_p, "mcnemar_p": mcnemar_exact(only_h, only_p),
               "moving_hand": sum(1 for r in h if (r["contacts_moving"] or 0) > 0),
               "moving_pick": sum(1 for r in p if (r["contacts_moving"] or 0) > 0),
               "t_hand": float(np.mean([r["t"] for r in h])), "t_pick": float(np.mean([r["t"] for r in p]))}
        for k in ("stopped_s", "spin_s", "stops_n", "reversals", "lin_jerk_rms", "personal_space_s"):
            row[k] = [float(np.mean([r[k] for r in h])), float(np.mean([r[k] for r in p]))]
        for k in ("stopped_s", "spin_s"):
            row[k + "_p90"] = [float(np.percentile([r[k] for r in h], 90)), float(np.percentile([r[k] for r in p], 90))]
        hn = [sum(r["headon_n"] or 0 for r in x) for x in (h, p)]
        kr = [sum(r["headon_keep_right"] or 0 for r in x) for x in (h, p)]
        row["keep_right"] = [kr[0] / max(1, hn[0]), kr[1] / max(1, hn[1])]
        out[mode] = row
    sh_ = np.mean([out[m]["score_hand"] for m in ("blind", "mixed")])
    sp_ = np.mean([out[m]["score_pick"] for m in ("blind", "mixed")])
    out["pooled_reduction"] = float(1.0 - sp_ / sh_)
    return out


def verdict(out, search_reduction):
    """The four bars of ADR-061."""
    c = [out[m] for m in ("blind", "mixed")]
    bars = {
        "bar1_comfort": out["pooled_reduction"] >= 0.15 and all(r["diff_hi"] < 0.0 for r in c),
        "bar2_safety": all(r["contact_runs_pick"] <= r["contact_runs_hand"] + 5 and
                           not (r["only_pick"] > r["only_hand"] and r["mcnemar_p"] < 0.05) and
                           r["moving_pick"] <= r["moving_hand"] + 5 for r in c),
        "bar3_time": all(r["t_pick"] <= 1.03 * r["t_hand"] for r in c),
        "bar4_not_overfit": out["pooled_reduction"] >= 0.5 * search_reduction,
    }
    return {"adopt": all(bars.values()), "bars": bars, "search_reduction": search_reduction,
            "held_out_reduction": out["pooled_reduction"]}


def confirm(a):
    evals = read_log(os.path.join(a.out, "search_log.jsonl"))
    p = pick(evals)
    search_reduction = 1.0 - p["score"] / evals[0]["score"]
    sits = situations(CONFIRM_MAPS, CONFIRM_PER_MAP)
    t0 = time.time()
    with multiprocessing.Pool(a.jobs, maxtasksperchild=MAX_TASKS) as pool:
        hand = evaluate(pool, dict(HAND), sits, tag="hand")
        print("hand weights done (%.0f s)" % (time.time() - t0), flush=True)
        mine = evaluate(pool, p["table"], sits, tag="pick")
    with open(os.path.join(a.out, "confirm_runs.json"), "w") as f:
        json.dump({"hand": hand, "pick": mine}, f)
    out = compare(hand, mine)
    v = verdict(out, search_reduction)
    doc = {"pick": p["n"], "table": p["table"], "hand": HAND, "search_score": [evals[0]["score"], p["score"]],
           "compare": out, "verdict": v, "seconds": round(time.time() - t0)}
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
        evals = read_log(os.path.join(a.out, "search_log.jsonl"))
        p = pick(evals)
        print(json.dumps({"pick": p["n"], "score": p["score"], "hand_score": evals[0]["score"],
                          "search_reduction": 1.0 - p["score"] / evals[0]["score"], "table": p["table"]}, indent=1))
    else:
        confirm(a)


if __name__ == "__main__":
    main()
