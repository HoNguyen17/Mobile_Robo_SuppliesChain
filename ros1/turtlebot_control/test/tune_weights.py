"""Learned weights for the manoeuvre planner (ADR-045): an evolution strategy on the training set of benchmark v2.

The manoeuvre planner (ADR-044) decides with one cost table. Its weights were set by hand; here they are found by
search, against the measures the gates use, on situations in generated warehouses:

    score = mean over the runs of [100 for a contact, up to 30 for passing closer than the gap rule, 200 for not
            reaching the goal, the seconds to the goal]
            + penalties when a set of runs breaks a comfort gate of ADR-043 (V4 to V7) or keeps right too rarely

Lower is better; the unit is a second of travel time, so "a contact is worth 100 s" is the trade the search makes.
Both worker classes count equally. The search is a (1 + children) evolution strategy: each child multiplies every
tuned weight by exp(sigma * N(0, 1)), the best child replaces the parent if it scores lower, and sigma grows after a
success and shrinks after a failure. Runs are deterministic, so a weight table is evaluated once; every evaluation is
appended to a log and a later call continues from it.

Tune on the training set, choose on the validation set, run the test set once (ADR-043). Inside WSL:

    cd ros1/turtlebot_control/test
    python3 tune_weights.py --generations 4 --children 4 --per-map 10 --log ~/tune_weights.jsonl
                                             # about 12 minutes per table; call it again to go on from the best so far
    python3 tune_weights.py --choose 3 --log ~/tune_weights.jsonl      # the three best of the log on the validation set
"""
import json
import math
import os
import random
import sys

import benchmark_v2 as b2
import scenario_harness as sh
import manoeuvre_planner as mp

TUNED = ("close", "comfort", "lateral", "left", "turn", "switch", "side", "restart")   # "time" is the unit, "hit" is fixed
CONTACT_S = 100.0          # a run with a contact
CLOSE_S = 30.0             # a run that passed with no gap at all, falling to 0 at the gap rule (0.15 m)
NOT_REACHED_S = 200.0
KEEP_RIGHT_SHARE = 0.75    # head-on meetings passed on the right: below this share the set is penalised
SIGMA0, SIGMA_UP, SIGMA_DOWN, SIGMA_MIN, SIGMA_MAX = 0.5, 1.3, 0.75, 0.1, 1.0


def run_score(r):
    """The cost of one run in seconds."""
    s = r['t']
    if not r['ok']:
        s += NOT_REACHED_S
    if r['contacts']:
        s += CONTACT_S
    elif math.isfinite(r['gap']) and r['gap'] < mp.NEED_M:
        s += CLOSE_S * (mp.NEED_M - max(0.0, r['gap'])) / mp.NEED_M
    return s


def set_penalty(rows):
    """Seconds added for a set of runs (one worker class) that breaks a comfort gate of ADR-043 or the keep-right
    convention: each term is 0 inside its limit and grows with the excess."""
    if not rows:
        return 0.0
    p = 0.0
    p += 5.0 * max(0.0, sh._p90(r['reversals'] for r in rows) - 4.0)                 # V4
    p += 20.0 * max(0.0, sh._med(r['ang_acc_rms'] for r in rows) - 0.5)
    p += 5.0 * max(0.0, sh._p90(r['spin_s'] for r in rows) - 4.0)                    # V5
    p += 2.0 * max(0.0, sh._p90(r['stopped_s'] for r in rows) - 6.0)
    p += 100.0 * max(0.0, sh._p90(r['detour_ratio'] for r in rows) - 1.17)           # V6
    speed = sh._med(r['speed_near_people_mps'] for r in rows)                        # V7
    if math.isfinite(speed):
        p += 200.0 * max(0.0, speed - 0.18)
    met = sum(r['headon_n'] for r in rows)
    if met:
        p += 20.0 * max(0.0, KEEP_RIGHT_SHARE - sum(r['headon_keep_right'] for r in rows) / float(met))
    return p


def score(rows):
    """The score of a weight table from its runs: the mean over the worker classes of (mean run cost + set penalty)."""
    total, n = 0.0, 0
    for mode in sorted(set(r['mode'] for r in rows)):
        rs = [r for r in rows if r['mode'] == mode]
        total += sum(run_score(r) for r in rs) / len(rs) + set_penalty(rs)
        n += 1
    return total / n if n else math.inf


def facts(rows):
    """The numbers a person reads next to the score."""
    out = {}
    for mode in sorted(set(r['mode'] for r in rows)):
        rs = [r for r in rows if r['mode'] == mode]
        met = sum(r['headon_n'] for r in rs)
        out[mode] = {
            "n": len(rs), "reached": sum(1 for r in rs if r['ok']), "contact_runs": sum(1 for r in rs if r['contacts']),
            "avoidable_moving_runs": sum(1 for r in rs if r['avoidable_moving']),
            "close_runs": sum(1 for r in rs if math.isfinite(r['gap']) and r['gap'] < mp.NEED_M),
            "time_mean_s": round(sum(r['t'] for r in rs) / len(rs), 1),
            "spin_p90_s": round(sh._p90(r['spin_s'] for r in rs), 1), "stopped_p90_s": round(sh._p90(r['stopped_s'] for r in rs), 1),
            "reversals_p90": sh._p90(r['reversals'] for r in rs), "detour_p90": round(sh._p90(r['detour_ratio'] for r in rs), 2),
            "speed_near_people": round(sh._med(r['speed_near_people_mps'] for r in rs), 2),
            "keep_right": "%d/%d" % (sum(r['headon_keep_right'] for r in rs), met), "penalty_s": round(set_penalty(rs), 1),
        }
    return out


def mutate(weights, sigma, rng):
    """A child: every tuned weight times exp(sigma * N(0, 1)), rounded to three significant figures."""
    child = dict(weights)
    for k in TUNED:
        v = weights[k] * math.exp(sigma * rng.gauss(0.0, 1.0))
        child[k] = float('%.3g' % max(1e-3, v))
    return child


def key_of(weights):
    return json.dumps({k: weights[k] for k in TUNED}, sort_keys=True)


def read_log(path):
    """Every evaluation in the log: [{'set', 'per_map', 'weights', 'score', 'facts', ...}]."""
    if not path or not os.path.exists(path):
        return []
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def evaluate(weights, name, maps, per_map, jobs):
    """Runs of both worker classes of one set with these weights (the benchmark prints its usual block)."""
    return b2.run_set(name, maps, per_map, ('blind', 'mixed'), jobs, 'manoeuvre', {k: weights[k] for k in TUNED})


def tuned_only(weights):
    return dict(mp.DEFAULT_WEIGHTS, **{k: weights[k] for k in TUNED if k in weights})


class Search:
    """The (1 + children) evolution strategy. evaluate(weights) -> rows; log(entry) keeps what was evaluated."""

    def __init__(self, evaluate_fn, start, seed=1, known=None, log_fn=None, sigma=SIGMA0):
        self.evaluate, self.rng, self.sigma = evaluate_fn, random.Random(seed), sigma
        self.known = dict(known or {})          # key -> score, from an earlier log
        self.log = log_fn or (lambda entry: None)
        self.parent = tuned_only(start)
        self.parent_score = self._score(self.parent, 0, "start")

    def _score(self, weights, generation, role):
        k = key_of(weights)
        if k not in self.known:
            rows = self.evaluate(weights)
            self.known[k] = score(rows)
            self.log({"generation": generation, "role": role, "weights": {t: weights[t] for t in TUNED},
                      "score": round(self.known[k], 3), "facts": facts(rows), "sigma": round(self.sigma, 3)})
        return self.known[k]

    def step(self, generation, children):
        """One generation. True when a child replaced the parent."""
        best, best_score = None, self.parent_score
        for c in range(children):
            child = mutate(self.parent, self.sigma, self.rng)
            s = self._score(child, generation, "child %d" % (c + 1))
            if s < best_score - 1e-9:
                best, best_score = child, s
        if best is not None:
            self.parent, self.parent_score = best, best_score
            self.sigma = min(SIGMA_MAX, self.sigma * SIGMA_UP)
            return True
        self.sigma = max(SIGMA_MIN, self.sigma * SIGMA_DOWN)
        return False


def _arg(flag, default, cast=int):
    return cast(sys.argv[sys.argv.index(flag) + 1]) if flag in sys.argv else default


def main():
    log_path = os.path.expanduser(_arg('--log', '~/tune_weights.jsonl', str))
    maps, per_map, jobs = _arg('--maps', 10), _arg('--per-map', 10), _arg('--jobs', 4)
    entries = read_log(log_path)

    def append(entry, name='train'):
        entry.update(set=name, maps=maps, per_map=per_map)
        with open(log_path, 'a') as f:
            f.write(json.dumps(entry) + "\n")
        print('== %s score %.2f  %s  %s' % (entry.get('role', ''), entry['score'], json.dumps(entry['weights']),
                                         json.dumps(entry['facts'])))
        sys.stdout.flush()

    if '--choose' in sys.argv:
        # the best tables of the training log, run on the validation set: the one to keep is the best there
        train = [e for e in entries if e['set'] == 'train' and e['maps'] == maps and e['per_map'] == per_map]
        done = {key_of(e['weights']) for e in entries if e['set'] == 'val' and e['maps'] == maps and e['per_map'] == per_map}
        seen = set()
        for e in sorted(train, key=lambda e: e['score']):
            if key_of(e['weights']) in seen:
                continue
            seen.add(key_of(e['weights']))
            if len(seen) > _arg('--choose', 3):
                break
            if key_of(e['weights']) in done:
                continue
            w = tuned_only(e['weights'])
            rows = evaluate(w, 'val', maps, per_map, jobs)
            append({"role": "validation of train score %.2f" % e['score'], "weights": {t: w[t] for t in TUNED},
                    "score": round(score(rows), 3), "facts": facts(rows)}, 'val')
        return

    same = [e for e in entries if e['set'] == 'train' and e['maps'] == maps and e['per_map'] == per_map]
    known = {key_of(e['weights']): e['score'] for e in same}
    start = tuned_only(_arg('--start', {}, json.loads))
    if same and '--start' not in sys.argv:
        start = tuned_only(min(same, key=lambda e: e['score'])['weights'])       # go on from the best so far
    sigma_path = log_path + '.sigma'          # the spread after the last generation, so a later call goes on with it
    sigma = SIGMA0
    if same and os.path.exists(sigma_path):
        with open(sigma_path) as f:
            sigma = float(f.read().strip() or SIGMA0)
    search = Search(lambda w: evaluate(w, 'train', maps, per_map, jobs), start, _arg('--seed', 1) + len(same), known,
                    append, _arg('--sigma', sigma, float))
    for g in range(1, _arg('--generations', 4) + 1):
        better = search.step(g, _arg('--children', 4))
        with open(sigma_path, 'w') as f:
            f.write('%.4f' % search.sigma)
        print('== generation %d: %s, parent score %.2f, sigma %.2f' % (g, 'improved' if better else 'no better child',
                                                                       search.parent_score, search.sigma))
        sys.stdout.flush()
    print('== best: score %.2f  %s' % (search.parent_score, json.dumps({k: search.parent[k] for k in TUNED})))


if __name__ == '__main__':
    main()
