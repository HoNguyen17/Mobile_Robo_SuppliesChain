"""Training data for the people predictor (ADR-046): what the robot saw of each person, and where they really went.

The offline harness drives the real navigation modules through the generated warehouses of benchmark v2 (ADR-043),
among blind and mixed workers, with both ways of passing people (rules and manoeuvre), so the predictor sees people
around a robot that behaves in more than one way. At every second scan, for every confirmed track that belongs to a
worker, it writes the input of `people_predictor.features` (built from the tracker's output, as the robot sees it,
not from the true positions) and the worker's true position 0.5 to 6 s later (`people_predictor.targets`).

Sets by map seed, as the benchmark: train (1000+) to fit, val (2000+) to choose and to compare with the
constant-velocity assumption. The test set is not recorded. Inside WSL:

    cd ros1/turtlebot_control/test
    python3 record_people.py train --maps 10 --per-map 100 --jobs 4 --out ~/people_data
    python3 record_people.py val --maps 10 --per-map 30 --jobs 4 --out ~/people_data

writes <out>/<set>.npz with X (inputs), Y (targets), M (target mask) and meta (map seed, situation, worker class,
who drove, time, worker index, the frame of the inputs), float32.

ADR-047, runs where the network drives too, in other situations or warehouses:

    python3 record_people.py train --drivers rules,manoeuvre,net --net ../config/people_net.json --tag r1   # train_r1.npz
    python3 record_people.py train --drivers net --net <round-1 network> --first-k 100 --per-map 50 --tag r2
"""
import bisect
import math
import multiprocessing
import os
import sys
import time

import numpy as np

import benchmark_v2 as b2
import scenario_harness as sh
import people_predictor as pp
from warehouse_eval import map_generator as mg
from warehouse_eval import scenario_geometry as geo

MATCH_M = 0.5            # a track belongs to the worker whose true centre is this close
EVERY_NTH_SCAN = 2       # consecutive scans are nearly the same sample


def samples_of_run(keep, site):
    """(X rows, Y rows, M rows, (time, worker index) per row) from the traces of one harness run."""
    occupied = lambda x, y: not site.free(x, y)
    wt = [w[0] for w in keep['workers']]
    pt = [p[0] for p in keep['poses']]
    ct = [c[0] for c in keep['cmds']]
    end_t = wt[-1] if wt else 0.0

    def worker_at(k, t):
        if t > end_t + 1e-9 or not wt:
            return None
        i = min(len(wt) - 1, bisect.bisect_left(wt, t))
        if i > 0 and abs(wt[i - 1] - t) <= abs(wt[i] - t):
            i -= 1
        return keep['workers'][i][1][k]

    hist = pp.Histories()
    X, Y, M, info = [], [], [], []
    for n, (t, tracks) in enumerate(keep['tracks']):
        confirmed = [tr for tr in tracks if tr.get('confirmed')]
        hist.update(t, confirmed)
        if n % EVERY_NTH_SCAN or not confirmed:
            continue
        i = min(len(pt) - 1, bisect.bisect_left(pt, t))
        _t, rx, ry, ryaw = keep['poses'][i]
        j = min(len(ct) - 1, bisect.bisect_left(ct, t))
        rv, rw = keep['cmds'][j][1], keep['cmds'][j][2]
        here = keep['workers'][min(len(wt) - 1, bisect.bisect_left(wt, t))][1]
        for tr in confirmed:
            best = None
            for k, p in enumerate(here):
                if p is not None:
                    d = math.hypot(p[0] - tr['x'], p[1] - tr['y'])
                    if d < MATCH_M and (best is None or d < best[0]):
                        best = (d, k)
            if best is None:
                continue                          # a box or a rack seen as a track: not a person
            h = hist.by_id[int(tr['id'])]
            x, frame = pp.features(h, (rx, ry, ryaw, rv, rw), occupied)
            y, m = pp.targets(frame, lambda tt, k=best[1]: worker_at(k, tt), t)
            if sum(m) == 0:
                continue
            X.append(x)
            Y.append(y)
            M.append(m)
            info.append((t, best[1]) + tuple(frame))
    return X, Y, M, info


DRIVERS = {'rules': 0, 'manoeuvre': 1, 'net': 2}     # who drives: the rules, the manoeuvre planner, it with a network


def one(job):
    name, map_seed, k, mode, driver, net = job
    site = sh.REAL if name == 'real' else b2.make_site(map_seed)
    seed = map_seed * 1000 + k
    ws = b2.situation(site, seed, mode)
    keep = {}
    sh.run('generated', seed, None, limit_s=60.0 + geo.polyline_length(site.route) / 0.26 * 2.0, workers=ws,
           site=site, keep=keep, interaction='rules' if driver == 'rules' else 'manoeuvre',
           predictor=net if driver == 'net' else None)
    X, Y, M, info = samples_of_run(keep, site)
    # map seed, situation, worker class, who drove, time, worker index, the frame of the inputs (x, y, angle): two
    # samples of the same run and worker can be compared (ADR-047, consistency)
    meta = [(map_seed, k, 0 if mode == 'blind' else 1, DRIVERS[driver]) + tuple(i) for i in info]
    return X, Y, M, meta


def record(name, maps, per_map, jobs, out, drivers=('rules', 'manoeuvre'), net=None, skip_maps=0, first_k=0,
           tag=None):
    """drivers: who drives, in turn by situation; 'net' is the manoeuvre planner with the network `net` (ADR-047)."""
    first = mg.SETS[name] + skip_maps
    todo = [(name, first + m, k, mode, drivers[k % len(drivers)], net) for m in range(maps)
            for k in range(first_k, first_k + per_map) for mode in ('blind', 'mixed')]
    t0 = time.time()
    X, Y, M, meta = [], [], [], []
    with multiprocessing.Pool(jobs) as pool:
        for n, (x, y, m, info) in enumerate(pool.imap_unordered(one, todo, chunksize=2)):
            X += x
            Y += y
            M += m
            meta += info
            if (n + 1) % 100 == 0:
                print('%s: %d of %d runs, %d samples, %.0f s' % (name, n + 1, len(todo), len(X), time.time() - t0))
                sys.stdout.flush()
    os.makedirs(out, exist_ok=True)
    path = os.path.join(out, '%s.npz' % (name + ('_' + tag if tag else '')))
    np.savez_compressed(path, X=np.asarray(X, np.float32), Y=np.asarray(Y, np.float32), M=np.asarray(M, np.float32),
                        meta=np.asarray(meta, np.float64))
    print('%s: %d runs, %d samples -> %s (%.0f s)' % (name, len(todo), len(X), path, time.time() - t0))
    return path


def _arg(flag, default, cast=int):
    return cast(sys.argv[sys.argv.index(flag) + 1]) if flag in sys.argv else default


if __name__ == '__main__':
    out = os.path.expanduser(_arg('--out', '~/people_data', str))
    for nm in [a for a in sys.argv[1:] if a in ('train', 'val')] or ['train']:
        record(nm, _arg('--maps', 10), _arg('--per-map', 100), _arg('--jobs', 4), out,
               tuple(_arg('--drivers', 'rules,manoeuvre', str).split(',')), _arg('--net', None, str),
               _arg('--skip-maps', 0), _arg('--first-k', 0), _arg('--tag', None, str))
