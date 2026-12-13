"""Offline benchmark v2 (ADR-043): does the navigation adapt to warehouses and workers it has never seen?

The harness (`scenario_harness.py`) drove one map and one route. This drives the same real modules through generated
warehouses (`warehouse_eval.map_generator`) on random routes, among random workers, in two worker classes:

    blind   no worker reacts to the robot (the scenario workers, the hardest case)
    mixed   70 % of the workers react (slow down, step aside, walk round), 30 % never do

Nobody appears out of nowhere: a worker who would start in plain view inside the lidar range walks in from further
back instead (`walk_in`, the rule ADR-024 set for the scenarios).

It judges every contact: could any robot have avoided it from the moment the lidar first saw the worker
(`warehouse_eval.avoidability`), and was the robot driving? A design is judged on `avoidable_moving`, the contacts
that were avoidable and the robot's own.

Three sets of maps, by seed: train (1000+) to tune on, val (2000+) to choose with, test (3000+) to judge once and
never tune on. Run it inside WSL:

    cd ros1/turtlebot_control/test
    python3 benchmark_v2.py train [--maps 10] [--per-map 4] [--jobs 4] [--workers blind|mixed|both] [--json out.json]
                                  [--interaction rules|manoeuvre] [--weights '{"left": 1.0}']    # ADR-044
                                  [--predictor ../config/people_net.json]    # with --interaction manoeuvre, ADR-046
                                  [--skip-maps 10]    # start 10 map seeds into the set: warehouses not used before
                                  [--policy policy.json]    # with --interaction manoeuvre: the learned choice, ADR-048
    python3 benchmark_v2.py real                      # the real warehouse and its route, random workers

A tuning tool and a comparison, not evidence: Unity stays the gate (ADR-042, G9 and G10).
"""
import json
import math
import multiprocessing
import random
import sys
import time

import scenario_harness as sh
from warehouse_eval import map_generator as mg
from warehouse_eval import scenario_geometry as geo
from warehouse_eval import worker_model as wsim
import planner_core as pc
import manoeuvre_policy as mpol
from grid_planner import NoPath, line_of_sight

ROUTE_MIN_M, ROUTE_MAX_M = 7.0, 15.0
REACTIVE_SHARE = 0.7
LIDAR_RANGE_M = 3.5
WALK_IN_STEP_M, WALK_IN_MAX_M = 0.5, 12.0
_SITES = {}   # per process: map seed -> Site


def make_site(map_seed):
    """The generated warehouse of this seed with a route planned by the real planner: a random start and goal, the
    route between ROUTE_MIN_M and ROUTE_MAX_M long. The same seed always gives the same site."""
    if map_seed in _SITES:
        return _SITES[map_seed]
    doc = mg.generate(map_seed)
    site = sh.Site(doc)
    rng = random.Random(map_seed * 7919 + 1)
    core = pc.make_core(site.maps, 'astar')
    for _ in range(40):
        ends = mg.random_endpoints(doc, rng)
        if ends is None:
            break
        try:
            route = core.plan(ends[0], ends[1], 2.0, pc.radius_ladder(0.35))
        except NoPath:
            continue
        if len(route) >= 2 and ROUTE_MIN_M <= geo.polyline_length(route) <= ROUTE_MAX_M:
            site.route = list(route)
            _SITES[map_seed] = site
            return site
    raise RuntimeError("no route found in generated warehouse %d" % map_seed)


def in_plain_view(site, point, t):
    """Would the robot, t seconds after it left along its route, see this point (lidar range, free line of sight)?"""
    robot = geo.robot_position_at(site.route, t)
    return math.hypot(point[0] - robot[0], point[1] - robot[1]) < LIDAR_RANGE_M + 0.3 and line_of_sight(site.grid, robot, point)


def walk_in(site, w):
    """A worker is absent until their start time. One who would then appear in plain view inside the lidar range (a
    person out of nowhere, 2 to 3 m ahead: ADR-024 forbids it in the scenarios) gets a walk in instead: the first leg
    is extended backwards, where the floor is free, until its new start is out of sight, and they start that much
    earlier, so they are where they were at the same time. False when there is no such walk (the worker is dropped)."""
    wps = w['waypoints']
    p0, p1 = (wps[0]['x'], wps[0]['y']), (wps[1]['x'], wps[1]['y'])
    if not in_plain_view(site, p0, w['start_delay_s']):
        return True
    leg = math.hypot(p0[0] - p1[0], p0[1] - p1[1])
    if leg < 1e-6:
        return False
    ux, uy = (p0[0] - p1[0]) / leg, (p0[1] - p1[1]) / leg
    lead, prev = 0.0, p0
    while lead < WALK_IN_MAX_M:
        lead += WALK_IN_STEP_M
        p = (p0[0] + ux * lead, p0[1] + uy * lead)
        t = w['start_delay_s'] - lead / w['speed_mps']
        if t < 0.0 or not sh._free_line(prev, p, site=site):
            return False
        if not in_plain_view(site, p, t):
            wps[0]['x'], wps[0]['y'] = p
            w['start_delay_s'] = t
            return True
        prev = p
    return False


def situation(site, seed, mode):
    """The workers of one situation: `sh.random_workers` on this site, each walking in from out of sight (`walk_in`;
    at least one worker), and in mode 'mixed' a reaction for REACTIVE_SHARE of them. The same seed gives the same
    walks in both modes."""
    rng = random.Random(seed)
    ws = []
    for _ in range(12):
        ws = [w for w in sh.random_workers(rng, site) if walk_in(site, w)]
        if ws:
            break
    react = random.Random(seed + 77)
    for i, w in enumerate(ws):
        if mode in wsim.MIXES and mode != 'blind':   # ADR-065: 'realistic' or 'stress', the seeded draw Unity repeats
            w['reaction'] = wsim.seeded_reaction(seed, i, mode)
        else:
            w['reaction'] = wsim.random_reaction(react, REACTIVE_SHARE) if mode == 'mixed' else None
    return ws


def headon_situation(site, seed, mode, stratum):
    """ADR-064: one head-on worker of this stratum (`sh.headon_stratum`), walking in from out of sight, reacting in
    mode 'mixed' as in `situation`. [] when this site has no clear walk for it."""
    drift, offset, _noise = sh.headon_stratum(stratum)
    rng = random.Random(seed)
    ws = []
    for _ in range(12):
        ws = [w for w in sh.headon_workers(rng, site, drift, offset) if walk_in(site, w)]
        if ws:
            break
    react = random.Random(seed + 77)
    for i, w in enumerate(ws):
        if mode in wsim.MIXES and mode != 'blind':   # ADR-065: 'realistic' or 'stress', the seeded draw Unity repeats
            w['reaction'] = wsim.seeded_reaction(seed, i, mode)
        else:
            w['reaction'] = wsim.random_reaction(react, REACTIVE_SHARE) if mode == 'mixed' else None
    return ws


def one(job):
    """One run: (set name, map seed, situation index, mode) -> the harness result with labels."""
    name, map_seed, k, mode = job[:4]
    interaction, weights = (job[4], job[5]) if len(job) > 4 else ('rules', None)
    predictor = job[6] if len(job) > 6 else None
    policy = job[7] if len(job) > 7 else None
    shared = bool(job[8]) if len(job) > 8 else False      # ADR-055: worker positions shared by tags
    oracle_standing = bool(job[9]) if len(job) > 9 else False   # ADR-056 A: true futures of standing workers
    standing_only = bool(job[10]) if len(job) > 10 else False   # ADR-057: the predictor's futures for standing only
    warning = tuple(job[11]) if (len(job) > 11 and job[11]) else None   # ADR-060: (mode, p[, reaction]), the beacon to workers
    stratum = job[12] if len(job) > 12 else None        # ADR-064: a head-on encounter of this stratum instead
    commit = tuple(job[13]) if len(job) > 13 and job[13] else ()   # ADR-064: the parts of the commitment that are on
    if policy and policy.startswith('escape:'):   # ADR-058: 'escape:rule' (arm R) or 'escape:off' (firings only)
        chooser = mpol.EscapeChooser(policy.split(':', 1)[1]) if interaction == 'manoeuvre' else None
    else:
        chooser = mpol.load_chooser(policy) if (policy and interaction == 'manoeuvre') else None
    if isinstance(chooser, mpol.GatedChooser):
        chooser.record = True               # to count its actions per run (ADR-052)
    site = sh.REAL if name == 'real' else make_site(map_seed)
    seed = map_seed * 1000 + k
    ws = situation(site, seed, mode) if stratum is None else headon_situation(site, seed, mode, stratum)
    noise = 0.0 if stratum is None else sh.headon_stratum(stratum)[2]
    limit = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    r = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction=interaction, weights=weights,
               predictor=predictor, chooser=chooser, shared_people=shared, oracle_standing=oracle_standing,
               standing_only=standing_only, warning=warning, tracker_noise=noise, commit=commit)
    if stratum is not None:
        w0 = ws[0] if ws else {}
        r.update(stratum=stratum, noise=noise, headon=bool(ws), **{k: w0.get(k) for k in
                 ("drift", "offset", "room_left", "room_right", "speed_mps")})
    r.update(set=name, map=map_seed, seed=seed, mode=mode, route_m=geo.polyline_length(site.route),
             workers=", ".join(w['name'] + ('*' if w.get('reaction') else '') for w in ws),
             fastest_mps=max([w['speed_mps'] for w in ws], default=0.0))
    if isinstance(chooser, mpol.GatedChooser):
        r['chooser_acts'] = sum(1 for e in chooser.log if e[2] in ('slow', 'stop', 'path'))
    if isinstance(chooser, mpol.EscapeChooser):
        r['firings'] = len(chooser.log)
        r['escapes'] = sum(1 for e in chooser.log if e[2] != 'continue')
        r['escape_kinds'] = [e[2] for e in chooser.log if e[2] != 'continue']
    return r


def summary(label, res):
    """The harness block (ADR-042 measures) plus the ADR-043 lines: contacts by fault and avoidability, by speed."""
    if not res:
        return
    sh.report(label, res)
    n = len(res)
    tot = lambda key: sum(r[key] for r in res)
    print('   v2: runs with an avoidable contact, robot driving: %d of %d  | contacts: avoidable %d (driving %d)  '
          'marginal %d  unavoidable %d  unseen %d  | warning before a contact, median %.1f s' % (
              sum(1 for r in res if r['avoidable_moving']), n, tot('contacts_avoidable'), tot('avoidable_moving'),
              tot('contacts_marginal'), tot('contacts_unavoidable'), tot('contacts_unseen'),
              sh._med(r['warning_min_s'] for r in res)))
    bands = ((0.0, 0.5), (0.5, 0.75), (0.75, 1.01))
    parts = []
    for lo, hi in bands:
        rs = [r for r in res if lo <= r['fastest_mps'] < hi]
        if rs:
            parts.append('%.2f-%.2f m/s: %d of %d' % (lo, min(hi, 1.0), sum(1 for r in rs if r['contacts']), len(rs)))
    print('   v2: runs with any contact by the fastest worker in the run: ' + ';  '.join(parts))
    sys.stdout.flush()


def run_set(name, maps=10, per_map=4, modes=('blind', 'mixed'), jobs=4, interaction='rules', weights=None,
            predictor=None, skip_maps=0, policy=None):
    """skip_maps: start this many map seeds into the set (warehouses not used before, ADR-047). policy: a trained
    manoeuvre policy (ADR-048), with interaction 'manoeuvre'."""
    first = mg.SETS.get(name, 0) + skip_maps
    todo = [(name, first + m, k, mode, interaction, weights, predictor, policy) for mode in modes
            for m in range(maps if name != 'real' else 1) for k in range(per_map if name != 'real' else maps * per_map)]
    t0 = time.time()
    if jobs > 1:
        with multiprocessing.Pool(jobs) as pool:
            res = pool.map(one, todo, chunksize=1)
    else:
        res = [one(j) for j in todo]
    for mode in modes:
        summary('%s / %s workers / %s (%.0f s)' % (name, mode, interaction, time.time() - t0),
                [r for r in res if r['mode'] == mode])
    for r in res:
        if r['contacts'] or not r['ok']:
            print('  %s map %d seed %d [%s]: reached %s %s, contacts %s, gap %.2f, detour %.2f' % (
                r['mode'], r['map'], r['seed'], r['workers'], r['ok'], r.get('why') or '', r['verdicts'] or 0,
                r['gap'] if math.isfinite(r['gap']) else float('nan'), r['detour_ratio']))
    return res


def _arg(flag, default, cast=int):
    return cast(sys.argv[sys.argv.index(flag) + 1]) if flag in sys.argv else default


if __name__ == '__main__':
    names = [a for a in sys.argv[1:] if a in ('train', 'val', 'test', 'real')] or ['train']
    which = _arg('--workers', 'both', str)
    modes = ('blind', 'mixed') if which == 'both' else (which,)
    rows = []
    for nm_ in names:
        rows += run_set(nm_, _arg('--maps', 10), _arg('--per-map', 4), modes, _arg('--jobs', 4),
                        _arg('--interaction', 'rules', str), _arg('--weights', None, json.loads),
                        _arg('--predictor', None, str), _arg('--skip-maps', 0), _arg('--policy', None, str))
    if '--json' in sys.argv:
        sh.dump(sys.argv[sys.argv.index('--json') + 1], rows)
