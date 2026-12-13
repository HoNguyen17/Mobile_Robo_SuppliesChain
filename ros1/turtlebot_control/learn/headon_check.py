"""ADR-064: head-on encounters, stratified, run paired across arms; the phase-0 go/no-go and the offline rule's counts.

A situation is a warehouse m: its stratum is (m - first) % 50 (`scenario_harness.headon_stratum`: the worker's drift
across the route, their offset where they meet the robot, the tracker noise), its class blind for even m and mixed for
odd. Every arm meets the same workers (paired). Runs are saved per arm and resumed on a second call.

    python3 headon_check.py base --maps 13000 13360 --out ~/manoeuvre_rl/headon064   # phase 0, training
    python3 headon_check.py gonogo --out ~/manoeuvre_rl/headon064

Plain numpy; the harness comes from `test/`. Run inside WSL.
"""
import argparse
import json
import math
import multiprocessing
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))

N_STRATA = 50
# the arms of ADR-064: the parts of the commitment that are on (manoeuvre_planner.COMMIT_PARTS)
ARMS = {"A0": (), "A1": ("hold",), "A12": ("hold", "side"), "A2": ("side",), "A123": ("hold", "side", "pivot"),
        "A1234": ("hold", "side", "pivot", "first"), "A124": ("hold", "side", "first"),   # A1234: amendment 6
        "A123R": ("hold", "side", "pivot", "release"),     # amendment 7
        # amendment 8: B12 the decision arm (execute: rank 1, size: rank 2); B1 and B123 (asym: rank 3) ablations
        "B12": ("hold", "side", "pivot", "release", "execute", "size"),
        "B1": ("hold", "side", "pivot", "release", "execute"),
        "B123": ("hold", "side", "pivot", "release", "execute", "size", "asym")}
KEEP = ("ok", "t", "contacts", "contacts_moving", "contacts_standing", "avoidable_standing", "floor_scans",
        "lock_progress", "standing_in_corridor_s", "gap", "spin_s", "spin_near_s", "stops_n", "stopped_s", "reversals",
        "switches", "commit_changes", "side_flips", "flips_after_commit", "releases", "unforced_flips_after_commit", "relays", "first_side", "end_side", "avoidable_moving", "contacts_avoidable",
        "contacts_marginal", "contacts_unavoidable", "contacts_unseen", "warning_min_s", "headon", "drift", "offset", "noise", "room_left", "room_right",
        "speed_mps", "min_ttc_s", "personal_space_s")
NEAR_DRIFT, NEAR_OFFSET, NEAR_NOISE = 0.05, 0.15, 0.02
# the go/no-go of phase 0 (ADR-064, amendment 2): the harness shows Unity's failure in the near-symmetric noisy strata
GO_RELAYS, GO_CLOSE_SHARE, GO_CONTACTS_PER_100, CLOSE_M = 5, 0.15, 3.0, 0.15
MAX_TASKS = 10


def situation(m, first):
    return m, (m - first) % N_STRATA, ("blind" if m % 2 == 0 else "mixed")


def drive(job):
    import benchmark_v2 as bv
    arm, m, stratum, mode, weights = job
    r = bv.one(("headon", m, 0, mode, "manoeuvre", weights, None, None, False, False, False, None, stratum, ARMS[arm]))
    out = {k: r.get(k) for k in KEEP}
    out.update(arm=arm, m=m, stratum=stratum, mode=mode)
    return out


def run_arm(pool, out_dir, arm, sits, weights=None):
    path = os.path.join(out_dir, "runs_%s.json" % arm)
    done = {}
    if os.path.exists(path):
        done = {(r["m"], r["stratum"]): r for r in json.load(open(path))["runs"]}
    todo = [s for s in sits if (s[0], s[1]) not in done]
    jobs = [(arm, m, st, mode, weights) for m, st, mode in todo]
    for k, r in enumerate(pool.imap_unordered(drive, jobs, chunksize=1)):
        done[(r["m"], r["stratum"])] = r
        if (k + 1) % 50 == 0 or k + 1 == len(jobs):
            json.dump({"arm": arm, "runs": list(done.values())}, open(path + ".tmp", "w"))
            os.replace(path + ".tmp", path)
            print("%s: %d of %d" % (arm, len(done), len(sits)), flush=True)
    return [done[(s[0], s[1])] for s in sits]


def near(r):
    """The near-symmetric noisy strata: small drift, small offset, tracker noise on."""
    return (r.get("headon") and abs(r["drift"]) <= NEAR_DRIFT + 1e-9 and abs(r["offset"]) <= NEAR_OFFSET + 1e-9
            and abs(r["noise"] - NEAR_NOISE) < 1e-9)


def _median(xs):
    xs = sorted(xs)
    return xs[len(xs) // 2] if xs else None


def _p90(xs):
    xs = sorted(xs)
    return xs[int(0.9 * (len(xs) - 1))] if xs else None


def _p10(xs):
    xs = sorted(xs)
    return xs[int(0.1 * (len(xs) - 1))] if xs else None


def counts(runs):
    rs = [r for r in runs if r.get("headon") and r.get("ok") is not None]
    n = len(rs)
    if not n:
        return {"n": 0}
    return {"n": n, "relays_median": _median([r["relays"] for r in rs]),
            "flip_share": sum(1 for r in rs if r["side_flips"]) / n,
            "close_share": sum(1 for r in rs if r["gap"] is not None and r["gap"] < CLOSE_M) / n,
            "contacts_per_100": 100.0 * sum(1 for r in rs if r["contacts"]) / n,
            "spin_median": _median([r["spin_s"] for r in rs]), "time_mean": sum(r["t"] for r in rs) / n,
            # amendment 7: forced and unforced flips after the commit point, spin near people, standing contact runs
            "release_share": sum(1 for r in rs if r.get("releases")) / n,
            "unforced_share": sum(1 for r in rs if r.get("unforced_flips_after_commit")) / n,
            "spin_near_median": _median([r.get("spin_near_s", 0.0) for r in rs]),
            "spin_near_p90": _p90([r.get("spin_near_s", 0.0) for r in rs]),
            "standing_per_100": 100.0 * sum(1 for r in rs if r["contacts"] and not r.get("contacts_moving")) / n}


def gonogo(runs):
    """ADR-064 amendment 2: go when, in the near-symmetric noisy strata, the median same-side re-commits per encounter
    are at least 5, and either a gap under 0.15 m occurs in at least 15 % of encounters or contact runs are at least
    3 per 100."""
    c = counts([r for r in runs if near(r)])
    go = bool(c["n"]) and c["relays_median"] >= GO_RELAYS and (
        c["close_share"] >= GO_CLOSE_SHARE or c["contacts_per_100"] >= GO_CONTACTS_PER_100)
    return {"go": go, "near": c, "all": counts(runs)}


Z1 = 1.645                        # one-sided 95 %
NONINF_POINTS = 0.02              # amendment 7: at most +2 points (the general held-out guardrail's margin)
UNFORCED_MAX, SPIN_NEAR_MEDIAN_MAX, RELAYS_MAX, TIME_MAX = 0.02, 0.3, 3, 0.10


def paired_upper(base, arm, hit):
    """The paired difference in the share of runs where hit(run) (arm minus base) and its upper one-sided 95 % bound,
    as `shortlist_check.contact_stats`: (d, upper, b, k) with b runs only the base hits and k only the arm."""
    n = len(base)
    b = sum(1 for x, y in zip(base, arm) if hit(x) and not hit(y))
    k = sum(1 for x, y in zip(base, arm) if hit(y) and not hit(x))
    d = (k - b) / n
    se = math.sqrt(max((b + k) - (k - b) ** 2 / n, 0.0)) / n
    return d, d + Z1 * se, b, k


def _standing(r):
    return bool(r["contacts"]) and not r.get("contacts_moving")


def _moving(r):
    return (r.get("contacts_moving") or 0) > 0


def _avoidable_standing(r):
    return (r.get("avoidable_standing") or 0) > 0


def _close(r):
    return r["gap"] is not None and r["gap"] < CLOSE_M


def rule(base_runs, arm_runs, amendment=8):
    """ADR-064's offline rule, the arm against A0, paired by situation. Items in order; the result names the first
    that fails ("failed at"), nothing after it is claimed. amendment 8: 4a all contact runs, 4b runs with a contact
    while moving, 4c runs with an avoidable contact while standing (the old 4b, standing-contact runs, is report only;
    the split was proposed after seeing training results). amendment 7: 4a, 4b standing-contact runs."""
    key = lambda r: (r["m"], r["stratum"])
    a0 = {key(r): r for r in base_runs if r.get("headon") and r.get("ok") is not None}
    ar = {key(r): r for r in arm_runs if r.get("headon") and r.get("ok") is not None}
    ks = sorted(set(a0) & set(ar))
    h, c = [a0[k] for k in ks], [ar[k] for k in ks]
    n = len(ks)
    items = []
    unforced = sum(1 for r in c if r.get("unforced_flips_after_commit")) / n
    items.append(("1 unforced flips after the commit point", unforced, "<= %.2f" % UNFORCED_MAX, unforced <= UNFORCED_MAX))
    med, p90, p90_0 = (_median([r["spin_near_s"] for r in c]), _p90([r["spin_near_s"] for r in c]),
                       _p90([r["spin_near_s"] for r in h]))
    items.append(("2a spin near people, median", med, "<= %.1f s" % SPIN_NEAR_MEDIAN_MAX, med <= SPIN_NEAR_MEDIAN_MAX))
    items.append(("2b spin near people, p90", p90, "<= A0's %.2f s" % p90_0, p90 <= p90_0 + 1e-9))
    rel = _median([r["relays"] for r in c])
    items.append(("3 re-commits per encounter, median", rel, "<= %d" % RELAYS_MAX, rel <= RELAYS_MAX))
    if amendment == 7:
        safety = (("4a contact runs", lambda r: bool(r["contacts"])), ("4b standing contact runs", _standing))
    else:
        safety = (("4a contact runs", lambda r: bool(r["contacts"])), ("4b moving contact runs", _moving),
                  ("4c avoidable standing contact runs", _avoidable_standing))
    for name, hit in safety + (("5 smallest gap under 0.15 m", _close),):
        d, up, b, k = paired_upper(h, c, hit)
        items.append(("%s, paired difference (only A0 %d, only arm %d), upper bound" % (name, b, k), up,
                      "<= +%.2f" % NONINF_POINTS, up <= NONINF_POINTS))
    t0, t1 = sum(r["t"] for r in h) / n, sum(r["t"] for r in c) / n
    items.append(("6 mean time to the goal", t1 / t0 - 1.0, "<= +%.2f" % TIME_MAX, t1 / t0 - 1.0 <= TIME_MAX))
    failed = next((it[0] for it in items if not it[3]), None)
    old4b = paired_upper(h, c, _standing)
    clear = lambda rs: [r["gap"] for r in rs if r["gap"] is not None and not r["contacts"]]
    report = {"n": n, "items": items, "failed_at": failed, "amendment": amendment,
              "old 4b standing contact runs (report only)": {"only A0": old4b[2], "only arm": old4b[3],
                                                             "upper": old4b[1]},
              "gap without contact, p10 (A0, arm)": (_p10(clear(h)), _p10(clear(c))),
              "share with gap under 0.30 m (A0, arm)": (sum(1 for r in h if r["gap"] < 0.30) / n,
                                                         sum(1 for r in c if r["gap"] < 0.30) / n),
              "report_only": {"A0": counts(h), "arm": counts(c),
                              "near A0": counts([r for r in h if near(r)]), "near arm": counts([r for r in c if near(r)]),
                              "blind A0": counts([r for r in h if r["mode"] == "blind"]),
                              "blind arm": counts([r for r in c if r["mode"] == "blind"]),
                              "mixed A0": counts([r for r in h if r["mode"] == "mixed"]),
                              "mixed arm": counts([r for r in c if r["mode"] == "mixed"])}}
    return report


FLOOR_SHARE_MAX = 0.5             # amendment 8: B12's floor runs at most half of A123R's on the same situations


def mechanism(ref_runs, arm_runs):
    """Amendment 8's diagnostics, the arm against A123R on the same situations: floor runs, mean time standing in a
    walker's corridor, median lateral progress at the first lock, close passes."""
    key = lambda r: (r["m"], r["stratum"])
    ref = {key(r): r for r in ref_runs if r.get("headon") and r.get("ok") is not None}
    arm = {key(r): r for r in arm_runs if r.get("headon") and r.get("ok") is not None}
    ks = sorted(set(ref) & set(arm))
    out = {"n": len(ks)}
    for name, rs in (("ref", [ref[k] for k in ks]), ("arm", [arm[k] for k in ks])):
        prog = [r["lock_progress"] for r in rs if r.get("lock_progress") is not None]
        out[name] = {"floor_runs": sum(1 for r in rs if r.get("floor_scans")),
                     "corridor_standing_mean_s": sum(r.get("standing_in_corridor_s") or 0.0 for r in rs) / max(len(rs), 1),
                     "lock_progress_median_m": _median(prog), "close_passes": sum(1 for r in rs if _close(r))}
    f0, f1 = out["ref"]["floor_runs"], out["arm"]["floor_runs"]
    out["floor_ok"] = f1 <= FLOOR_SHARE_MAX * f0
    out["corridor_ok"] = out["arm"]["corridor_standing_mean_s"] < out["ref"]["corridor_standing_mean_s"]
    return out


def dev_decision(a0_runs, a123r_runs, b12_runs):
    """Amendment 8's go/no-go to the test sets: B12 passes every item of the rule against A0, and the mechanism shows
    against A123R (floor runs at most half, less time standing in a walker's corridor)."""
    r = rule(a0_runs, b12_runs)
    m = mechanism(a123r_runs, b12_runs)
    go = r["failed_at"] is None and m["floor_ok"] and m["corridor_ok"]
    why = r["failed_at"] or (None if m["floor_ok"] else "mechanism: floor runs") or (
        None if m["corridor_ok"] else "mechanism: standing in the corridor")
    return {"go": go, "failed_at": why, "rule": r, "mechanism": m}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("cmd", choices=["base", "gonogo", "arms", "rule", "dev"])
    p.add_argument("--arm", default="A123R", help="rule: the arm judged against A0 (runs_<arm>.json in --out)")
    p.add_argument("--arms", default="A0,A1,A12,A2,A123", help="comma list of %s" % ", ".join(ARMS))
    p.add_argument("--maps", type=int, nargs=2, default=(13000, 13360))
    p.add_argument("--out", default=os.path.expanduser("~/manoeuvre_rl/headon064"))
    p.add_argument("--jobs", type=int, default=7)
    a = p.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    sits = [situation(m, a.maps[0]) for m in range(*a.maps)]
    if a.cmd == "base":
        with multiprocessing.Pool(a.jobs, maxtasksperchild=MAX_TASKS) as pool:
            run_arm(pool, a.out, "A0", sits)
    if a.cmd == "arms":
        with multiprocessing.Pool(a.jobs, maxtasksperchild=MAX_TASKS) as pool:
            for arm in a.arms.split(","):
                rs = run_arm(pool, a.out, arm, sits)
                print(arm, json.dumps({"near": counts([r for r in rs if near(r)]), "all": counts(rs)}), flush=True)
        return
    if a.cmd == "rule":
        load = lambda arm: json.load(open(os.path.join(a.out, "runs_%s.json" % arm)))["runs"]
        res = rule(load("A0"), load(a.arm))
        json.dump(res, open(os.path.join(a.out, "rule_%s.json" % a.arm), "w"), indent=1)
        for name, value, bar, ok in res["items"]:
            print("%-4s %-75s %8.3f  %s" % ("ok" if ok else "FAIL", name, value, bar))
        print("failed at: %s" % res["failed_at"] if res["failed_at"] else "all items pass (n = %d)" % res["n"])
        return
    if a.cmd == "dev":                   # amendment 8: the development range's decision, then the ablations (report only)
        load = lambda arm: json.load(open(os.path.join(a.out, "runs_%s.json" % arm)))["runs"]
        res = dev_decision(load("A0"), load("A123R"), load("B12"))
        res["ablations (report only)"] = {arm: {"rule": rule(load("A0"), load(arm)),
                                                "mechanism": mechanism(load("A123R"), load(arm))}
                                          for arm in ("B1", "B123") if os.path.exists(os.path.join(a.out, "runs_%s.json" % arm))}
        res["A123R against A0 (report only)"] = rule(load("A0"), load("A123R"))
        json.dump(res, open(os.path.join(a.out, "dev_decision.json"), "w"), indent=1)
        for name, value, bar, ok in res["rule"]["items"]:
            print("%-4s %-80s %8.3f  %s" % ("ok" if ok else "FAIL", name, value, bar))
        print("mechanism:", json.dumps(res["mechanism"]))
        print("GO to the test sets" if res["go"] else "NO-GO, failed at: %s" % res["failed_at"])
        return
    runs = json.load(open(os.path.join(a.out, "runs_A0.json")))["runs"]
    res = gonogo(runs)
    json.dump(res, open(os.path.join(a.out, "gonogo.json"), "w"), indent=1)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
