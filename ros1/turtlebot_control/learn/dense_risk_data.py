"""Dense risk data for ADR-053: the manoeuvre planner drives, and every decision it makes is recorded with the inputs of
its own choice (`manoeuvre_policy.gate_inputs`) and, after the run, its label: a contact within HORIZON_S after the
decision, and the time to it (the lead). No copies of the world: one plain run per situation (the idea of BADGR,
labels written by a function after the run). Linux or WSL (the harness), numpy only.

    python3 ros1/turtlebot_control/learn/dense_risk_data.py --out <folder> [--runs 4000] [--jobs 7] [--seed 53]
        [--stop-at <unix time>]

Writes <folder>/dense.npz (saved every 100 runs and at the end). Also holds `simulate_gate`, the open-loop scoring of
a gate on recorded runs that `train_dense_gate.py` chooses its threshold with (pure python, tested without torch).
"""
import argparse
import json
import math
import multiprocessing
import os
import random
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import search_labels as sl  # noqa: E402  (sets the paths of the harness)
import manoeuvre_policy as mpol  # noqa: E402

HORIZON_S = 8.0                     # as the search labels: a contact within 8 s after the decision
TRAIN_MAPS = (1000, 2000)
HELD_MAPS = range(1900, 1910)       # kept out: the closed-loop check of ADR-053 drives there
LEAD_EDGES = (0.0, 1.0, 2.0, 3.0, 5.0, HORIZON_S + 1e-6)


def label_decisions(times, contact_times, horizon=HORIZON_S):
    """Per decision: 1 if a contact follows within `horizon` (after the decision, not at it), and the time to the
    first such contact (inf when none)."""
    ct = np.sort(np.asarray(contact_times, dtype=float))
    y = np.zeros(len(times), np.int8)
    lead = np.full(len(times), np.inf, np.float32)
    for i, t in enumerate(times):
        j = np.searchsorted(ct, t, side="right")
        if j < len(ct) and ct[j] - t <= horizon:
            y[i], lead[i] = 1, ct[j] - t
    return y, lead


def lead_bin(lead):
    for b in range(len(LEAD_EDGES) - 1):
        if LEAD_EDGES[b] <= lead < LEAD_EDGES[b + 1]:
            return b
    return len(LEAD_EDGES) - 2


def simulate_gate(runs, tau, k, p_save, p_cause, window=8.0, gap=0.5):
    """Open-loop scoring of the ADR-053 gate on recorded runs. `runs`: a list of (t, p, y, lead) arrays per run, in
    time order (p: the risk). The gate acts when p >= tau at k consecutive decisions (each less than `gap` after the
    one before), then waits `window` s. An action where a contact follows (y = 1) counts p_save[lead bin] contacts
    saved; one where none follows counts p_cause contacts caused (a false action). Assumes the run would have gone on
    as recorded until the action, which only the closed loop can check."""
    out = {"actions": 0, "true": 0, "false": 0, "saved": 0.0, "caused": 0.0, "runs": len(runs),
           "calm_runs": 0, "false_in_calm": 0}
    for t, p, y, lead in runs:
        calm = not np.any(y)
        out["calm_runs"] += calm
        acted, streak, last = -math.inf, 0, -math.inf
        for i in range(len(t)):
            if t[i] < acted + window:
                streak, last = 0, t[i]
                continue
            if p[i] < tau or t[i] - last > gap:
                streak = 0
            last = t[i]
            if p[i] >= tau:
                streak += 1
            if p[i] >= tau and streak >= k:
                acted, streak = t[i], 0
                out["actions"] += 1
                if y[i]:
                    out["true"] += 1
                    out["saved"] += p_save[lead_bin(lead[i])]
                else:
                    out["false"] += 1
                    out["caused"] += p_cause
                    out["false_in_calm"] += calm
    return out


GATE_NET = "people_net.json"        # ADR-054: the people network of ADR-046, run for the gate only (config/)


class Recorder(mpol.Chooser):
    """The planner's own choice (the hand cost, ties to the committed manoeuvre), with the gated chooser's inputs of
    that choice recorded at every decision. v2 (ADR-054): `gate_inputs_v2`, with the people network run for the gate
    (the harness reads `gate_predictor`; the planner is unchanged)."""

    def __init__(self, v2=False):
        super().__init__(None)
        self.rows, self.times = [], []
        self.v2 = v2
        self.gate_predictor = os.path.join(mpol.CONFIG_DIR, GATE_NET) if v2 else None

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now):
        cands = cands[:mpol.MAX_CANDS]
        a = super().__call__(planner, cands, robot, pts, tracks, free, v_now)
        f = mpol.gate_inputs_v2 if self.v2 else mpol.gate_inputs
        self.rows.append(f(planner, cands, robot, pts, tracks, free, v_now, only=[a])[0])
        self.times.append(self.t)
        return a


def width(v2):
    return mpol.CTX + mpol.CAND + 12 + (9 if v2 else 0)


def drive(job):
    import benchmark_v2 as bv
    import scenario_harness as sh
    from warehouse_eval import scenario_geometry as geo
    m, k, mode = job[:3]
    v2 = len(job) > 3 and job[3] == "v2"
    try:
        site = bv.make_site(m)
    except RuntimeError:
        return None
    seed = m * 1000 + k
    ws = bv.situation(site, seed, mode)
    limit = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    rec, keep = Recorder(v2), {}
    res = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre', chooser=rec,
                 keep=keep)
    ct = [tc for (tc, _w), _v in keep.get("contacts", [])]
    y, lead = label_decisions(rec.times, ct)
    return {"job": job, "X": np.array(rec.rows, np.float32).reshape(-1, width(v2)),
            "t": np.array(rec.times, np.float32), "y": y, "lead": lead, "contacts": len(ct), "ok": bool(res["ok"]),
            "t_run": float(res["t"])}


def save(path, runs):
    if not runs:
        return 0
    n = np.array([len(r["t"]) for r in runs])
    np.savez_compressed(
        path + ".tmp.npz", X=np.concatenate([r["X"] for r in runs]), t=np.concatenate([r["t"] for r in runs]),
        y=np.concatenate([r["y"] for r in runs]), lead=np.concatenate([r["lead"] for r in runs]),
        run=np.repeat(np.arange(len(runs)), n), jobs=np.array([list(r["job"]) for r in runs], dtype=object).astype(str),
        run_contacts=np.array([r["contacts"] for r in runs]), run_ok=np.array([r["ok"] for r in runs]),
        run_t=np.array([r["t_run"] for r in runs]))
    os.replace(path + ".tmp.npz", path)
    return int(n.sum())


def jobs_for(n, seed, inputs="v1"):
    rng = random.Random(seed)
    out = []
    while len(out) < n:
        m = rng.randrange(*TRAIN_MAPS)
        if m in HELD_MAPS:
            continue
        job = (m, rng.randrange(1000), ("blind", "mixed")[len(out) % 2])
        out.append(job + ("v2",) if inputs == "v2" else job)
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--runs", type=int, default=4000)
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--seed", type=int, default=53)
    p.add_argument("--stop-at", type=float, default=None, help="Unix time: no more runs after it; what is done is saved")
    p.add_argument("--inputs", choices=("v1", "v2"), default="v1",
                   help="v2: gate_inputs_v2 with the people network run for the gate (ADR-054)")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "dense.npz")
    t0, runs = time.time(), []
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        for r in pool.imap_unordered(drive, jobs_for(args.runs, args.seed, args.inputs)):
            if r is not None:
                runs.append(r)
                if len(runs) % 100 == 0:
                    n = save(path, runs)
                    print("%d runs, %d decisions (%.0f s)" % (len(runs), n, time.time() - t0), flush=True)
            if args.stop_at is not None and time.time() >= args.stop_at:
                print("stopped at the time limit after %d runs" % len(runs), flush=True)
                pool.terminate()
                break
    n = save(path, runs)
    summary = {"runs": len(runs), "decisions": n, "contact_runs": sum(1 for r in runs if r["contacts"]),
               "danger_decisions": int(sum(int(r["y"].sum()) for r in runs)), "seconds": round(time.time() - t0)}
    with open(os.path.join(args.out, "dense.json"), "w") as f:
        json.dump(summary, f, indent=1)
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
