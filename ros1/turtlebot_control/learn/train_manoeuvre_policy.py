"""Train the manoeuvre choice by reinforcement learning (ADR-048): PPO in PyTorch, the runs in the offline harness.

Each iteration, a pool of processes drives runs in random training warehouses (1000 to 1999) with the current
policy, sampling its choices (`manoeuvre_policy.Chooser`). After each run the reward of every decision is read from
the run's traces (`rewards_of`): time lost, contacts, closeness, turning on the spot, changes of manoeuvre. PPO then
makes the choices that were followed by more reward than expected more likely. Every `--eval-every` iterations the
policy, taking its best score, drives the validation warehouses 2020 to 2029 (rule 1 of ADR-048) and is saved.

Windows, the PyTorch environment (the harness gives the same results there as in WSL, ADR-048):

    %USERPROFILE%\\torch-env\\Scripts\\python.exe ros1\\turtlebot_control\\learn\\train_manoeuvre_policy.py --out <folder>
        [--hours 8] [--jobs 6] [--runs 120] [--eval-every 10] [--eval-per-map 10]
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
import torch
from torch import nn

HERE = os.path.dirname(os.path.abspath(__file__))
ROS1 = os.path.abspath(os.path.join(HERE, "..", ".."))
PATHS = [os.path.join(ROS1, "turtlebot_control", "test"), os.path.join(ROS1, "turtlebot_control", "scripts"),
         os.path.join(ROS1, "warehouse_eval", "src"), os.path.join(ROS1, "warehouse_mission", "src")]
for _p in PATHS:
    if _p not in sys.path:
        sys.path.insert(0, _p)

import manoeuvre_policy as mpol  # noqa: E402
from lane_shift import project, resample  # noqa: E402

# reward (ADR-048, decision 4)
V_NOMINAL = 0.26
CONTACT_R = -50.0
CLOSE_R, CLOSE_M = -5.0, 0.4
SPIN_R, SWITCH_R, ABORT_R = -0.5, -0.5, -50.0
GAMMA, LAMBDA = 0.95, 0.95       # discount per second; GAE
SEGMENT_S = 10.0                 # a decision more than this after the last one starts a new encounter
ROBOT_R = 0.257
TRAIN_MAPS = (1000, 2000)
EVAL_FIRST_MAP, EVAL_MAPS = 2020, 10


def _init():
    for p in PATHS:
        if p not in sys.path:
            sys.path.insert(0, p)
    os.chdir(PATHS[0])


# ---------------------------------------------------------------- the reward, read from a run's traces

def rewards_of(log, keep, result):
    """Per decision of the log: (reward, seconds to the next decision or inf where the encounter ends). The rewards
    of each 20 Hz control step go to the last decision before it, up to SEGMENT_S after it."""
    times = [d[0] for d in log]
    n = len(times)
    r = np.zeros(n)
    nxt = np.full(n, math.inf)
    for i in range(n - 1):
        if times[i + 1] - times[i] <= SEGMENT_S:
            nxt[i] = times[i + 1] - times[i]
    if n == 0:
        return r, nxt
    for i, d in enumerate(log):
        if not d[6]:
            r[i] += SWITCH_R

    def owner(t):
        k = int(np.searchsorted(times, t, side="right")) - 1
        return k if (k >= 0 and t - times[k] <= SEGMENT_S) else None

    route = resample(keep["route"])
    poses, cmds, workers = keep["poses"], keep["cmds"], keep["workers"]
    radii = [w["radius_m"] for w in keep["specs"]]
    s_prev = None
    for j in range(len(poses)):
        t, x, y, _yaw = poses[j]
        s = project(route, (x, y))[0]
        if s_prev is not None:
            k = owner(t)
            if k is not None:
                dt = t - poses[j - 1][0]
                lost = dt - (s - s_prev) / V_NOMINAL
                gap = min((math.hypot(p[0] - x, p[1] - y) - ROBOT_R - rr for p, rr in zip(workers[j][1], radii)
                           if p is not None), default=math.inf)
                v, w = cmds[j][1], cmds[j][2]
                r[k] += -lost + CLOSE_R * max(0.0, CLOSE_M - max(0.0, gap)) / CLOSE_M * dt
                if abs(v) < 0.02 and abs(w) > 0.3:
                    r[k] += SPIN_R * dt
        s_prev = s
    for (tc, _w), _verdict in keep["contacts"]:
        k = owner(tc)
        if k is not None:
            r[k] += CONTACT_R
    if result.get("why") == "recovery":
        r[n - 1] += ABORT_R
    return r, nxt


# ---------------------------------------------------------------- the runs (in the pool's processes)

def run_one(job):
    """job: (set name, map seed, situation, class, policy file, sample, rng seed) -> summary, or with sample
    (summary, the decisions and their rewards); None when the warehouse has no route."""
    import benchmark_v2 as bv
    import scenario_harness as sh
    from warehouse_eval import scenario_geometry as geo
    name, map_seed, k, mode, policy_path, sample, rng_seed = job
    try:
        site = bv.make_site(map_seed)
    except RuntimeError:
        return None
    seed = map_seed * 1000 + k
    ws = bv.situation(site, seed, mode)
    limit = 60.0 + geo.polyline_length(site.route) / 0.26 * 2.0
    pol = mpol.Policy.load(policy_path)
    ch = mpol.Chooser(pol, sample=sample, rng=np.random.default_rng(rng_seed), record=sample)
    keep = {} if sample else None
    res = sh.run('generated', seed, None, limit_s=limit, workers=ws, site=site, interaction='manoeuvre', chooser=ch,
                 keep=keep)
    summary = {"map": map_seed, "k": k, "mode": mode, "ok": res["ok"], "contacts": res["contacts"],
               "avoidable_moving": res["avoidable_moving"], "t": res["t"], "stopped_s": res["stopped_s"],
               "why": res.get("why")}
    if not sample:
        return summary
    if not ch.log:
        return summary, None
    rew, nxt = rewards_of(ch.log, keep, res)
    dec = {
        "ctx": np.array([d[1] for d in ch.log], dtype=np.float32),
        "cands": [d[2].astype(np.float32) for d in ch.log],
        "costs": [d[3].astype(np.float32) for d in ch.log],
        "a": np.array([d[4] for d in ch.log], dtype=np.int64),
        "logp": np.array([d[5] for d in ch.log], dtype=np.float32),
        "r": rew.astype(np.float32), "next": nxt.astype(np.float32),
    }
    return summary, dec


# ---------------------------------------------------------------- the network

class Net(nn.Module):
    """cost: how the hand cost enters the score, "linear" (ADR-048) or "log" (ADR-049, manoeuvre_policy.log_cost)."""

    def __init__(self, hidden=64, t0=0.5, cost="linear"):
        super().__init__()
        self.cost = cost
        n_in = mpol.CTX + mpol.CAND
        self.f = nn.Sequential(nn.Linear(n_in, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                               nn.Linear(hidden, 1))
        nn.init.zeros_(self.f[4].weight)       # untrained: the manoeuvre planner itself
        nn.init.zeros_(self.f[4].bias)
        self.log_t = nn.Parameter(torch.tensor(math.log(t0)))   # T: at 1 the samples were too random (smoke test)
        self.v = nn.Sequential(nn.Linear(mpol.CTX + 2, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                               nn.Linear(hidden, 1))

    def logits(self, ctx, cands, costs, mask):
        b, k, _ = cands.shape
        h = torch.cat([ctx.unsqueeze(1).expand(b, k, ctx.shape[1]), cands], dim=2)
        s = -self.base(costs) / self.log_t.exp() + self.f(h).squeeze(2)
        return s.masked_fill(~mask, -1e9)

    def base(self, costs):
        return torch.sign(costs) * torch.log1p(costs.abs()) if self.cost == "log" else costs

    def value(self, ctx, costs, mask):
        best = costs.masked_fill(~mask, 1e9).min(1).values.clamp(max=mpol.COST_CLIP) / 10.0
        n = mask.float().sum(1) / 32.0
        return self.v(torch.cat([ctx, best.unsqueeze(1), n.unsqueeze(1)], dim=1)).squeeze(1)


def export(net, path, example=None):
    lin = [net.f[0], net.f[2], net.f[4]]
    doc = {"about": "manoeuvre policy of ADR-048 / ADR-049, trained by learn/train_manoeuvre_policy.py or "
                    "learn/train_from_search.py",
           "ctx": mpol.CTX, "cand": mpol.CAND, "log_t": float(net.log_t.item()), "cost": net.cost,
           "f": [{"w": l.weight.detach().numpy().astype(float).round(7).tolist(),
                  "b": l.bias.detach().numpy().astype(float).round(7).tolist()} for l in lin]}
    if example is not None:                 # inputs and PyTorch's scores, for the numpy test
        ctx, cands, costs = example
        with torch.no_grad():
            s = net.logits(ctx[None], cands[None], costs[None], torch.ones(1, cands.shape[0], dtype=torch.bool))[0]
        doc["example"] = {"ctx": ctx.tolist(), "cands": cands.tolist(), "costs": costs.tolist(), "scores": s.tolist()}
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(tmp, path)


# ---------------------------------------------------------------- PPO

def batch_of(decs):
    """The decisions of an iteration as padded tensors, with advantages and returns filled in later."""
    n = sum(len(d["a"]) for d in decs)
    kmax = max(c.shape[0] for d in decs for c in d["cands"])
    ctx = torch.zeros(n, mpol.CTX)
    cands = torch.zeros(n, kmax, mpol.CAND)
    costs = torch.zeros(n, kmax)
    mask = torch.zeros(n, kmax, dtype=torch.bool)
    a = torch.zeros(n, dtype=torch.long)
    logp = torch.zeros(n)
    i = 0
    spans = []
    for d in decs:
        m = len(d["a"])
        ctx[i:i + m] = torch.from_numpy(d["ctx"])
        for j in range(m):
            kk = d["cands"][j].shape[0]
            cands[i + j, :kk] = torch.from_numpy(d["cands"][j])
            costs[i + j, :kk] = torch.from_numpy(d["costs"][j])
            mask[i + j, :kk] = True
        a[i:i + m] = torch.from_numpy(d["a"])
        logp[i:i + m] = torch.from_numpy(d["logp"])
        spans.append((i, m, d["r"], d["next"]))
        i += m
    return ctx, cands, costs, mask, a, logp, spans


def advantages(values, spans):
    """GAE over each run's decisions, discounted by the seconds between them; an encounter's last decision has no
    successor."""
    adv = torch.zeros_like(values)
    v = values.numpy()
    out = adv.numpy()
    for i, m, r, nxt in spans:
        last = 0.0
        for j in range(m - 1, -1, -1):
            if math.isfinite(nxt[j]) and j + 1 < m:
                g = GAMMA ** float(nxt[j])
                delta = r[j] + g * v[i + j + 1] - v[i + j]
                last = delta + g * LAMBDA * last
            else:
                last = r[j] - v[i + j]
            out[i + j] = last
    return adv


def ppo_update(net, opt, data, epochs=4, minibatch=256, clip=0.2, ent=0.003, vcoef=0.5):
    ctx, cands, costs, mask, a, logp_old, spans = data
    with torch.no_grad():
        values = net.value(ctx, costs, mask) * 10.0
    adv = advantages(values, spans)
    ret = adv + values
    adv_n = (adv - adv.mean()) / (adv.std() + 1e-8)
    n = len(a)
    stats = {"kl": [], "clip": [], "ent": [], "vloss": []}
    for _e in range(epochs):
        perm = torch.randperm(n)
        for s in range(0, n, minibatch):
            idx = perm[s:s + minibatch]
            lg = net.logits(ctx[idx], cands[idx], costs[idx], mask[idx])
            lsm = torch.log_softmax(lg, dim=1)
            lp = lsm.gather(1, a[idx].view(-1, 1)).squeeze(1)
            ratio = (lp - logp_old[idx]).exp()
            l1 = ratio * adv_n[idx]
            l2 = ratio.clamp(1 - clip, 1 + clip) * adv_n[idx]
            p = lsm.exp()
            entropy = -(p * lsm.masked_fill(~mask[idx], 0.0)).sum(1).mean()
            v = net.value(ctx[idx], costs[idx], mask[idx])
            vloss = ((v - ret[idx] / 10.0) ** 2).mean()
            loss = -torch.min(l1, l2).mean() + vcoef * vloss - ent * entropy
            opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 0.5)
            opt.step()
            with torch.no_grad():
                stats["kl"].append((logp_old[idx] - lp).mean().item())
                stats["clip"].append(((ratio - 1).abs() > clip).float().mean().item())
                stats["ent"].append(entropy.item())
                stats["vloss"].append(vloss.item())
    return {k: float(np.mean(v)) for k, v in stats.items()}


# ---------------------------------------------------------------- rule 1: the checkpoints on validation warehouses

def evaluate(pool, policy_path, per_map):
    jobs = [("val", EVAL_FIRST_MAP + m, k, mode, policy_path, False, 0) for mode in ("blind", "mixed")
            for m in range(EVAL_MAPS) for k in range(per_map)]
    res = [r for r in pool.map(run_one, jobs, chunksize=1) if r is not None]
    out = {}
    for mode in ("blind", "mixed"):
        rs = [r for r in res if r["mode"] == mode]
        st = sorted(r["stopped_s"] for r in rs)
        out[mode] = {"n": len(rs), "contact_runs": sum(1 for r in rs if r["contacts"]),
                     "avoidable_moving_runs": sum(1 for r in rs if r["avoidable_moving"]),
                     "reached": sum(1 for r in rs if r["ok"]), "stopped_p90": st[int(0.9 * len(st))] if st else 0.0,
                     "t_mean": float(np.mean([r["t"] for r in rs])) if rs else 0.0}
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--hours", type=float, default=8.0)
    p.add_argument("--iters", type=int, default=100000)
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--runs", type=int, default=120, help="runs per iteration, half per worker class")
    p.add_argument("--eval-every", type=int, default=10)
    p.add_argument("--eval-per-map", type=int, default=10)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--resume", action="store_true")
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    torch.manual_seed(args.seed)
    rng = random.Random(args.seed)
    net = Net()
    opt = torch.optim.Adam(net.parameters(), lr=args.lr)
    start_it = 0
    state_file = os.path.join(args.out, "state.pt")
    if args.resume and os.path.exists(state_file):
        st = torch.load(state_file)
        net.load_state_dict(st["net"])
        opt.load_state_dict(st["opt"])
        start_it = st["it"] + 1
        rng.setstate(st["rng"])
    log_path = os.path.join(args.out, "log.jsonl")
    current = os.path.join(args.out, "current.json")
    export(net, current)
    t_end = time.time() + args.hours * 3600.0
    ctx_pool = multiprocessing.get_context("spawn")
    with ctx_pool.Pool(args.jobs, initializer=_init) as pool:
        if start_it == 0:
            ev = evaluate(pool, current, args.eval_per_map)
            export(net, os.path.join(args.out, "policy_it0000.json"))
            with open(log_path, "a") as f:
                f.write(json.dumps({"it": 0, "eval": ev}) + "\n")
            print("it 0 (the manoeuvre planner itself) eval %s" % json.dumps(ev), flush=True)
            start_it = 1
        it = start_it
        while it <= args.iters and time.time() < t_end:
            t0 = time.time()
            jobs = [("train", rng.randrange(*TRAIN_MAPS), rng.randrange(1000), ("blind", "mixed")[j % 2], current,
                     True, rng.randrange(1 << 30)) for j in range(args.runs)]
            out = [o for o in pool.map(run_one, jobs, chunksize=1) if o is not None]
            sums = [o[0] for o in out]
            decs = [o[1] for o in out if o[1] is not None]
            t_run = time.time() - t0
            if not decs:
                it += 1
                continue
            data = batch_of(decs)
            st = ppo_update(net, opt, data)
            export(net, current, (data[0][0], data[1][0][data[3][0]], data[2][0][data[3][0]]))
            n_dec = len(data[4])
            rec = {"it": it, "runs": len(sums), "decisions": n_dec,
                   "reward_per_run": float(sum(float(d["r"].sum()) for d in decs) / len(sums)),
                   "contact_runs": {m: sum(1 for s in sums if s["mode"] == m and s["contacts"]) for m in ("blind", "mixed")},
                   "t_mean": float(np.mean([s["t"] for s in sums])), "T": float(net.log_t.exp().item()),
                   "s_runs": round(t_run, 1), "s_total": round(time.time() - t0, 1)}
            rec.update(st)
            if it % args.eval_every == 0:
                cp = os.path.join(args.out, "policy_it%04d.json" % it)
                export(net, cp)
                rec["eval"] = evaluate(pool, cp, args.eval_per_map)
            with open(log_path, "a") as f:
                f.write(json.dumps(rec) + "\n")
            print("it %d: %d runs, %d decisions, reward/run %.1f, contact runs %s, T %.2f, kl %.4f, clip %.2f, "
                  "entropy %.2f (%.0f s)%s" % (it, rec["runs"], n_dec, rec["reward_per_run"], rec["contact_runs"],
                                               rec["T"], st["kl"], st["clip"], st["ent"], rec["s_total"],
                                               ("  EVAL " + json.dumps(rec["eval"])) if "eval" in rec else ""),
                  flush=True)
            torch.save({"net": net.state_dict(), "opt": opt.state_dict(), "it": it, "rng": rng.getstate()}, state_file)
            it += 1


if __name__ == "__main__":
    main()
