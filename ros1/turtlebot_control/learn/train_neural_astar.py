"""Train and judge Neural A* for ADR-059 (PyTorch, CPU).

    python train_neural_astar.py --data <R>/nastar1 --out <R>/nastar1 [--seeds 1 2 3] [--threads 4] [--smoke]

<data> holds train.npz, stop.npz, held.npz and real.npz from neural_astar_data.py. For each seed: training on the
L1 distance between expanded cells and the optimal path (searches limited to TMAX_TRAIN of the cells), early stopping
on the early-stopping set; the seed with the lowest early-stopping loss is used. Then Neural A*, classical A* and
best-first search on the training, held-out and real sets: Opt, Exp, Hmean, path length ratio, wall time; and the
rule of ADR-059. Writes report.json, encoder_seed<k>.pt and examples.npz (a few held-out problems, for figures).
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import neural_astar as na  # noqa: E402
import neural_astar_data as nd  # noqa: E402

LR, BATCH, MAX_EPOCHS, PATIENCE, TMAX_TRAIN = 1e-3, 64, 60, 6, 0.25
EVAL_BATCH = 100
RULE = {"exp_min": 0.20, "ratio_max": 1.05}


def load(path):
    d = dict(np.load(path, allow_pickle=True))
    return {k: (torch.tensor(d[k]) if k in ("maps", "starts", "goals", "paths") else d[k]) for k in d}


def subset(d, idx):
    return {k: v[idx] for k, v in d.items()}


def loss_on(enc, d, tmax=TMAX_TRAIN):
    enc.eval()
    tot, n = 0.0, len(d["opt_len"])
    with torch.no_grad():
        for s in range(0, n, EVAL_BATCH):
            b = slice(s, s + EVAL_BATCH)
            cost = enc(d["maps"][b], d["starts"][b], d["goals"][b])
            hist = na.search(cost, d["maps"][b], d["starts"][b], d["goals"][b], tmax=tmax)[0]
            tot += float((hist - d["paths"][b]).abs().mean((1, 2)).sum())
    return tot / n


def train(tr, st, seed, log):
    torch.manual_seed(seed)
    rng = np.random.RandomState(seed)
    enc = na.Encoder()
    opt = torch.optim.Adam(enc.parameters(), lr=LR)
    best, best_state, since, n = np.inf, None, 0, len(tr["opt_len"])
    for ep in range(MAX_EPOCHS):
        enc.train()
        t0, run = time.time(), 0.0
        perm = rng.permutation(n)
        for s in range(0, n, BATCH):
            b = perm[s:s + BATCH]
            cost = enc(tr["maps"][b], tr["starts"][b], tr["goals"][b])
            hist = na.search(cost, tr["maps"][b], tr["starts"][b], tr["goals"][b], tmax=TMAX_TRAIN)[0]
            loss = (hist - tr["paths"][b]).abs().mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            run += loss.item() * len(b)
        v = loss_on(enc, st)
        log("seed %d epoch %d: training L1 %.4f, early-stopping L1 %.4f (%.0f s)" % (seed, ep, run / n, v, time.time() - t0))
        if v < best - 1e-5:
            best, best_state, since = v, {k: x.clone() for k, x in enc.state_dict().items()}, 0
        else:
            since += 1
            if since >= PATIENCE:
                break
    enc.load_state_dict(best_state)
    enc.eval()
    return enc, best


def run_search(d, enc=None, g_ratio=na.G_RATIO):
    """Per problem: nodes expanded, path length (moves), solved."""
    E, L, S = [], [], []
    with torch.no_grad():
        for s in range(0, len(d["opt_len"]), EVAL_BATCH):
            b = slice(s, s + EVAL_BATCH)
            m, st, go = d["maps"][b], d["starts"][b], d["goals"][b]
            if enc is None:
                hist, _p, solved, length = na.vanilla(m, st, go, g_ratio=g_ratio)
            else:
                hist, _p, solved, length = na.search(enc(m, st, go), m, st, go)
            E.append(hist.flatten(1).sum(1).numpy()), L.append(length.numpy()), S.append(solved.numpy())
    return np.concatenate(E), np.concatenate(L), np.concatenate(S)


def metrics(d, res, astar):
    E, L, S = res
    Ea, La, _Sa = astar
    opt_len = d["opt_len"]
    assert (La == opt_len).all(), "classical A* must be optimal"
    opt = np.where(S, L == opt_len, False).astype(float)
    exp = np.maximum(0.0, 1.0 - E / Ea)
    ratio = np.where(S, L / np.maximum(1, opt_len), np.nan)
    mo, me = float(opt.mean()), float(exp.mean())
    return {"problems": int(len(opt_len)), "solved": int(S.sum()), "opt": mo, "exp": me,
            "hmean": 2 * mo * me / (mo + me) if mo + me > 0 else 0.0, "ratio_mean": float(np.nanmean(ratio)),
            "ratio_p90": float(np.nanpercentile(ratio, 90)), "expanded_mean": float(E.mean()),
            "astar_expanded_mean": float(Ea.mean())}


def wall_times(d, enc, n=50):
    """Seconds per problem, one at a time: Neural A* (encoder + search), the encoder alone, A* through the same tensor
    search, and classical A* with a heap (neural_astar_data.astar_expansions)."""
    out = {"neural": [], "encoder": [], "astar_tensor": [], "astar_heap": []}
    with torch.no_grad():
        for k in range(min(n, len(d["opt_len"]))):
            m, s, g = d["maps"][k:k + 1], d["starts"][k:k + 1], d["goals"][k:k + 1]
            t0 = time.perf_counter()
            cost = enc(m, s, g)
            t1 = time.perf_counter()
            na.search(cost, m, s, g)
            t2 = time.perf_counter()
            na.vanilla(m, s, g)
            t3 = time.perf_counter()
            free = m[0].numpy() > 0.5
            sc = tuple(int(x) for x in np.argwhere(s[0].numpy() > 0.5)[0])
            gc = tuple(int(x) for x in np.argwhere(g[0].numpy() > 0.5)[0])
            nd.astar_expansions(free, sc, gc)
            t4 = time.perf_counter()
            out["neural"].append(t2 - t0), out["encoder"].append(t1 - t0)
            out["astar_tensor"].append(t3 - t2), out["astar_heap"].append(t4 - t3)
    return {k: float(np.median(v)) for k, v in out.items()}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--data", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--smoke", action="store_true", help="a few problems and 2 epochs, to check the chain")
    args = p.parse_args()
    torch.set_num_threads(args.threads)
    os.makedirs(args.out, exist_ok=True)
    logf = open(os.path.join(args.out, "train_log.txt"), "a")

    def log(msg):
        print(msg, flush=True)
        logf.write(msg + "\n")
        logf.flush()

    sets = {k: load(os.path.join(args.data, k + ".npz")) for k in ("train", "stop", "held", "real")}
    if args.smoke:
        global MAX_EPOCHS
        MAX_EPOCHS = 2
        sets = {k: subset(v, np.arange(min(64, len(v["opt_len"])))) for k, v in sets.items()}
    for k, v in sets.items():
        log("%s: %d problems, mean optimal length %.1f moves" % (k, len(v["opt_len"]), v["opt_len"].mean()))
    t0 = time.time()
    models = {}
    for seed in args.seeds:
        enc, best = train(sets["train"], sets["stop"], seed, log)
        torch.save(enc.state_dict(), os.path.join(args.out, "encoder_seed%d.pt" % seed))
        models[seed] = (enc, best)
        log("seed %d: lowest early-stopping L1 %.5f (%.0f s so far)" % (seed, best, time.time() - t0))
    chosen = min(models, key=lambda s: models[s][1])
    report = {"chosen_seed": chosen, "early_stopping_l1": {s: models[s][1] for s in models}, "sets": {}}
    for name in ("train", "held", "real"):
        d = sets[name]
        astar = run_search(d)
        row = {"best_first": metrics(d, run_search(d, g_ratio=0.0), astar)}
        for seed, (enc, _b) in models.items():
            row["neural_seed%d" % seed] = metrics(d, run_search(d, enc), astar)
        report["sets"][name] = row
        for k, m in row.items():
            log("%-5s %-16s Opt %5.1f %% | Exp %5.1f %% | Hmean %5.1f | length ratio mean %.3f p90 %.3f | expanded %.0f "
                "(A* %.0f) | solved %d of %d" % (name, k, 100 * m["opt"], 100 * m["exp"], 100 * m["hmean"],
                                                 m["ratio_mean"], m["ratio_p90"], m["expanded_mean"],
                                                 m["astar_expanded_mean"], m["solved"], m["problems"]))
    enc = models[chosen][0]
    report["wall_s"] = wall_times(sets["held"], enc)
    log("wall time per problem, ms (median, this CPU): %s" % {k: round(v * 1000, 2) for k, v in report["wall_s"].items()})
    h = report["sets"]["held"]
    nm = h["neural_seed%d" % chosen]
    rule = {"exp": nm["exp"] >= RULE["exp_min"], "ratio": nm["ratio_mean"] <= RULE["ratio_max"],
            "beats_best_first": nm["hmean"] > h["best_first"]["hmean"]}
    report["rule"] = rule
    report["verdict"] = "GENERALISES" if all(rule.values()) else "DOES NOT GENERALISE"
    log("ADR-059 rule (held out 2050-2149, seed %d): Exp %.1f %% >= 20: %s; length ratio %.3f <= 1.05: %s; Hmean %.1f > "
        "best-first %.1f: %s -> %s" % (chosen, 100 * nm["exp"], rule["exp"], nm["ratio_mean"], rule["ratio"],
                                       100 * nm["hmean"], 100 * h["best_first"]["hmean"], rule["beats_best_first"],
                                       report["verdict"]))
    with torch.no_grad():             # a few held-out problems for figures
        d = subset(sets["held"], np.arange(min(8, len(sets["held"]["opt_len"]))))
        cost = enc(d["maps"], d["starts"], d["goals"])
        hn, pn, _s, _l = na.search(cost, d["maps"], d["starts"], d["goals"])
        ha, pa, _s2, _l2 = na.vanilla(d["maps"], d["starts"], d["goals"])
    np.savez_compressed(os.path.join(args.out, "examples.npz"), maps=d["maps"].numpy(), starts=d["starts"].numpy(),
                        goals=d["goals"].numpy(), cost=cost.numpy(), hist_neural=hn.numpy(), path_neural=pn.numpy(),
                        hist_astar=ha.numpy(), path_astar=pa.numpy())
    with open(os.path.join(args.out, "report.json"), "w") as f:
        json.dump(report, f, indent=1)
    log("done (%.0f s)" % (time.time() - t0))


if __name__ == "__main__":
    main()
