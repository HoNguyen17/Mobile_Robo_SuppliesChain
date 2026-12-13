"""Train the gate of ADR-053 (PyTorch on Windows or WSL), check it per run, export it, and run the closed-loop check
and rule 1.

Risk: an ensemble of RISK_MEMBERS networks trained on the dense data of `dense_risk_data.py` (every decision of the
planner's own runs), each on a bootstrap of runs with early stopping on runs held back from it; the risk of a decision
is the smallest member's. Rescue: as ADR-052, on the search labels. The gate acts when the risk is at least tau at k
consecutive decisions; tau and k are chosen on runs held back by the most of (expected saved - 2 x expected caused),
scored by `dense_risk_data.simulate_gate` with p_save (by lead) and p_cause from out-of-fold rescue picks.

    python train_dense_gate.py --dense dense1/dense.npz --labels search1/labels_round1.npz speed1/labels_round1.npz
        early1/labels_round{1,2,3,4}.npz --ttp search1/labels_round1.npz --out dense1/gate.json
        [--check] [--train-check] [--evaluate] [--jobs 7]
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
import train_gated as G  # noqa: E402
import dense_risk_data as dr  # noqa: E402
from feature_check import auc  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402

RISK_MEMBERS, HIDDEN, WD, LR = 5, 64, 1e-2, 1e-3
MAX_EPOCHS, PATIENCE, BATCH = 30, 4, 1024
STOP_SHARE, BACK_SHARE = 0.15, 0.2
TAU_GRID = [round(x, 2) for x in np.arange(0.05, 0.96, 0.05)] + [0.97, 0.98, 0.99, 1.01]
K_GRID = (1, 2, 3, 5)
WINDOW_S = mpol.GatedChooser.WINDOW_S
GAP_S = mpol.GatedChooser.PERSIST_GAP_S


# ------------------------------------------------------------------------------------------------- dense data, risk
def load_dense(paths):
    X, y, lead, t, run = [], [], [], [], []
    off = 0
    for p in paths:
        d = dict(np.load(p, allow_pickle=True))
        X.append(d["X"]), y.append(d["y"]), lead.append(d["lead"]), t.append(d["t"]), run.append(d["run"] + off)
        off += int(d["run"].max()) + 1
    X, y, lead, t, run = (np.concatenate(a) for a in (X, y, lead, t, run))
    by_run = {}
    for i, r in enumerate(run):
        by_run.setdefault(int(r), []).append(i)
    return {"X": X.astype(np.float32), "y": y.astype(np.float32), "lead": lead, "t": t,
            "by_run": {r: np.array(v) for r, v in by_run.items()}}


def rows_of(D, runs):
    return np.concatenate([D["by_run"][r] for r in runs]) if len(runs) else np.zeros(0, int)


def _net(n_in):
    return torch.nn.Sequential(torch.nn.Linear(n_in, HIDDEN), torch.nn.ReLU(), torch.nn.Linear(HIDDEN, HIDDEN),
                               torch.nn.ReLU(), torch.nn.Linear(HIDDEN, 1))


def train_member(D, runs, seed):
    """One risk network: a bootstrap of `runs`, early stopping on STOP_SHARE of them held back (by run)."""
    rng = np.random.RandomState(seed)
    torch.manual_seed(seed)
    runs = np.array(sorted(runs))
    stop = rng.choice(runs, max(1, int(STOP_SHARE * len(runs))), replace=False)
    fit = np.setdiff1d(runs, stop)
    rows, srows = rows_of(D, rng.choice(fit, len(fit), replace=True)), rows_of(D, stop)
    X, y = torch.tensor(D["X"][rows]), torch.tensor(D["y"][rows])
    mu, sd = X.mean(0), X.std(0) + 1e-6
    Xn, Xs, ys = (X - mu) / sd, (torch.tensor(D["X"][srows]) - mu) / sd, torch.tensor(D["y"][srows])
    net = _net(X.shape[1])
    opt = torch.optim.Adam(net.parameters(), lr=LR, weight_decay=WD)
    lossf = torch.nn.BCEWithLogitsLoss()
    best, best_state, since = np.inf, None, 0
    for _ep in range(MAX_EPOCHS):
        perm = torch.randperm(len(Xn))
        for s in range(0, len(Xn), BATCH):
            b = perm[s:s + BATCH]
            loss = lossf(net(Xn[b]).squeeze(1), y[b])
            opt.zero_grad()
            loss.backward()
            opt.step()
        with torch.no_grad():
            v = float(lossf(net(Xs).squeeze(1), ys))
        if v < best - 1e-5:
            best, best_state, since = v, {k: x.clone() for k, x in net.state_dict().items()}, 0
        else:
            since += 1
            if since >= PATIENCE:
                break
    net.load_state_dict(best_state)
    return net, mu, sd


def train_ensemble(D, runs, seed):
    return [train_member(D, runs, seed * 100 + m) for m in range(RISK_MEMBERS)]


def risk(ens, X):
    with torch.no_grad():
        Xt = torch.tensor(X)
        return np.min(np.stack([torch.sigmoid(n((Xt - mu) / sd)).squeeze(1).numpy() for n, mu, sd in ens]), 0)


def run_tuples(D, runs, p_all):
    return [(D["t"][D["by_run"][r]], p_all[D["by_run"][r]], D["y"][D["by_run"][r]], D["lead"][D["by_run"][r]])
            for r in runs]


def choose(tuples, p_save, p_cause):
    best = None
    for k in K_GRID:
        for tau in TAU_GRID:
            o = dr.simulate_gate(tuples, tau, k, p_save, p_cause, WINDOW_S, GAP_S)
            g = o["saved"] - 2.0 * o["caused"]
            if best is None or g > best[0] + 1e-9 or (abs(g - best[0]) <= 1e-9 and o["actions"] < best[2]):
                best = (g, (tau, k), o["actions"])
    return best[1]


def risk_report(name, D, rows, p):
    y = D["y"][rows]
    top = p >= np.quantile(p, 0.99)
    return "%-9s decisions %7d (danger %5.1f %%) | risk AUC %.3f | danger in the top 1 %%: %5.1f %%" % (
        name, len(rows), 100 * y.mean(), auc(p, y), 100 * y[top].mean())


# ------------------------------------------------------------------------------------------------- rescue, p_save
def rescue_and_rates(lab, ttp_path):
    """5-fold by run on the search labels: out-of-fold rescue picks -> p_cause, p_save by lead bin (decisions of the
    file with the lead), and the rescue's training against held-out saver share."""
    C = G.CONTACT
    ttp = np.load(os.path.splitext(ttp_path)[0] + "_ttp.npy") if ttp_path else None
    runs = np.array(sorted({d["run"] + "|" + os.path.dirname(d["path"]) for d in lab}))
    fold_of = dict(zip(runs, np.random.RandomState(3).permutation(len(runs)) % 5))
    key = [d["run"] + "|" + os.path.dirname(d["path"]) for d in lab]
    pick_q, tr_hits = np.full(len(lab), np.nan), []
    for f in range(5):
        tr = [d for d, k in zip(lab, key) if fold_of[k] != f]
        net = G.train_rescue(tr, seed=f)
        n_, mu, sd = net
        with torch.no_grad():
            for i, (d, k) in enumerate(zip(lab, key)):
                if fold_of[k] == f:
                    j = int(n_((torch.tensor(d["X"]) - mu) / sd).squeeze(1).argmax())
                    pick_q[i] = d["q"][j]
            for d in tr:
                if d["q"][d["h"]] <= C < d["q"].max():
                    j = int(n_((torch.tensor(d["X"]) - mu) / sd).squeeze(1).argmax())
                    tr_hits.append(d["q"][j] > C)
    qh = np.array([d["q"][d["h"]] for d in lab])
    danger, savable = qh <= C, np.array([(d["q"][d["h"]] <= C < d["q"].max()) for d in lab])
    p_cause = float(np.mean(pick_q[~danger] <= C))
    held_hit = float(np.mean(pick_q[savable] > C))
    nb = len(dr.LEAD_EDGES) - 1
    saves = [[] for _ in range(nb)]
    if ttp is not None:
        for i, d in enumerate(lab):
            if os.path.normpath(d["path"]) == os.path.normpath(ttp_path) and danger[i]:
                saves[dr.lead_bin(float(ttp[d["i"]]))].append(pick_q[i] > C)
    p_save = [float(np.mean(s)) if len(s) >= 20 else np.nan for s in saves]
    for b in range(nb):                       # a bin with too few decisions takes its nearest bin's share
        if np.isnan(p_save[b]):
            near = [c for c in range(nb) if not np.isnan(p_save[c])]
            p_save[b] = p_save[min(near, key=lambda c: abs(c - b))] if near else 0.0
    print("rescue (search labels %d decisions): picks a saver training %.1f %%, held out %.1f %%; "
          "p_cause (held out, decisions without danger) %.4f" % (len(lab), 100 * np.mean(tr_hits), 100 * held_hit,
                                                                  p_cause), flush=True)
    print("p_save by lead %s s: %s (decisions %s)" % (
        ["%g-%g" % (dr.LEAD_EDGES[b], dr.LEAD_EDGES[b + 1]) for b in range(nb)],
        ["%.3f" % v for v in p_save], [len(s) for s in saves]), flush=True)
    return p_save, p_cause


# ------------------------------------------------------------------------------------------------- pre-check, export
def check(D, p_save, p_cause):
    runs = np.array(sorted(D["by_run"]))
    fold_of = dict(zip(runs, np.random.RandomState(1).permutation(len(runs)) % 5))
    tot = {"actions": 0, "true": 0, "false": 0, "saved": 0.0, "caused": 0.0, "runs": 0, "calm_runs": 0,
           "false_in_calm": 0}
    p_tr_all, r_tr_all, p_te_all, r_te_all = [], [], [], []
    for f in range(5):
        te = [r for r in runs if fold_of[r] == f]
        tr = np.array([r for r in runs if fold_of[r] != f])
        back = np.random.RandomState(f + 7).choice(tr, max(1, int(BACK_SHARE * len(tr))), replace=False)
        fit = np.setdiff1d(tr, back)
        ens = train_ensemble(D, fit, seed=f)
        p_all = np.zeros(len(D["y"]), np.float32)
        used = rows_of(D, np.concatenate([fit, back, te]))
        p_all[used] = risk(ens, D["X"][used])
        tau, k = choose(run_tuples(D, back, p_all), p_save, p_cause)
        o = dr.simulate_gate(run_tuples(D, te, p_all), tau, k, p_save, p_cause, WINDOW_S, GAP_S)
        for key in tot:
            tot[key] += o[key]
        rtr, rte = rows_of(D, fit), rows_of(D, te)
        print("fold %d: tau %.2f, k %d | held-out runs %d: actions %d (true %d, false %d), saved %.2f, caused %.2f" % (
            f, tau, k, len(te), o["actions"], o["true"], o["false"], o["saved"], o["caused"]), flush=True)
        print("  " + risk_report("training", D, rtr, p_all[rtr]), flush=True)
        print("  " + risk_report("held out", D, rte, p_all[rte]), flush=True)
        p_tr_all.append(p_all[rtr]), r_tr_all.append(rtr), p_te_all.append(p_all[rte]), r_te_all.append(rte)
    print("overfitting check (pooled; training rows once per fold they trained):")
    print("  " + risk_report("training", D, np.concatenate(r_tr_all), np.concatenate(p_tr_all)))
    print("  " + risk_report("held out", D, np.concatenate(r_te_all), np.concatenate(p_te_all)), flush=True)
    per100 = 100.0 / max(1, tot["runs"])
    fa = tot["false_in_calm"] / max(1, tot["calm_runs"])
    print("held out: %d runs (%d without a contact); actions %d (true %d, false %d); expected saved %.2f, caused %.2f "
          "-> net %.2f per 100 runs; false actions per run without a contact %.3f" % (
              tot["runs"], tot["calm_runs"], tot["actions"], tot["true"], tot["false"], tot["saved"], tot["caused"],
              (tot["saved"] - tot["caused"]) * per100, fa))
    c1 = tot["saved"] >= 2.0 * tot["caused"]
    c2 = (tot["saved"] - tot["caused"]) * per100 >= 1.0
    c3 = fa <= 0.3
    print("pre-check (ADR-053): 1 %s, 2 %s, 3 %s -> %s" % (c1, c2, c3, "PASS" if c1 and c2 and c3 else "FAIL"),
          flush=True)
    return c1 and c2 and c3


def _spec_member(m):
    net, mu, sd = m
    return {"layers": G._spec(net), "mu": mu.tolist(), "sd": sd.tolist()}


def export(ens, rescue, tau, k, path):
    first = ens[0]
    doc = {"about": "gated manoeuvre chooser of ADR-053, trained by learn/train_dense_gate.py", "gated": True,
           "ctx": mpol.CTX, "cand": mpol.CAND, "risk": G._spec(first[0]), "risk_mu": first[1].tolist(),
           "risk_sd": first[2].tolist(), "risk_ensemble": [_spec_member(m) for m in ens], "persist": int(k),
           "rescue": G._spec(rescue[0]), "rescue_mu": rescue[1].tolist(), "rescue_sd": rescue[2].tolist(),
           "tau": {"slow": float(tau), "stop": float(tau), "path": float(tau)}}
    with open(path + ".tmp", "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(path + ".tmp", path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dense", nargs="+", required=True)
    p.add_argument("--labels", nargs="+", required=True, help="search labels driven by the planner (the rescue)")
    p.add_argument("--ttp", default=None, help="the label file whose _ttp.npy gives the lead (p_save by lead)")
    p.add_argument("--out", required=True)
    p.add_argument("--check", action="store_true")
    p.add_argument("--train-check", action="store_true")
    p.add_argument("--evaluate", action="store_true")
    p.add_argument("--jobs", type=int, default=6)
    args = p.parse_args()
    t0 = time.time()
    D = load_dense(args.dense)
    print("dense: %d runs, %d decisions, danger %.2f %%" % (len(D["by_run"]), len(D["y"]), 100 * D["y"].mean()),
          flush=True)
    lab = G.load(args.labels, False)
    p_save, p_cause = rescue_and_rates(lab, args.ttp)
    if args.check and not check(D, p_save, p_cause):
        print("the pre-check failed: no export, no closed loop, no rule 1 (%.0f s)" % (time.time() - t0))
        return
    runs = np.array(sorted(D["by_run"]))
    back = np.random.RandomState(11).choice(runs, max(1, int(BACK_SHARE * len(runs))), replace=False)
    ens = train_ensemble(D, np.setdiff1d(runs, back), seed=99)
    p_all = np.zeros(len(D["y"]), np.float32)
    p_all[rows_of(D, back)] = risk(ens, D["X"][rows_of(D, back)])
    tau, k = choose(run_tuples(D, back, p_all), p_save, p_cause)
    export(ens, G.train_rescue(lab, seed=0), tau, k, args.out)
    print("exported %s: tau %.2f, k %d (%.0f s)" % (args.out, tau, k, time.time() - t0), flush=True)
    if args.train_check:
        tc = G.evaluate(args.out, args.jobs, first=900, split="train", base=1000, label="training warehouses")
        with open(os.path.splitext(args.out)[0] + "_train_check.json", "w") as f:
            json.dump(tc, f, indent=1)
        ok = G.contact_runs(tc, "gated") <= G.contact_runs(tc, "planner")
        print("closed loop on training warehouses: contact runs planner %d, chooser %d -> %s" % (
            G.contact_runs(tc, "planner"), G.contact_runs(tc, "gated"), "PASS" if ok else "FAIL"), flush=True)
        if not ok:
            print("no rule 1 (ADR-053)")
            return
    if args.evaluate:
        ev = G.evaluate(args.out, args.jobs)
        with open(os.path.splitext(args.out)[0] + "_eval.json", "w") as f:
            json.dump(ev, f, indent=1)
        print("rule 1: contact runs planner %d, chooser %d (%.0f s)" % (
            G.contact_runs(ev, "planner"), G.contact_runs(ev, "gated"), time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
