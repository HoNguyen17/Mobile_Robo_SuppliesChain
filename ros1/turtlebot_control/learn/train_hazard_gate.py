"""Train the gate of ADR-054 (PyTorch on Windows), check it per run, export it, and run the closed loop and rule 1.

Steps (each fixed in docs/ADR-054 before this code):
  --go-no-go   p_save at 5-8 s from the new labels (the smaller of two out-of-fold shares), then the ceiling of a perfect
               risk on ADR-053's dense data with it; ADR-054 goes on only if the ceiling is at least 2.0 per 100 runs
  --check      5 folds by run on the new dense data: a time-to-contact risk (6 classes: the lead bins of
               dense_risk_data and none within 8 s), an ensemble of 5, the gate's value = the smallest member's
               sum P(bin) x p_save(bin) - 2 x P(none) x p_cause; theta and k chosen per fold on held-back runs
  --ablation   report only: the same risk on ADR-053's old inputs
  then export, --train-check (closed loop on 1900 to 1909), --evaluate (rule 1 on 2040 to 2049)

    python train_hazard_gate.py --dense dense2/dense.npz --labels search1/labels_round1.npz speed1/labels_round1.npz
        early1/labels_round{1,2,3,4}.npz lead1/labels_round1.npz --lead lead1/labels_round1.npz --out dense2/gate.json
        [--go-no-go --old-dense dense1/dense.npz] [--check] [--ablation dense1/dense.npz] [--train-check] [--evaluate]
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
import train_dense_gate as TD  # noqa: E402
import dense_risk_data as dr  # noqa: E402
from feature_check import auc  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402

MEMBERS, HIDDEN, WD, LR = 5, 64, 1e-2, 1e-3
MAX_EPOCHS, PATIENCE, BATCH = 30, 4, 1024
STOP_SHARE, BACK_SHARE = 0.15, 0.2
NB = len(dr.LEAD_EDGES) - 1          # 5 lead bins; class NB is "no contact within 8 s"
P_SAVE_053 = [0.024, 0.116, 0.250, 0.451, 0.600]     # ADR-053, out of fold (decision 0 replaces the last)
P_CAUSE = 0.0382
THETA_GRID = [-0.02, 0.0, 0.005, 0.01, 0.02, 0.03, 0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.4, 9.0]   # 9.0 = never
K_GRID = (1, 2, 3, 5)
CEILING_BAR = 2.0
GATE_NET = "people_net.json"


# ------------------------------------------------------------------------------------------------- go / no-go
def p_save_long(lab, lead_path):
    """Out-of-fold (5 folds by run) rescue picks on all label decisions; on the decisions of `lead_path` followed by a
    contact 5 to 8 s later: (a) the share of all, (b) of those where the planner's choice held 2 s also has a contact,
    where the rescue's pick has none. Also the rescue's training against held-out saver share."""
    C = G.CONTACT
    ttc = np.load(os.path.splitext(lead_path)[0] + "_ttp.npy")
    key = [d["run"] + "|" + os.path.dirname(d["path"]) for d in lab]
    runs = np.array(sorted(set(key)))
    fold_of = dict(zip(runs, np.random.RandomState(3).permutation(len(runs)) % 5))
    pick_q, tr_hits = np.full(len(lab), np.nan), []
    for f in range(5):
        tr = [d for d, k in zip(lab, key) if fold_of[k] != f]
        n_, mu, sd = G.train_rescue(tr, seed=f)
        with torch.no_grad():
            for i, (d, k) in enumerate(zip(lab, key)):
                if fold_of[k] == f:
                    pick_q[i] = d["q"][int(n_((torch.tensor(d["X"]) - mu) / sd).squeeze(1).argmax())]
            for d in tr:
                if d["q"][d["h"]] <= C < d["q"].max():
                    tr_hits.append(d["q"][int(n_((torch.tensor(d["X"]) - mu) / sd).squeeze(1).argmax())] > C)
    savable = np.array([d["q"][d["h"]] <= C < d["q"].max() for d in lab])
    a, b = [], []
    for i, d in enumerate(lab):
        if os.path.normpath(d["path"]) != os.path.normpath(lead_path):
            continue
        lead = float(ttc[d["i"]])
        if dr.LEAD_EDGES[4] <= lead < dr.LEAD_EDGES[5]:
            a.append(pick_q[i] > C)
            if d["q"][d["h"]] <= C:
                b.append(pick_q[i] > C)
    print("rescue (%d decisions): picks a saver training %.1f %%, held out %.1f %%" % (
        len(lab), 100 * np.mean(tr_hits), 100 * np.mean(pick_q[savable] > C)), flush=True)
    pa = float(np.mean(a)) if a else float("nan")
    pb = float(np.mean(b)) if b else float("nan")
    print("p_save 5-8 s: (a) all followed by a contact %.3f of %d, (b) planner's choice also hits %.3f of %d" % (
        pa, len(a), pb, len(b)), flush=True)
    return min(v for v in (pa, pb) if np.isfinite(v)), len(a), len(b)


def ceiling(D, p_save):
    runs = sorted(D["by_run"])
    tuples = [(D["t"][D["by_run"][r]], D["y"][D["by_run"][r]], D["y"][D["by_run"][r]], D["lead"][D["by_run"][r]])
              for r in runs]
    o = dr.simulate_gate(tuples, 0.5, 1, p_save, P_CAUSE, TD.WINDOW_S, TD.GAP_S)
    return 100.0 * (o["saved"] - o["caused"]) / len(runs)


# ------------------------------------------------------------------------------------------------- the risk
def classes(D, rows):
    y = np.full(len(rows), NB, np.int64)
    for j, r in enumerate(rows):
        if D["y"][r]:
            y[j] = dr.lead_bin(float(D["lead"][r]))
    return y


def _net(n_in):
    return torch.nn.Sequential(torch.nn.Linear(n_in, HIDDEN), torch.nn.ReLU(), torch.nn.Linear(HIDDEN, HIDDEN),
                               torch.nn.ReLU(), torch.nn.Linear(HIDDEN, NB + 1))


def train_member(D, runs, seed):
    """One time-to-contact network: a bootstrap of `runs`, early stopping on STOP_SHARE of them held back (by run)."""
    rng = np.random.RandomState(seed)
    torch.manual_seed(seed)
    runs = np.array(sorted(runs))
    stop = rng.choice(runs, max(1, int(STOP_SHARE * len(runs))), replace=False)
    fit = np.setdiff1d(runs, stop)
    rows, srows = TD.rows_of(D, rng.choice(fit, len(fit), replace=True)), TD.rows_of(D, stop)
    X, y = torch.tensor(D["X"][rows]), torch.tensor(classes(D, rows))
    mu, sd = X.mean(0), X.std(0) + 1e-6
    Xn, Xs, ys = (X - mu) / sd, (torch.tensor(D["X"][srows]) - mu) / sd, torch.tensor(classes(D, srows))
    net = _net(X.shape[1])
    opt = torch.optim.Adam(net.parameters(), lr=LR, weight_decay=WD)
    lossf = torch.nn.CrossEntropyLoss()
    best, best_state, since = np.inf, None, 0
    for _ep in range(MAX_EPOCHS):
        perm = torch.randperm(len(Xn))
        for s in range(0, len(Xn), BATCH):
            b = perm[s:s + BATCH]
            loss = lossf(net(Xn[b]), y[b])
            opt.zero_grad()
            loss.backward()
            opt.step()
        with torch.no_grad():
            v = float(lossf(net(Xs), ys))
        if v < best - 1e-5:
            best, best_state, since = v, {k: x.clone() for k, x in net.state_dict().items()}, 0
        else:
            since += 1
            if since >= PATIENCE:
                break
    net.load_state_dict(best_state)
    return net, mu, sd


def train_ensemble(D, runs, seed):
    return [train_member(D, runs, seed * 100 + m) for m in range(MEMBERS)]


def probs(ens, X):
    """(members, n, 6) class chances."""
    with torch.no_grad():
        Xt = torch.tensor(X)
        return np.stack([torch.softmax(n((Xt - mu) / sd), 1).numpy() for n, mu, sd in ens])


def value(P, p_save):
    """The gate's value per decision: the smallest member's sum P(bin) x p_save - 2 x P(none) x p_cause."""
    return np.min(P[:, :, :NB] @ np.asarray(p_save) - 2.0 * P[:, :, NB] * P_CAUSE, 0)


def tuples_of(D, runs, v_all):
    return [(D["t"][D["by_run"][r]], v_all[D["by_run"][r]], D["y"][D["by_run"][r]], D["lead"][D["by_run"][r]])
            for r in runs]


def choose(tuples, p_save):
    """The most of (saved - 2 x caused); a tie to fewer actions, then to the more cautious theta, then k (ADR-054)."""
    best = None
    for k in K_GRID:
        for th in THETA_GRID:
            o = dr.simulate_gate(tuples, th, k, p_save, P_CAUSE, TD.WINDOW_S, TD.GAP_S)
            g = round(o["saved"] - 2.0 * o["caused"], 9)
            key = (g, -o["actions"], th, k)
            if best is None or key > best:
                best = key
    return best[2], best[3]


def report(name, D, rows, P, v, p_save):
    """Training against held out: mean log-likelihood, AUC of a contact within 8 s, mean value of the true actions."""
    c = classes(D, rows)
    pm = P.mean(0)
    ll = float(np.mean(np.log(np.clip(pm[np.arange(len(c)), c], 1e-12, 1.0))))
    y = (c < NB).astype(float)
    return "%-9s decisions %7d (danger %4.1f %%) | log-likelihood %.4f | AUC (contact within 8 s) %.3f" % (
        name, len(rows), 100 * y.mean(), ll, auc(1.0 - pm[:, NB], y))


def check(D, p_save, label="ADR-054"):
    runs = np.array(sorted(D["by_run"]))
    fold_of = dict(zip(runs, np.random.RandomState(1).permutation(len(runs)) % 5))
    tot = {"actions": 0, "true": 0, "false": 0, "saved": 0.0, "caused": 0.0, "runs": 0, "calm_runs": 0,
           "false_in_calm": 0}
    pooled = {"tr": ([], [], []), "te": ([], [], [])}
    for f in range(5):
        te = np.array([r for r in runs if fold_of[r] == f])
        tr = np.array([r for r in runs if fold_of[r] != f])
        back = np.random.RandomState(f + 7).choice(tr, max(1, int(BACK_SHARE * len(tr))), replace=False)
        fit = np.setdiff1d(tr, back)
        ens = train_ensemble(D, fit, seed=f)
        used = TD.rows_of(D, np.concatenate([fit, back, te]))
        P_all = np.zeros((MEMBERS, len(D["y"]), NB + 1), np.float32)
        P_all[:, used] = probs(ens, D["X"][used])
        v_all = np.full(len(D["y"]), -9.0, np.float32)
        v_all[used] = value(P_all[:, used], p_save)
        th, k = choose(tuples_of(D, back, v_all), p_save)
        o = dr.simulate_gate(tuples_of(D, te, v_all), th, k, p_save, P_CAUSE, TD.WINDOW_S, TD.GAP_S)
        o_tr = dr.simulate_gate(tuples_of(D, fit, v_all), th, k, p_save, P_CAUSE, TD.WINDOW_S, TD.GAP_S)
        for key in tot:
            tot[key] += o[key]
        rtr, rte = TD.rows_of(D, fit), TD.rows_of(D, te)
        print("fold %d: theta %.3f, k %d | held-out runs %d: actions %d (true %d, false %d), saved %.2f, caused %.2f "
              "-> net %.2f per 100 runs" % (f, th, k, len(te), o["actions"], o["true"], o["false"], o["saved"],
                                           o["caused"], 100.0 * (o["saved"] - o["caused"]) / len(te)), flush=True)
        print("  " + report("training", D, rtr, P_all[:, rtr], v_all[rtr], p_save) +
              " | value per true action %.3f" % (o_tr["saved"] / max(1, o_tr["true"])), flush=True)
        print("  " + report("held out", D, rte, P_all[:, rte], v_all[rte], p_save) +
              " | value per true action %.3f" % (o["saved"] / max(1, o["true"])), flush=True)
        for side, rows in (("tr", rtr), ("te", rte)):
            pooled[side][0].append(rows)
            pooled[side][1].append(P_all[:, rows])
            pooled[side][2].append(v_all[rows])
    print("overfitting check (pooled; training rows once per fold they trained):")
    for side, name in (("tr", "training"), ("te", "held out")):
        rows = np.concatenate(pooled[side][0])
        print("  " + report(name, D, rows, np.concatenate(pooled[side][1], 1), np.concatenate(pooled[side][2]),
                            p_save), flush=True)
    per100 = 100.0 / max(1, tot["runs"])
    fa = tot["false_in_calm"] / max(1, tot["calm_runs"])
    print("held out: %d runs (%d without a contact); actions %d (true %d, false %d); expected saved %.2f, caused %.2f "
          "-> net %.2f per 100 runs; false actions per run without a contact %.3f" % (
              tot["runs"], tot["calm_runs"], tot["actions"], tot["true"], tot["false"], tot["saved"], tot["caused"],
              (tot["saved"] - tot["caused"]) * per100, fa))
    c1 = tot["saved"] >= 2.0 * tot["caused"]
    c2 = (tot["saved"] - tot["caused"]) * per100 >= 1.0
    c3 = fa <= 0.3
    print("pre-check (%s): 1 %s, 2 %s, 3 %s -> %s" % (label, c1, c2, c3, "PASS" if c1 and c2 and c3 else "FAIL"),
          flush=True)
    return c1 and c2 and c3


# ------------------------------------------------------------------------------------------------- export
def export(ens, rescue, theta, k, p_save, path):
    doc = {"about": "value gate of ADR-054, trained by learn/train_hazard_gate.py", "value_gate": True,
           "ctx": mpol.CTX, "cand": mpol.CAND, "inputs": "v2", "gate_predictor": GATE_NET,
           "hazard_ensemble": [{"layers": G._spec(n), "mu": mu.tolist(), "sd": sd.tolist()} for n, mu, sd in ens],
           "p_save": list(map(float, p_save)), "p_cause": P_CAUSE, "theta": float(theta), "persist": int(k),
           "rescue": G._spec(rescue[0]), "rescue_mu": rescue[1].tolist(), "rescue_sd": rescue[2].tolist()}
    with open(path + ".tmp", "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(path + ".tmp", path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dense", nargs="+", default=None)
    p.add_argument("--labels", nargs="+", required=True, help="search labels driven by the planner (the rescue)")
    p.add_argument("--lead", required=True, help="the new label file with the lead per decision (decision 0)")
    p.add_argument("--out", required=True)
    p.add_argument("--go-no-go", action="store_true")
    p.add_argument("--old-dense", default=None, help="ADR-053's dense data: the ceiling (go / no-go)")
    p.add_argument("--check", action="store_true")
    p.add_argument("--ablation", default=None, help="report only: the same risk on ADR-053's old inputs")
    p.add_argument("--train-check", action="store_true")
    p.add_argument("--evaluate", action="store_true")
    p.add_argument("--jobs", type=int, default=6)
    args = p.parse_args()
    t0 = time.time()
    lab = G.load(args.labels, False)
    p5, na, nb = p_save_long(lab, args.lead)
    p_save = P_SAVE_053[:4] + [p5]
    print("p_save by lead bin: %s" % ["%.3f" % v for v in p_save], flush=True)
    rates = os.path.splitext(args.out)[0] + "_p_save.json"
    with open(rates, "w") as f:
        json.dump({"p_save": p_save, "p_cause": P_CAUSE, "n_a": na, "n_b": nb}, f)
    if args.go_no_go:
        D_old = TD.load_dense([args.old_dense])
        c = ceiling(D_old, p_save)
        ok = c >= CEILING_BAR
        print("go / no-go (ADR-054 decision 0): ceiling %.2f net per 100 runs (bar %.1f) -> %s" % (
            c, CEILING_BAR, "GO" if ok else "NO-GO"), flush=True)
        if not ok or not args.dense:
            return
    if not args.dense:
        return
    D = TD.load_dense(args.dense)
    print("dense: %d runs, %d decisions, %d inputs, danger %.2f %%" % (
        len(D["by_run"]), len(D["y"]), D["X"].shape[1], 100 * D["y"].mean()), flush=True)
    if args.ablation:
        print("--- report only: the time-to-contact risk on ADR-053's old inputs ---", flush=True)
        check(TD.load_dense([args.ablation]), p_save, label="ablation, old inputs, not a decision")
        print("--- end of the report ---", flush=True)
    if args.check and not check(D, p_save):
        print("the pre-check failed: no export, no closed loop, no rule 1 (%.0f s)" % (time.time() - t0))
        return
    runs = np.array(sorted(D["by_run"]))
    back = np.random.RandomState(11).choice(runs, max(1, int(BACK_SHARE * len(runs))), replace=False)
    ens = train_ensemble(D, np.setdiff1d(runs, back), seed=99)
    rows = TD.rows_of(D, back)
    v_all = np.full(len(D["y"]), -9.0, np.float32)
    v_all[rows] = value(probs(ens, D["X"][rows]), p_save)
    th, k = choose(tuples_of(D, back, v_all), p_save)
    export(ens, G.train_rescue(lab, seed=0), th, k, p_save, args.out)
    print("exported %s: theta %.3f, k %d (%.0f s)" % (args.out, th, k, time.time() - t0), flush=True)
    if args.train_check:
        tc = G.evaluate(args.out, args.jobs, first=900, split="train", base=1000, label="training warehouses")
        with open(os.path.splitext(args.out)[0] + "_train_check.json", "w") as f:
            json.dump(tc, f, indent=1)
        ok = G.contact_runs(tc, "gated") <= G.contact_runs(tc, "planner")
        print("closed loop on training warehouses: contact runs planner %d, chooser %d -> %s" % (
            G.contact_runs(tc, "planner"), G.contact_runs(tc, "gated"), "PASS" if ok else "FAIL"), flush=True)
        if not ok:
            print("no rule 1 (ADR-054)")
            return
    if args.evaluate:
        ev = G.evaluate(args.out, args.jobs)
        with open(os.path.splitext(args.out)[0] + "_eval.json", "w") as f:
            json.dump(ev, f, indent=1)
        print("rule 1: contact runs planner %d, chooser %d (%.0f s)" % (
            G.contact_runs(ev, "planner"), G.contact_runs(ev, "gated"), time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
