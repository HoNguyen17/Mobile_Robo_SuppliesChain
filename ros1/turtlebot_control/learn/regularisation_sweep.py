"""Choose the training length and weight decay of the gated chooser's networks against overfitting (ADR-052
amendment), on labels that are not the ones being judged: 5-fold by run on `--labels`, the networks also trained on
`--extra-labels` as in `train_gated.fit`. Prints training and held-out scores per setting and the choice:

    risk:   the highest held-out AUC (danger against the rest);
    rescue: the highest held-out share of danger decisions (with a saving path) where it picks a saver;
    a setting within RISK_TOL / RESCUE_TOL of the best counts as tied; a tie goes to the larger weight decay, then
    the fewer epochs (the stronger regularisation).

    python regularisation_sweep.py --labels speed1/labels_round1.npz --extra-labels search1/labels_round{1,2}.npz
"""
import argparse
import itertools
import json

import numpy as np
import torch

import train_gated as G
from feature_check import auc

RISK_GRID = list(itertools.product([1e-4, 1e-3, 1e-2, 3e-2], [5, 10, 20, 40]))       # (weight decay, epochs)
RESCUE_GRID = list(itertools.product([1e-4, 1e-3, 1e-2, 3e-2], [30, 60, 150]))
RISK_TOL, RESCUE_TOL = 0.005, 0.01


def risk_scores(net, decs):
    n, mu, sd = net
    with torch.no_grad():
        X = torch.tensor(np.array([d["X"][d["h"]] for d in decs]))
        return torch.sigmoid(n((X - mu) / sd)).squeeze(1).numpy()


def rescue_hits(net, decs):
    n, mu, sd = net
    out = []
    with torch.no_grad():
        for d in decs:
            if d["q"][d["h"]] <= G.CONTACT < d["q"].max():
                j = int(n((torch.tensor(d["X"]) - mu) / sd).squeeze(1).argmax())
                out.append(d["q"][j] > G.CONTACT)
    return out


def pick(rows, key, tol):
    best = max(r[key] for r in rows)
    tied = [r for r in rows if r[key] >= best - tol]
    return sorted(tied, key=lambda r: (-r["wd"], r["epochs"]))[0]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--labels", nargs="+", required=True)
    p.add_argument("--extra-labels", nargs="*", default=[])
    p.add_argument("--out", default=None)
    args = p.parse_args()
    new, old = G.load(args.labels, True, speeds=False), G.load(args.extra_labels, False)
    runs = np.array(sorted({d["run"] for d in new}))
    fold_of = dict(zip(runs, np.random.RandomState(1).permutation(len(runs)) % 5))
    folds = [([d for d in new if fold_of[d["run"]] != k], [d for d in new if fold_of[d["run"]] == k]) for k in range(5)]
    print("decisions %d (held out by run, 5 folds), extra training decisions %d" % (len(new), len(old)), flush=True)
    rows = {"risk": [], "rescue": []}
    for wd, ep in RISK_GRID:
        tr_s, tr_y, te_s, te_y = [], [], [], []
        for k, (tr, te) in enumerate(folds):
            net = G.train_risk(tr + old, epochs=ep, seed=k, wd=wd)
            tr_s.append(risk_scores(net, tr)), te_s.append(risk_scores(net, te))
            tr_y.append([d["q"][d["h"]] <= G.CONTACT for d in tr]), te_y.append([d["q"][d["h"]] <= G.CONTACT for d in te])
        r = {"wd": wd, "epochs": ep, "train": auc(np.concatenate(tr_s), np.concatenate(tr_y).astype(float)),
             "held_out": auc(np.concatenate(te_s), np.concatenate(te_y).astype(float))}
        rows["risk"].append(r)
        print("risk   wd %-6g epochs %3d | AUC training %.3f, held out %.3f" % (wd, ep, r["train"], r["held_out"]),
              flush=True)
    for wd, ep in RESCUE_GRID:
        tr_h, te_h = [], []
        for k, (tr, te) in enumerate(folds):
            net = G.train_rescue(tr + old, epochs=ep, seed=k, wd=wd)
            tr_h += rescue_hits(net, tr)
            te_h += rescue_hits(net, te)
        r = {"wd": wd, "epochs": ep, "train": float(np.mean(tr_h)), "held_out": float(np.mean(te_h))}
        rows["rescue"].append(r)
        print("rescue wd %-6g epochs %3d | picks a saver training %.1f %%, held out %.1f %%" % (
            wd, ep, 100 * r["train"], 100 * r["held_out"]), flush=True)
    choice = {"risk": pick(rows["risk"], "held_out", RISK_TOL), "rescue": pick(rows["rescue"], "held_out", RESCUE_TOL)}
    print("choice: %s" % json.dumps(choice))
    if args.out:
        with open(args.out, "w") as f:
            json.dump({"rows": rows, "choice": choice}, f, indent=1)


if __name__ == "__main__":
    main()
