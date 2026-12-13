"""Train the learned warning risk of ADR-060 (PyTorch), choose tau, run the go / no-go and export it.

    python train_warning_risk.py --dense <R>/dense1/dense.npz --out <R>/warn1/warning.json

The risk of a contact within 8 s at each of the planner's decisions (`dense_risk_data.py`, ADR-053's inputs), an
ensemble of RISK_MEMBERS networks (`train_dense_gate.train_member`), the risk the members' mean. 5 folds by run give
out-of-fold risks; on them tau is the smallest of the grid with the beacon on at no more than 10 % of the decisions of
runs without a contact (2.0 s hold), and the go / no-go asks the beacon on 2 to 8 s before the first contact in at
least half of the runs with one (`warning_check.go_nogo`). Printed beside it: training against held-out AUC by run and
fold, calibration in bins of at least 100 decisions, the base rate. On a go, the ensemble trained on all runs is
exported (`manoeuvre_policy.RiskWatcher` reads it); on a no-go nothing is exported.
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
import train_dense_gate as TD  # noqa: E402
import warning_check as wc  # noqa: E402
from feature_check import auc  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402

FOLDS, SEED = 5, 60
BINS = (0.0, 0.02, 0.05, 0.1, 0.2, 0.3, 0.5, 0.7, 1.0)


def risk_mean(ens, X):
    with torch.no_grad():
        Xt = torch.tensor(X)
        return np.mean(np.stack([torch.sigmoid(n((Xt - mu) / sd)).squeeze(1).numpy() for n, mu, sd in ens]), 0)


def calibration(p, y, min_n=100):
    rows, worst = [], 0.0
    for lo, hi in zip(BINS[:-1], BINS[1:]):
        m = (p >= lo) & (p < hi if hi < 1.0 else p <= hi)
        if m.sum() >= min_n:
            gap = abs(float(p[m].mean()) - float(y[m].mean()))
            worst = max(worst, gap)
            rows.append("  %.2f-%.2f n %6d pred %.3f obs %.3f" % (lo, hi, int(m.sum()), p[m].mean(), y[m].mean()))
    return rows, worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dense", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    t0 = time.time()
    torch.set_num_threads(4)
    D = TD.load_dense([args.dense])
    raw = np.load(args.dense, allow_pickle=True)
    run_contacts = raw["run_contacts"]
    runs = np.array(sorted(D["by_run"]))
    print("dense %s: %d runs (%d with a contact), %d decisions, danger %.2f %% of decisions" % (
        args.dense, len(runs), int((run_contacts[runs] > 0).sum()), len(D["y"]), 100 * D["y"].mean()), flush=True)
    rng = np.random.RandomState(SEED)
    fold_of = dict(zip(rng.permutation(runs), np.arange(len(runs)) % FOLDS))
    p_oof = np.zeros(len(D["y"]), np.float32)
    tr_p, tr_y = [], []
    for f in range(FOLDS):
        held = np.array([r for r in runs if fold_of[r] == f])
        fit = np.array([r for r in runs if fold_of[r] != f])
        ens = TD.train_ensemble(D, fit, SEED * 10 + f)
        hr, fr = TD.rows_of(D, held), TD.rows_of(D, fit)
        p_oof[hr] = risk_mean(ens, D["X"][hr])
        pf = risk_mean(ens, D["X"][fr])
        tr_p.append(pf), tr_y.append(D["y"][fr])
        print("fold %d: training AUC %.3f (%d decisions) | held out AUC %.3f (%d decisions)" % (
            f, auc(pf, D["y"][fr]), len(fr), auc(p_oof[hr], D["y"][hr]), len(hr)), flush=True)
    tr_p, tr_y = np.concatenate(tr_p), np.concatenate(tr_y)
    print("overfitting check (pooled): training AUC %.3f, held out AUC %.3f" % (auc(tr_p, tr_y), auc(p_oof, D["y"])))
    rows, worst = calibration(p_oof, D["y"])
    print("calibration, held out (bins with at least 100 decisions), worst gap %.3f:" % worst)
    print("\n".join(rows))
    recs = [(D["t"][D["by_run"][r]], p_oof[D["by_run"][r]], D["lead"][D["by_run"][r]], int(run_contacts[r]) > 0)
            for r in runs]
    empty = np.zeros(0)       # runs without any decision: a contact there counts as not warned
    recs += [(empty, empty, empty, int(run_contacts[r]) > 0) for r in range(len(run_contacts)) if r not in D["by_run"]]
    tau = wc.choose_tau(recs)
    g = wc.go_nogo(recs, tau)
    print("tau %.2f: beacon on at %.1f %% of calm decisions, %.1f %% of decisions in runs with a contact" % (
        tau, 100 * g["calm_on_share"], 100 * g["contact_on_share"]))
    for other in sorted({max(0.05, round(tau - 0.05, 2)), round(tau + 0.05, 2)} - {tau}):   # report only
        o = wc.go_nogo(recs, other)
        print("  (report) tau %.2f: calm on %.1f %%, warned ahead %.1f %%" % (
            other, 100 * o["calm_on_share"], 100 * o["warned_share"]))
    print("go / no-go (ADR-060): %d runs with a contact, warned 2 to 8 s ahead in %.1f %% (need %.0f %%), median lead "
          "of the first warning %.1f s -> %s" % (g["contact_runs"], 100 * g["warned_share"], 100 * wc.GO_SHARE,
                                                 g["lead_median"], "GO" if g["go"] else "NO-GO"), flush=True)
    report = {"tau": tau, "go_nogo": g, "auc_train": auc(tr_p, tr_y), "auc_held": auc(p_oof, D["y"]),
              "calibration_worst_gap": worst, "seconds": round(time.time() - t0)}
    with open(os.path.splitext(args.out)[0] + "_report.json", "w") as f:
        json.dump(report, f, indent=1)
    if not g["go"]:
        print("no-go: nothing exported, no closed loop of L (%.0f s)" % (time.time() - t0))
        return
    ens = TD.train_ensemble(D, runs, SEED)
    doc = {"about": "the learned warning risk of ADR-060, trained by learn/train_warning_risk.py", "warning": True,
           "ctx": mpol.CTX, "cand": mpol.CAND, "risk_ensemble": [TD._spec_member(m) for m in ens], "tau": float(tau),
           "hold_s": wc.HOLD_S}
    with open(args.out + ".tmp", "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(args.out + ".tmp", args.out)
    print("exported %s (%.0f s)" % (args.out, time.time() - t0))


if __name__ == "__main__":
    main()
