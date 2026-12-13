"""The offline pre-check of ADR-057: the people network on STANDING people. For each network and data file: how many
standing samples walk off within 3 s, the error of the most likely future against constant velocity (stays), the AUC
of the network's chance that the person walks off within 3 s, and its calibration by bin. Then the three bars on the
test warehouses (1350 to 1399): AUC at least the old network's; training minus test AUC at most 0.03; every bin with at
least 200 samples within 0.08 of what happened.

    python standing_net_precheck.py --new <net.json> --old <people_net.json> --data <folder>
        --train train_b1.npz,train_b2.npz,... --stop train_stop.npz --test train_test.npz
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, HERE)
import people_predictor as pp  # noqa: E402
from feature_check import auc  # noqa: E402

H3 = pp.HORIZONS.index(3.0)
MOVE_M = 0.5
BINS = (0.0, 0.1, 0.2, 0.4, 0.6, 0.8, 1.01)
MIN_BIN, CAL_TOL, GAP_TOL = 200, 0.08, 0.03


def standing(paths):
    X, Y, M = [], [], []
    for p in paths:
        d = np.load(p)
        X.append(d["X"]), Y.append(d["Y"]), M.append(d["M"])
    X, Y, M = (np.concatenate(a).astype(np.float64) for a in (X, Y, M))
    M = M.astype(bool)
    return X, Y, M


def measure(net, X, Y, M):
    v = X[:, net.vel:net.vel + 2] * pp.SCALE_MPS
    keep = (np.hypot(v[:, 0], v[:, 1]) < 0.2) & M[:, H3]
    X, Y, M = X[keep], Y[keep], M[keep]
    paths, logits = net.forward(X)
    e = np.exp(logits - logits.max(1, keepdims=True))
    P = e / e.sum(1, keepdims=True)
    yx, yy = Y[:, 0::2] * pp.SCALE_M, Y[:, 1::2] * pp.SCALE_M
    px, py = paths[:, :, 0::2] * pp.SCALE_M, paths[:, :, 1::2] * pp.SCALE_M
    err = np.hypot(px - yx[:, None, :], py - yy[:, None, :])
    m = M[:, None, :]
    ade = (err * m).sum(2) / m.sum(2)
    moved = np.hypot(yx[:, H3], yy[:, H3]) > MOVE_M
    p_move = (P * (np.hypot(px[:, :, H3], py[:, :, H3]) > MOVE_M)).sum(1)
    cal = []
    for lo, hi in zip(BINS, BINS[1:]):
        s = (p_move >= lo) & (p_move < hi)
        cal.append((lo, hi, int(s.sum()), float(p_move[s].mean()) if s.any() else float("nan"),
                    float(moved[s].mean()) if s.any() else float("nan")))
    return {"n": int(len(X)), "move_share": float(moved.mean()), "auc": auc(p_move, moved.astype(float)),
            "ade_likely": float(ade[np.arange(len(X)), P.argmax(1)].mean()), "ade_best": float(ade.min(1).mean()),
            "ade_cv": float(((np.hypot(yx, yy) * M).sum(1) / M.sum(1)).mean()), "cal": cal}


def show(name, r):
    print("  %-22s n %6d, walk off within 3 s %4.1f %% | ADE cv %.3f, most likely %.3f, best of 3 %.3f | AUC %.3f" % (
        name, r["n"], 100 * r["move_share"], r["ade_cv"], r["ade_likely"], r["ade_best"], r["auc"]))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--new", required=True)
    p.add_argument("--old", required=True)
    p.add_argument("--data", required=True)
    p.add_argument("--train", required=True)
    p.add_argument("--stop", required=True)
    p.add_argument("--test", required=True)
    a = p.parse_args()
    files = {k: [os.path.join(a.data, f) for f in v.split(",")] for k, v in
             (("training", a.train), ("early stopping", a.stop), ("test", a.test))}
    data = {k: standing(v) for k, v in files.items()}
    new, old = pp.PeopleNet.load(a.new), pp.PeopleNet.load(a.old)
    print("new network %s" % a.new)
    res = {k: measure(new, *v) for k, v in data.items()}
    for k, r in res.items():
        show(k + " warehouses", r)
    old_test = measure(old, *data["test"])
    print("old network (ADR-046) %s" % a.old)
    show("test warehouses", old_test)
    print("calibration on the test warehouses (new network): predicted -> observed")
    worst = 0.0
    for lo, hi, n, pr, ob in res["test"]["cal"]:
        flag = ""
        if n >= MIN_BIN:
            worst = max(worst, abs(pr - ob))
            flag = "" if abs(pr - ob) <= CAL_TOL else "  <- outside 0.08"
        print("  %.1f-%.1f: n %6d  %.2f -> %.2f%s" % (lo, min(hi, 1.0), n, pr, ob, flag))
    gap = res["training"]["auc"] - res["test"]["auc"]
    c1 = res["test"]["auc"] >= old_test["auc"]
    c2 = gap <= GAP_TOL
    c3 = worst <= CAL_TOL
    print("ADR-057 pre-check: 1 test AUC %.3f vs old %.3f %s | 2 training - test AUC %.3f (max %.2f) %s | "
          "3 worst calibration gap %.3f (max %.2f) %s -> %s" % (
              res["test"]["auc"], old_test["auc"], c1, gap, GAP_TOL, c2, worst, CAL_TOL, c3,
              "PASS" if c1 and c2 and c3 else "FAIL"))


if __name__ == "__main__":
    main()
