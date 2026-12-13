"""The diagnostic of ADR-050: are labels averaged over re-drawn futures more learnable than the one true future?

Reads labels written by `search_labels.py --futures K` (q: the run's own future, qk: K re-drawn ones) and prints, with
5-fold cross-validation by run and a logistic regression on what the ADR-049 policy sees (context, the candidate's
features, its hand cost on a log scale):

    M1 luck         where the true future says the hand choice hits and another candidate saves it, how often that
                    candidate is better than the hand choice by more than GOOD on average over the re-drawn futures
    M2 learnability held-out AUC of "within GOOD of the best" under the true labels and under the mean labels
    M3 room         held-out regret (mean labels) of the learned choice against the hand choice's

and the pass of ADR-050 (fixed before any code): M2 mean >= M2 true + 0.05 and >= 0.78, and M3 <= 0.8 x the hand's.
numpy only.

    python3 futures_diagnostic.py <labels_round1.npz>
"""
import sys

import numpy as np

GOOD, CONTACT = 2.0, -25.0
FOLDS = 5


def load(path):
    d = dict(np.load(path, allow_pickle=True))
    st = d["start"]
    decs = []
    for i in range(len(d["a"])):
        sl = slice(st[i], st[i + 1])
        q, qk = d["q"][sl].astype(float), d["qk"][sl].astype(float)
        ok = np.isfinite(q) & np.isfinite(qk).all(1)
        if not ok[0] or ok.sum() < 2:
            continue
        costs = d["costs"][sl].astype(float)[ok]
        s = -costs
        h = int(np.argmax(s))
        if s[h] <= s[0] + 1e-9:
            h = 0
        decs.append(dict(run=int(d["run"][i]), ctx=d["ctx"][i].astype(float), cands=d["cands"][sl].astype(float)[ok],
                         costs=costs, q=q[ok], qm=qk[ok].mean(1), qk=qk[ok], h=h))
    return decs


def rows(decs):
    """One row per candidate: [context, candidate features, log cost], with its decision's index."""
    X, idx = [], []
    for n, d in enumerate(decs):
        lc = np.sign(d["costs"]) * np.log1p(np.abs(d["costs"]))
        for j in range(len(d["q"])):
            X.append(np.concatenate([d["ctx"], d["cands"][j], [lc[j]]]))
            idx.append(n)
    return np.array(X), np.array(idx)


def fit_logistic(X, y, lam=1.0, iters=30):
    mu, sd = X.mean(0), X.std(0) + 1e-6
    Z = np.hstack([(X - mu) / sd, np.ones((len(X), 1))])
    w = np.zeros(Z.shape[1])
    R = lam * np.eye(Z.shape[1])
    R[-1, -1] = 0.0
    for _ in range(iters):
        p = 1 / (1 + np.exp(-np.clip(Z @ w, -30, 30)))
        H = Z.T @ (Z * (p * (1 - p))[:, None]) + R
        w -= np.linalg.solve(H, Z.T @ (p - y) + R @ w)
    return lambda Xn: np.hstack([(Xn - mu) / sd, np.ones((len(Xn), 1))]) @ w


def auc(score, lab):
    lab = lab.astype(bool)
    o = np.argsort(score, kind="mergesort")
    r = np.empty(len(score))
    r[o] = np.arange(1, len(score) + 1)
    npos = lab.sum()
    if npos == 0 or npos == len(lab):
        return float("nan")
    return float((r[lab].sum() - npos * (npos + 1) / 2) / (npos * (len(lab) - npos)))


def main():
    decs = load(sys.argv[1])
    X, idx = rows(decs)
    good = {}
    for key in ("q", "qm"):
        good[key] = np.concatenate([d[key] >= d[key].max() - GOOD for d in decs])
    runs = np.array(sorted({d["run"] for d in decs}))
    rng = np.random.RandomState(1)
    fold_of = dict(zip(runs, rng.permutation(len(runs)) % FOLDS))
    dfold = np.array([fold_of[d["run"]] for d in decs])
    rfold = dfold[idx]
    print("decisions %d of %d runs, candidates %d; re-drawn futures per candidate %d" % (
        len(decs), len(runs), len(X), decs[0]["qk"].shape[1] if decs else 0))
    differs = np.mean([np.any(np.abs(d["qk"] - d["q"][:, None]) > 1e-6) for d in decs])
    print("decisions where a re-drawn future changes some outcome: %.0f %%" % (100 * differs))

    # M1
    luck_n = luck_real = 0
    for d in decs:
        h = d["h"]
        if d["q"][h] <= CONTACT:
            for j in np.where(d["q"] > CONTACT)[0]:
                if d["q"][j] >= d["q"].max() - GOOD:
                    luck_n += 1
                    luck_real += d["qm"][j] > d["qm"][h] + GOOD
    print("M1 luck: %d saving candidates in the true future; better on average over re-drawn futures: %d (%.0f %%)" % (
        luck_n, luck_real, 100 * luck_real / max(1, luck_n)))

    # M2, M3
    out = {}
    for key in ("q", "qm"):
        score = np.zeros(len(X))
        for k in range(FOLDS):
            tr, te = rfold != k, rfold == k
            score[te] = fit_logistic(X[tr], good[key][tr].astype(float))(X[te])
        out[key] = (auc(score, good[key]), score)
    print("M2 learnability, held-out AUC of 'within %.0f of the best': true labels %.3f, mean labels %.3f" % (
        GOOD, out["q"][0], out["qm"][0]))
    score = out["qm"][1]
    reg_h, reg_l, hit_h, hit_l = [], [], [], []
    for n, d in enumerate(decs):
        s = score[idx == n]
        j = int(np.argmax(s))
        best = d["qm"].max()
        reg_h.append(best - d["qm"][d["h"]])
        reg_l.append(best - d["qm"][j])
        hit_h.append(np.mean(d["qk"][d["h"]] <= CONTACT))
        hit_l.append(np.mean(d["qk"][j] <= CONTACT))
    rh, rl = float(np.mean(reg_h)), float(np.mean(reg_l))
    print("M3 room, held-out regret on the mean labels: hand choice %.2f, learned choice %.2f (%.2f x); "
          "share of re-drawn futures ending in a contact: hand %.3f, learned %.3f" % (
              rh, rl, rl / rh if rh > 0 else float("nan"), np.mean(hit_h), np.mean(hit_l)))
    m2 = out["qm"][0] >= out["q"][0] + 0.05 and out["qm"][0] >= 0.78
    m3 = rl <= 0.8 * rh
    print("pass (ADR-050): M2 %s, M3 %s -> %s" % (m2, m3, "PASS" if (m2 and m3) else "FAIL"))


if __name__ == "__main__":
    main()
