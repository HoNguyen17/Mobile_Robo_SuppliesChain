"""Would new inputs make the saving candidate learnable? (the feature check before ADR-051; numpy only)

Reads labels of `search_labels.py` and their `replay_features.py` extras. 5-fold cross-validation by run, logistic
regression; the rule is in %USERPROFILE%/manoeuvre_rl/search1/feature_check_rule.md (fixed before running):

    A  at danger decisions with a saving candidate, "this candidate saves": held-out AUC old vs old + new inputs
    B  on all decisions, the learned choice (best predicted "within 2 of the best") against the hand choice: regret

and, reported only, a hand-rule variant: the hand cost plus the ADR-044 safety cost of the worst-case gap.

    python feature_check.py <labels_round1.npz> [<labels_round2.npz> ...]
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
import manoeuvre_planner as mp  # noqa: E402

GOOD, CONTACT, FOLDS = 2.0, -25.0, 5


def load(paths):
    decs = []
    for p in paths:
        d = dict(np.load(p, allow_pickle=True))
        e = dict(np.load(os.path.splitext(p)[0] + "_extra.npz", allow_pickle=True))
        st = d["start"]
        for i in range(len(d["a"])):
            if not e["found"][i]:
                continue
            sl = slice(st[i], st[i + 1])
            q = d["q"][sl].astype(float)
            ok = np.isfinite(q)
            if not ok[0] or ok.sum() < 2:
                continue
            costs = d["costs"][sl].astype(float)[ok]
            s = -costs
            h = int(np.argmax(s))
            if s[h] <= s[0] + 1e-9:
                h = 0
            lc = np.sign(costs) * np.log1p(np.abs(costs))
            old = np.hstack([np.repeat(d["ctx"][i][None, :], ok.sum(), 0), d["cands"][sl][ok], lc[:, None]])
            decs.append(dict(run="%s/%d" % (os.path.basename(p), int(d["run"][i])), q=q[ok], costs=costs, h=h,
                             old=old.astype(float), new=e["extra"][sl][ok].astype(float)))
    return decs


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
    return float((r[lab].sum() - npos * (npos + 1) / 2) / (npos * (len(lab) - npos)))


def cv_scores(decs, X_of, y_of, folds):
    X = np.vstack([X_of(d) for d in decs])
    y = np.concatenate([y_of(d) for d in decs]).astype(float)
    di = np.concatenate([np.full(len(d["q"]), n) for n, d in enumerate(decs)])
    f = folds[di]
    score = np.zeros(len(X))
    for k in range(FOLDS):
        tr, te = f != k, f == k
        score[te] = fit_logistic(X[tr], y[tr])(X[te])
    return score, y, di


def main():
    decs = load(sys.argv[1:])
    runs = np.array(sorted({d["run"] for d in decs}))
    fold_of = dict(zip(runs, np.random.RandomState(1).permutation(len(runs)) % FOLDS))
    folds = np.array([fold_of[d["run"]] for d in decs])
    print("decisions %d of %d runs (found and matching)" % (len(decs), len(runs)))

    # A
    dz = [n for n, d in enumerate(decs) if d["q"][d["h"]] <= CONTACT < d["q"].max()]
    sub = [decs[n] for n in dz]
    res = {}
    for name, X_of in (("old", lambda d: d["old"]), ("old+new", lambda d: np.hstack([d["old"], d["new"]])),
                       ("new only", lambda d: d["new"])):
        s, y, _di = cv_scores(sub, X_of, lambda d: d["q"] > CONTACT, folds[dz])
        res[name] = auc(s, y)
    worst = np.concatenate([d["new"][:, 7] for d in sub])
    ysv = np.concatenate([d["q"] > CONTACT for d in sub])
    print("A, %d danger decisions with a saving candidate, held-out AUC of 'saves': old %.3f, old+new %.3f, new only "
          "%.3f; the worst-case gap alone %.3f" % (len(sub), res["old"], res["old+new"], res["new only"],
                                                     auc(worst, ysv)))
    pass_a = res["old+new"] >= 0.80 and res["old+new"] >= res["old"] + 0.05

    # B
    out = {}
    for name, X_of in (("old", lambda d: d["old"]), ("old+new", lambda d: np.hstack([d["old"], d["new"]]))):
        s, y, di = cv_scores(decs, X_of, lambda d: d["q"] >= d["q"].max() - GOOD, folds)
        reg_h, reg_l, hit_h, hit_l = [], [], 0, 0
        for n, d in enumerate(decs):
            j = int(np.argmax(s[di == n]))
            best = d["q"].max()
            reg_h.append(best - d["q"][d["h"]])
            reg_l.append(best - d["q"][j])
            hit_h += d["q"][d["h"]] <= CONTACT
            hit_l += d["q"][j] <= CONTACT
        out[name] = (float(np.mean(reg_h)), float(np.mean(reg_l)), hit_h, hit_l, auc(s, y))
        print("B, %s inputs: AUC 'within %.0f of the best' %.3f; held-out regret hand %.2f, learned %.2f (%.2f x); "
              "decisions ending in a contact: hand %d, learned %d" % (
                  name, GOOD, out[name][4], out[name][0], out[name][1], out[name][1] / out[name][0], hit_h, hit_l))
    pass_b = out["old+new"][1] <= 0.8 * out["old+new"][0]

    # the hand-rule variant (reported only)
    w = mp.DEFAULT_WEIGHTS
    reg_r, hit_r, changed = [], 0, 0
    for d in decs:
        c2 = d["costs"] + np.array([mp.safety(g, True, w) for g in d["new"][:, 7]])
        j = int(np.argmin(c2))
        if c2[j] >= c2[0] - 1e-9:
            j = 0
        changed += j != d["h"]
        reg_r.append(d["q"].max() - d["q"][j])
        hit_r += d["q"][j] <= CONTACT
    print("rule variant (hand cost + safety of the worst-case gap): regret %.2f, decisions ending in a contact %d, "
          "choice changed at %d of %d" % (np.mean(reg_r), hit_r, changed, len(decs)))
    print("pass: A %s, B %s -> %s" % (pass_a, pass_b, "PASS" if (pass_a and pass_b) else "FAIL"))


if __name__ == "__main__":
    main()
