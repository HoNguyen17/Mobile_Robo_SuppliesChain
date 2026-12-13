"""Train the learned escape choice of ADR-058 (PyTorch, Windows or WSL), run its pre-check and export it.

One network gives, for a firing and each option of escape_moves.OPTIONS, the chance that the option ends in a
contact within 8 s. Inputs: ADR-053's gate inputs of the planner's own choice (X), the firing's features (F) and the
option as one-hot. Weight decay 1e-2, early stopping on runs held back (ADR-053's setting). The robot takes the escape
with the smallest chance when the chance of continue minus it is at least delta; delta is chosen on runs held back by
the most of (saved - 2 x caused), a tie to fewer escapes, then to the larger delta.

    python train_escape_choice.py --labels <R>/escape2/labels.npz --out <R>/escape2/escape.json [--check]

--check runs the pre-check (5 folds by run) and exports only if it passes; without it the network is exported as is.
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
import escape_labels as el  # noqa: E402
import escape_moves as em  # noqa: E402
from feature_check import auc  # noqa: E402
from train_gated import _spec  # noqa: E402

HIDDEN, WD, LR = 64, 1e-2, 1e-3
MAX_EPOCHS, PATIENCE, BATCH = 30, 4, 512
STOP_SHARE, BACK_SHARE = 0.15, 0.2
DELTA_GRID = (0.0, 0.02, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, np.inf)
N_OPT = len(em.OPTIONS)


def load(path):
    d = dict(np.load(path, allow_pickle=True))
    q = d["q"].astype(np.float64)
    keep = np.isfinite(q).all(1)
    print("labels %s: runs %d, firings %d (all outcomes finite %d)" % (path, len(d["run_contacts"]), len(q),
                                                                        int(keep.sum())), flush=True)
    d["keep"] = keep
    return d


def rows_x(d, rows):
    """Training rows: each firing once per option (inputs, contact label)."""
    base = np.hstack([d["X"][rows], d["F"][rows]]).astype(np.float32)
    X = np.vstack([np.hstack([base, np.repeat(np.eye(N_OPT, dtype=np.float32)[j][None, :], len(rows), 0)])
                   for j in range(N_OPT)])
    y = np.concatenate([(d["q"][rows, j] <= el.CONTACT).astype(np.float32) for j in range(N_OPT)])
    return X, y


def firing_rows(d, runs):
    s = set(int(r) for r in runs)
    return np.array([i for i in range(len(d["run"])) if d["keep"][i] and int(d["run"][i]) in s], int)


def _net(n_in):
    return torch.nn.Sequential(torch.nn.Linear(n_in, HIDDEN), torch.nn.ReLU(), torch.nn.Linear(HIDDEN, HIDDEN),
                               torch.nn.ReLU(), torch.nn.Linear(HIDDEN, 1))


def train(d, runs, seed):
    rng = np.random.RandomState(seed)
    torch.manual_seed(seed)
    runs = np.array(sorted(runs))
    stop = rng.choice(runs, max(1, int(STOP_SHARE * len(runs))), replace=False)
    fit = np.setdiff1d(runs, stop)
    Xf, yf = rows_x(d, firing_rows(d, fit))
    Xs, ys = rows_x(d, firing_rows(d, stop))
    X, y = torch.tensor(Xf), torch.tensor(yf)
    mu, sd = X.mean(0), X.std(0) + 1e-6
    sd[-N_OPT:] = 1.0                     # the one-hot stays as it is
    mu[-N_OPT:] = 0.0
    Xn, Xsn, yst = (X - mu) / sd, (torch.tensor(Xs) - mu) / sd, torch.tensor(ys)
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
            v = float(lossf(net(Xsn).squeeze(1), yst)) if len(yst) else 0.0
        if v < best - 1e-5:
            best, best_state, since = v, {k: x.clone() for k, x in net.state_dict().items()}, 0
        else:
            since += 1
            if since >= PATIENCE:
                break
    net.load_state_dict(best_state)
    return net, mu, sd


def chances(model, d, rows):
    """p (len(rows) x N_OPT): the chance of a contact within 8 s per option."""
    net, mu, sd = model
    if not len(rows):
        return np.zeros((0, N_OPT))
    X, _y = rows_x(d, rows)
    with torch.no_grad():
        p = torch.sigmoid(net((torch.tensor(X) - mu) / sd)).squeeze(1).numpy()
    return p.reshape(N_OPT, len(rows)).T


def full_options(d, rows, p, delta):
    opt = np.zeros(len(d["run"]), int)
    opt[rows] = el.chance_options(p, delta)
    return opt


def score(d, runs, option):
    return el.score_runs(d["q"], d["run"], d["t"], d["run_contacts"], d["run_mode"], runs, option)


def gain(o):
    return sum(v["saved"] for v in o.values()) - 2.0 * sum(v["caused"] for v in o.values())


def choose_delta(d, runs, rows, p):
    best = None
    for delta in DELTA_GRID:
        o, _fa = score(d, runs, full_options(d, rows, p, delta))
        g, acts = gain(o), sum(v["acted"] for v in o.values())
        if best is None or g > best[0] + 1e-9 or (abs(g - best[0]) <= 1e-9 and (acts < best[2] or (
                acts == best[2] and delta > best[1]))):
            best = (g, delta, acts)
    return best[1]


def report_fit(name, d, rows, p):
    """AUC and log-likelihood per option, as the user's rule asks (training against held out)."""
    parts = []
    for j, opt in enumerate(em.OPTIONS):
        y = (d["q"][rows, j] <= el.CONTACT).astype(float)
        pj = np.clip(p[:, j], 1e-6, 1 - 1e-6)
        a = auc(pj, y) if 0 < y.sum() < len(y) else float("nan")
        ll = float(np.mean(y * np.log(pj) + (1 - y) * np.log(1 - pj)))
        parts.append("%s AUC %.3f LL %.3f" % (opt, a, ll))
    return "%-9s firings %6d | %s" % (name, len(rows), " | ".join(parts))


def calibration(d, rows, p, bins=(0, .02, .05, .1, .2, .3, .5, .7, 1.0001), least=100):
    out = []
    P = p.ravel()
    Y = np.concatenate([(d["q"][rows, j] <= el.CONTACT)[:, None] for j in range(N_OPT)], 1).ravel()
    worst = 0.0
    for lo, hi in zip(bins, bins[1:]):
        m = (P >= lo) & (P < hi)
        if m.sum() >= least:
            gap = abs(P[m].mean() - Y[m].mean())
            worst = max(worst, gap)
            out.append("%.2f-%.2f n %d pred %.3f obs %.3f" % (lo, hi, int(m.sum()), P[m].mean(), Y[m].mean()))
    return worst, out


def per100(o, mode):
    v = o[mode]
    return 100.0 * (v["saved"] - v["caused"]) / max(1, v["runs"])


def check(d):
    runs = np.arange(len(d["run_contacts"]))
    fold_of = np.random.RandomState(58).permutation(len(runs)) % 5
    opt_l = np.zeros(len(d["run"]), int)
    tr_rows, tr_p, te_rows, te_p = [], [], [], []
    for f in range(5):
        te = runs[fold_of == f]
        tr = runs[fold_of != f]
        back = np.random.RandomState(f + 7).choice(tr, max(1, int(BACK_SHARE * len(tr))), replace=False)
        fit = np.setdiff1d(tr, back)
        model = train(d, fit, seed=f)
        rb, rt, rf = firing_rows(d, back), firing_rows(d, te), firing_rows(d, fit)
        pb, pt, pf = chances(model, d, rb), chances(model, d, rt), chances(model, d, rf)
        delta = choose_delta(d, back, rb, pb)
        opt_l[rt] = el.chance_options(pt, delta)
        o, fa = score(d, te, full_options(d, rt, pt, delta))
        print("fold %d: delta %s | held-out runs %d: blind saved %d caused %d, mixed saved %d caused %d; escapes per "
              "calm run %.3f" % (f, delta, len(te), o["blind"]["saved"], o["blind"]["caused"], o["mixed"]["saved"],
                                 o["mixed"]["caused"], fa), flush=True)
        print("  " + report_fit("training", d, rf, pf), flush=True)
        print("  " + report_fit("held out", d, rt, pt), flush=True)
        tr_rows.append(rf), tr_p.append(pf), te_rows.append(rt), te_p.append(pt)
    print("overfitting check (pooled; training rows once per fold they trained):")
    print("  " + report_fit("training", d, np.concatenate(tr_rows), np.vstack(tr_p)))
    print("  " + report_fit("held out", d, np.concatenate(te_rows), np.vstack(te_p)), flush=True)
    worst, lines = calibration(d, np.concatenate(te_rows), np.vstack(te_p))
    print("calibration, held out (bins with at least 100 option rows), worst gap %.3f:" % worst)
    for line in lines:
        print("  " + line)
    o, fa = score(d, runs, opt_l)
    o_r, fa_r = score(d, runs, np.where(d["keep"], el.rule_options(d["F"]), 0))
    o_or = oracle(d, runs)
    for name, oo, ff in (("learned (held out)", o, fa), ("hand rule R (report only)", o_r, fa_r)):
        print("%-26s blind: saved %d caused %d of %d runs -> net %.2f per 100 | mixed: saved %d caused %d of %d -> net "
              "%.2f per 100 | escapes per calm run %.3f" % (
                  name, oo["blind"]["saved"], oo["blind"]["caused"], oo["blind"]["runs"], per100(oo, "blind"),
                  oo["mixed"]["saved"], oo["mixed"]["caused"], oo["mixed"]["runs"], per100(oo, "mixed"), ff))
    print("%-26s blind net %.2f per 100, mixed net %.2f per 100" % ("oracle (report only)", per100(o_or, "blind"),
                                                                     per100(o_or, "mixed")))
    saved, caused = o["blind"]["saved"] + o["mixed"]["saved"], o["blind"]["caused"] + o["mixed"]["caused"]
    c1, c2, c3 = saved >= 2 * caused, per100(o, "blind") >= 3.0 and per100(o, "mixed") >= 0.0, fa <= 0.3
    print("pre-check (ADR-058): 1 saved %d >= 2 x caused %d: %s; 2 blind net %.2f >= 3.0 and mixed net %.2f >= 0: %s; "
          "3 escapes per calm run %.3f <= 0.3: %s -> %s" % (saved, caused, c1, per100(o, "blind"), per100(o, "mixed"),
                                                            c2, fa, c3, "PASS" if c1 and c2 and c3 else "FAIL"),
          flush=True)
    return c1 and c2 and c3


def oracle(d, runs):
    """The best option at each firing, taken at the first firing where it is an escape that saves."""
    q = d["q"]
    opt = np.zeros(len(q), int)
    ok = d["keep"]
    danger = ok & (q[:, 0] <= el.CONTACT)
    best = 1 + np.argmax(q[:, 1:], axis=1)
    save = danger & (q[np.arange(len(q)), best] > el.CONTACT)
    opt[save] = best[save]
    return score(d, runs, opt)[0]


def export(model, delta, path):
    net, mu, sd = model
    doc = {"about": "escape choice of ADR-058, trained by learn/train_escape_choice.py", "escape": True,
           "options": list(em.OPTIONS), "net": _spec(net), "mu": mu.tolist(), "sd": sd.tolist(),
           "delta": float(delta) if np.isfinite(delta) else 1e9}
    with open(path + ".tmp", "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(path + ".tmp", path)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--labels", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    t0 = time.time()
    d = load(args.labels)
    if args.check and not check(d):
        print("the pre-check failed: no export, no closed loop of arm L (%.0f s)" % (time.time() - t0))
        return
    runs = np.arange(len(d["run_contacts"]))
    back = np.random.RandomState(11).choice(runs, max(1, int(BACK_SHARE * len(runs))), replace=False)
    model = train(d, np.setdiff1d(runs, back), seed=99)
    rb = firing_rows(d, back)
    delta = choose_delta(d, back, rb, chances(model, d, rb))
    export(model, delta, args.out)
    print("exported %s: delta %s (%.0f s)" % (args.out, delta, time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
