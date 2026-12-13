"""Train the gated chooser of ADR-051 (PyTorch on Windows or WSL), check it on the labels, export it, and run rule 1.

Labels: `search_labels.py --speeds 0.5,0` files (with `qs`, the outcomes of half speed and a stop) and, for the risk
and rescue networks only, older label files; each with its `replay_features.py` extras (`<labels>_extra.npz`).

    python train_gated.py --labels new.npz --extra-labels old1.npz old2.npz --out gated.json [--check] [--evaluate]

--check   the pre-check of ADR-051: 5-fold cross-validation by run on the new labels, thresholds chosen inside each
          training fold on 20 % of its runs held back; prints saved, caused, the cost on runs without danger, PASS/FAIL
--evaluate  rule 1: the exported chooser and the manoeuvre planner on validation warehouses 2040 to 2049
--path-only ADR-052: labels without speed outcomes, one threshold for all three levels (the chooser never slows or
          stops), chosen on contacts (saved - 2 x caused) instead of the reward
"""
import argparse
import json
import multiprocessing
import os
import sys
import time

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
import manoeuvre_policy as mpol  # noqa: E402

CONTACT = -25.0          # an outcome at or below this had a contact (one contact is -50)
SPEEDS = (0.5, 0.0)      # the order of `qs`: half speed, stop
GRID = [round(x, 2) for x in np.arange(0.05, 0.96, 0.05)] + [1.01]
HIDDEN, WD = 64, 1e-4
# training length and weight decay (ADR-051: 40, 1e-4, 150, 1e-4; ADR-052 amendment, chosen on the ADR-051 labels)
RISK_EPOCHS, RISK_WD, RESCUE_EPOCHS, RESCUE_WD = 10, 1e-2, 150, 1e-2   # chosen by regularisation_sweep.py


def load(paths, new, speeds=True):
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
            if not np.isfinite(q).all() or len(q) < 2:
                continue
            costs = d["costs"][sl].astype(float)
            h = int(np.argmin(costs))
            if costs[h] >= costs[0] - 1e-9:
                h = 0
            X = np.hstack([np.repeat(d["ctx"][i][None, :], len(q), 0), d["cands"][sl], mpol.log_cost(costs)[:, None],
                           e["extra"][sl]]).astype(np.float32)
            qs = d["qs"][i].astype(float) if (new and speeds and "qs" in d) else None
            if new and speeds and (qs is None or not np.isfinite(qs).all()):
                continue
            decs.append({"run": "%s/%d" % (os.path.basename(p), int(d["run"][i])), "X": X, "q": q, "h": h,
                         "qs": qs, "new": new, "i": i, "path": p})
    return decs


def _net(n_in):
    return torch.nn.Sequential(torch.nn.Linear(n_in, HIDDEN), torch.nn.ReLU(), torch.nn.Linear(HIDDEN, HIDDEN),
                               torch.nn.ReLU(), torch.nn.Linear(HIDDEN, 1))


def train_risk(decs, epochs=None, seed=0, wd=None):
    epochs, wd = epochs or RISK_EPOCHS, RISK_WD if wd is None else wd
    torch.manual_seed(seed)
    X = torch.tensor(np.array([d["X"][d["h"]] for d in decs]))
    y = torch.tensor([float(d["q"][d["h"]] <= CONTACT) for d in decs])
    mu, sd = X.mean(0), X.std(0) + 1e-6
    Xn = (X - mu) / sd
    net = _net(X.shape[1])
    opt = torch.optim.Adam(net.parameters(), lr=1e-3, weight_decay=wd)
    lossf = torch.nn.BCEWithLogitsLoss()
    for _ in range(epochs):
        perm = torch.randperm(len(Xn))
        for s in range(0, len(Xn), 256):
            b = perm[s:s + 256]
            loss = lossf(net(Xn[b]).squeeze(1), y[b])
            opt.zero_grad()
            loss.backward()
            opt.step()
    return net, mu, sd


def train_rescue(decs, epochs=None, seed=0, wd=None):
    epochs, wd = epochs or RESCUE_EPOCHS, RESCUE_WD if wd is None else wd
    torch.manual_seed(seed)
    sub = [d for d in decs if d["q"][d["h"]] <= CONTACT < d["q"].max()]
    k = max(len(d["q"]) for d in sub)
    n_in = sub[0]["X"].shape[1]
    X = torch.zeros(len(sub), k, n_in)
    m = torch.zeros(len(sub), k, dtype=torch.bool)
    y = torch.zeros(len(sub), k, dtype=torch.bool)
    for i, d in enumerate(sub):
        X[i, :len(d["q"])] = torch.tensor(d["X"])
        m[i, :len(d["q"])] = True
        y[i, :len(d["q"])] = torch.tensor(d["q"] > CONTACT)
    flat = X[m]
    mu, sd = flat.mean(0), flat.std(0) + 1e-6
    Xn = (X - mu) / sd
    net = _net(n_in)
    opt = torch.optim.Adam(net.parameters(), lr=1e-3, weight_decay=wd)
    for _ in range(epochs):
        s = net(Xn).squeeze(2).masked_fill(~m, -1e9)
        lsm = torch.log_softmax(s, 1)
        loss = -torch.logsumexp(lsm.masked_fill(~y, -1e9), 1).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    return net, mu, sd


def outcomes(decs, risk, rescue):
    """Per decision: (risk of h, outcome of h, of half speed, of a stop, of the rescue's candidate)."""
    rn, rmu, rsd = risk
    sn, smu, ssd = rescue
    out = []
    with torch.no_grad():
        for d in decs:
            X = torch.tensor(d["X"])
            p = float(torch.sigmoid(rn((X[d["h"]] - rmu) / rsd)))
            j = int(sn((X - smu) / ssd).squeeze(1).argmax())
            qs = d["qs"] if d["qs"] is not None else (np.nan, np.nan)
            out.append((p, d["q"][d["h"]], qs[0], qs[1], d["q"][j]))
    return np.array(out)


def act(o, tau):
    """The outcome of the gated choice per decision, and which action: 0 hand, 1 slow, 2 stop, 3 path."""
    p = o[:, 0]
    a = np.where(p >= tau["path"], 3, np.where(p >= tau["stop"], 2, np.where(p >= tau["slow"], 1, 0)))
    return o[np.arange(len(o)), 1 + a], a


def choose_tau(o):
    best = None
    for ts in GRID:
        for tp_ in [g for g in GRID if g >= ts]:
            for tq in [g for g in GRID if g >= tp_]:
                tau = {"slow": ts, "stop": tp_, "path": tq}
                q, _a = act(o, tau)
                g = float(np.sum(q - o[:, 1]))
                if best is None or g > best[0] + 1e-9:
                    best = (g, tau)
    return best[1]


def choose_tau_path(o):
    """ADR-052: one threshold for all three levels, the most of (contacts saved - 2 x caused); a tie to the larger."""
    best = None
    for t in GRID:
        tau = {"slow": t, "stop": t, "path": t}
        q, _a = act(o, tau)
        g = int(((o[:, 1] <= CONTACT) & (q > CONTACT)).sum()) - 2 * int(((o[:, 1] > CONTACT) & (q <= CONTACT)).sum())
        if best is None or g >= best[0]:
            best = (g, tau)
    return best[1]


def fit(train_new, train_old, seed=0, path_only=False):
    """Networks on all the training decisions, thresholds on 20 % of the new runs held back."""
    runs = sorted({d["run"] for d in train_new})
    rng = np.random.RandomState(seed + 7)
    back = set(rng.choice(runs, max(1, int(0.2 * len(runs))), replace=False))
    a = [d for d in train_new if d["run"] not in back] + train_old
    b = [d for d in train_new if d["run"] in back]
    tau = (choose_tau_path if path_only else choose_tau)(outcomes(b, train_risk(a, seed=seed),
                                                                   train_rescue(a, seed=seed)))
    alld = train_new + train_old
    return train_risk(alld, seed=seed), train_rescue(alld, seed=seed), tau


def fit_report(decs, o, tau):
    """The same measures on any set of decisions, to put training next to held out (overfitting): the risk's AUC
    (danger against the rest), how often the rescue picks a saving path where a path can save, and contacts saved and
    caused per 100 decisions by the chosen thresholds."""
    from feature_check import auc
    qh = o[:, 1]
    danger = qh <= CONTACT
    by_path = danger & np.array([d["q"].max() > CONTACT for d in decs])
    q, _a = act(o, tau)
    return {"n": len(decs), "auc": auc(o[:, 0], danger.astype(float)) if 0 < danger.sum() < len(decs) else np.nan,
            "rescue": float(np.mean(o[by_path, 4] > CONTACT)) if by_path.any() else np.nan,
            "saved": 100.0 * float(((qh <= CONTACT) & (q > CONTACT)).mean()),
            "caused": 100.0 * float(((qh > CONTACT) & (q <= CONTACT)).mean())}


def _report_line(name, r):
    return "%-9s n %5d | risk AUC %.3f | rescue picks a saver %5.1f %% | per 100 decisions saved %.2f, caused %.2f" % (
        name, r["n"], r["auc"], 100 * r["rescue"], r["saved"], r["caused"])


def check(new, old, path_only=False):
    """The pre-check (5-fold by run); also prints, per fold and pooled, the same measures on the decisions the
    networks were trained on and on the held-out ones (overfitting check; a report, not part of the bar)."""
    runs = np.array(sorted({d["run"] for d in new}))
    fold_of = dict(zip(runs, np.random.RandomState(1).permutation(len(runs)) % 5))
    qh = np.array([d["q"][d["h"]] for d in new])
    danger = qh <= CONTACT
    best_any = np.array([max(d["q"].max(), d["qs"].max() if d["qs"] is not None else -np.inf) for d in new])
    savable = danger & (best_any > CONTACT)
    danger_runs = {d["run"] for d, z in zip(new, danger) if z}
    ordinary = np.array([d["run"] not in danger_runs for d in new])
    chosen, action = qh.copy(), np.zeros(len(new), int)
    o_tr_all, o_te_all, d_tr_all, d_te_all, tau_tr, tau_te = [], [], [], [], [], []
    for k in range(5):
        te = np.array([fold_of[d["run"]] == k for d in new])
        d_tr = [d for d, t in zip(new, te) if not t]
        d_te = [d for d, t in zip(new, te) if t]
        risk, rescue, tau = fit(d_tr, old, seed=k, path_only=path_only)
        o = outcomes(d_te, risk, rescue)
        q, a = act(o, tau)
        chosen[te], action[te] = q, a
        o_tr = outcomes(d_tr, risk, rescue)
        print("fold %d: tau %s" % (k, {n: float(v) for n, v in tau.items()}), flush=True)
        print("  " + _report_line("training", fit_report(d_tr, o_tr, tau)), flush=True)
        print("  " + _report_line("held out", fit_report(d_te, o, tau)), flush=True)
        o_tr_all.append(o_tr)
        o_te_all.append(o)
        d_tr_all += d_tr
        d_te_all += d_te
        tau_tr += [tau] * len(d_tr)
        tau_te += [tau] * len(d_te)
    # pooled: each decision scored by its own fold's thresholds
    def pooled(decs, os_, taus):
        o = np.vstack(os_)
        q = np.array([act(o[i:i + 1], taus[i])[0][0] for i in range(len(o))])
        r = fit_report(decs, o, {"slow": 9, "stop": 9, "path": 9})       # AUC and rescue; saved/caused below
        r["saved"] = 100.0 * float(((o[:, 1] <= CONTACT) & (q > CONTACT)).mean())
        r["caused"] = 100.0 * float(((o[:, 1] > CONTACT) & (q <= CONTACT)).mean())
        return r
    print("overfitting check (pooled over folds; training decisions count once per fold they trained):")
    print("  " + _report_line("training", pooled(d_tr_all, o_tr_all, tau_tr)))
    print("  " + _report_line("held out", pooled(d_te_all, o_te_all, tau_te)), flush=True)
    saved = int(((qh <= CONTACT) & (chosen > CONTACT)).sum())
    caused = int(((qh > CONTACT) & (chosen <= CONTACT)).sum())
    o_dq = float((chosen - qh)[ordinary].mean())
    o_path = float((action[ordinary] == 3).mean())
    print("held out: %d decisions (danger %d, savable by some action %d, without any danger in the run %d)" % (
        len(new), danger.sum(), savable.sum(), ordinary.sum()))
    print("actions: hand %d, slow %d, stop %d, path %d; saved %d, caused %d; mean change %.2f" % (
        *(int((action == i).sum()) for i in range(4)), saved, caused, float((chosen - qh).mean())))
    print("runs without danger: mean change %.2f, path changes %.1f %%" % (o_dq, 100 * o_path))
    c1, c2, c3 = saved >= 2 * caused, saved >= 0.2 * savable.sum(), o_dq >= -0.5 and o_path <= 0.05
    print("pre-check (ADR-051, ADR-052): 1 %s, 2 %s, 3 %s -> %s" % (c1, c2, c3, "PASS" if c1 and c2 and c3 else "FAIL"))
    return c1 and c2 and c3


def _spec(net):
    lin = [m for m in net if isinstance(m, torch.nn.Linear)]
    return [{"w": l.weight.detach().numpy().astype(float).round(7).tolist(),
             "b": l.bias.detach().numpy().astype(float).round(7).tolist()} for l in lin]


def export(risk, rescue, tau, path):
    doc = {"about": "gated manoeuvre chooser of ADR-051, trained by learn/train_gated.py", "gated": True,
           "ctx": mpol.CTX, "cand": mpol.CAND, "risk": _spec(risk[0]), "rescue": _spec(rescue[0]),
           "risk_mu": risk[1].tolist(), "risk_sd": risk[2].tolist(), "rescue_mu": rescue[1].tolist(),
           "rescue_sd": rescue[2].tolist(), "tau": tau}
    with open(path + ".tmp", "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    os.replace(path + ".tmp", path)


def _bench(job):
    import benchmark_v2 as bv
    try:
        return bv.one(job)
    except RuntimeError:          # a warehouse without a route
        return None


def evaluate(policy, jobs_n, per_map=10, first=40, split="val", base=2000, label="rule 1"):
    """Rule 1: validation warehouses 2040 to 2049 (`--skip-maps 40`), per_map situations each, both classes. With
    split "train", base 1000, first 900: the closed-loop check on training warehouses 1900 to 1909 (ADR-052
    amendment), the per-run effect before any validation warehouse. Also counts the chooser's actions per run."""
    import train_manoeuvre_policy as T     # the harness's paths, for the worker processes
    out = {}
    with multiprocessing.get_context("spawn").Pool(jobs_n, initializer=T._init) as pool:
        for name, pol in (("planner", None), ("gated", os.path.abspath(policy))):
            jobs = [(split, base + first + m, k, mode, "manoeuvre", None, None, pol) for mode in ("blind", "mixed")
                    for m in range(10) for k in range(per_map)]
            res = [r for r in pool.map(_bench, jobs, chunksize=1) if r is not None]
            out[name] = {}
            for mode in ("blind", "mixed"):
                rs = [r for r in res if r["mode"] == mode]
                st = sorted(r["stopped_s"] for r in rs)
                out[name][mode] = {"n": len(rs), "contact_runs": sum(1 for r in rs if r["contacts"]),
                                   "avoidable_moving_runs": sum(1 for r in rs if r["avoidable_moving"]),
                                   "reached": sum(1 for r in rs if r["ok"]),
                                   "stopped_p90": st[int(0.9 * len(st))] if st else 0.0,
                                   "t_mean": float(np.mean([r["t"] for r in rs])) if rs else 0.0,
                                   "acts_per_run": float(np.mean([r.get("chooser_acts", 0) for r in rs])) if rs else 0.0}
            print("%s, %s: %s" % (label, name, json.dumps(out[name])), flush=True)
    return out


def contact_runs(ev, name):
    return sum(v["contact_runs"] for v in ev[name].values())


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--labels", nargs="+", required=True)
    p.add_argument("--extra-labels", nargs="*", default=[])
    p.add_argument("--out", required=True)
    p.add_argument("--check", action="store_true")
    p.add_argument("--evaluate", action="store_true")
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--path-only", action="store_true", help="ADR-052")
    p.add_argument("--train-check", action="store_true",
                   help="before rule 1, the closed loop on training warehouses 1900 to 1909; rule 1 only if the "
                        "chooser has no more contact runs than the planner there (ADR-052 amendment)")
    args = p.parse_args()
    new, old = load(args.labels, True, speeds=not args.path_only), load(args.extra_labels, False)
    print("new decisions %d (with speed outcomes), older decisions %d" % (len(new), len(old)), flush=True)
    if args.check and not check(new, old, args.path_only):
        print("the pre-check failed: no export, no rule 1")
        return
    risk, rescue, tau = fit(new, old, path_only=args.path_only)
    export(risk, rescue, tau, args.out)
    print("exported %s, tau %s" % (args.out, tau), flush=True)
    if args.train_check:
        t0 = time.time()
        tc = evaluate(args.out, args.jobs, first=900, split="train", base=1000, label="training warehouses")
        with open(os.path.splitext(args.out)[0] + "_train_check.json", "w") as f:
            json.dump(tc, f, indent=1)
        ok = contact_runs(tc, "gated") <= contact_runs(tc, "planner")
        print("closed loop on training warehouses (%.0f s): contact runs planner %d, chooser %d -> %s" % (
            time.time() - t0, contact_runs(tc, "planner"), contact_runs(tc, "gated"), "PASS" if ok else "FAIL"),
            flush=True)
        if not ok:
            print("no rule 1 (ADR-052 amendment)")
            return
    if args.evaluate:
        t0 = time.time()
        ev = evaluate(args.out, args.jobs)
        with open(os.path.splitext(args.out)[0] + "_eval.json", "w") as f:
            json.dump(ev, f, indent=1)
        print("rule 1 done (%.0f s)" % (time.time() - t0))


if __name__ == "__main__":
    main()
