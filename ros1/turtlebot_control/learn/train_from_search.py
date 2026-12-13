"""Train the manoeuvre choice from search labels (ADR-049), PyTorch on Windows.

Reads the labels of `search_labels.py` (all rounds given), and trains the residual `f` of the ADR-048 policy: per
decision, the good set is every candidate within GOOD of the best outcome, and the loss is the negative log of the
policy's probability of the good set, plus F_L2 times the mean square of `f`. The runs are split 85 / 15; the epoch
with the least held-out regret (best outcome minus the outcome of the greedy choice) is exported. With --evaluate, the
exported policy then drives the validation warehouses 2020 to 2029 (rule 1 of ADR-049), as does the manoeuvre
planner itself when its result is not in the folder yet.

    %USERPROFILE%\\torch-env\\Scripts\\python.exe ros1\\turtlebot_control\\learn\\train_from_search.py
        --labels a.npz [b.npz ...] --out policy_round1.json [--evaluate] [--jobs 6]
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
import train_manoeuvre_policy as T  # noqa: E402  (Net, export, evaluate)

GOOD = 2.0          # a candidate within this of the best outcome is good (ADR-049, decision 4)
F_L2 = 0.01
HELD_OUT = 0.15


def load(paths):
    """The decisions of all label files as padded tensors, with an id of each decision's run."""
    ctx, cands, costs, q, a, run = [], [], [], [], [], []
    for p in paths:
        d = np.load(p, allow_pickle=True)
        st = d["start"]
        for i in range(len(d["a"])):
            sl = slice(st[i], st[i + 1])
            ctx.append(d["ctx"][i])
            cands.append(d["cands"][sl])
            costs.append(d["costs"][sl])
            q.append(d["q"][sl])
            a.append(int(d["a"][i]))
            run.append("%s/%d" % (os.path.basename(p), int(d["run"][i])))
    n, kmax = len(a), max(len(x) for x in q)
    out = {"ctx": torch.tensor(np.array(ctx), dtype=torch.float32), "cands": torch.zeros(n, kmax, cands[0].shape[1]),
           "costs": torch.zeros(n, kmax), "q": torch.full((n, kmax), float("nan")),
           "mask": torch.zeros(n, kmax, dtype=torch.bool), "a": torch.tensor(a)}
    for i in range(n):
        k = len(q[i])
        out["cands"][i, :k] = torch.from_numpy(cands[i])
        out["costs"][i, :k] = torch.from_numpy(costs[i])
        out["q"][i, :k] = torch.from_numpy(q[i])
        out["mask"][i, :k] = torch.from_numpy(np.isfinite(q[i]))   # a copy that failed is left out
    qm = out["q"].masked_fill(~out["mask"], -1e9)
    out["best"] = qm.max(1).values
    out["good"] = out["mask"] & (qm >= out["best"].unsqueeze(1) - GOOD)
    return out, run


def subset(data, idx):
    return {k: v[idx] for k, v in data.items()}


def greedy(net, d):
    """The policy's choice as `manoeuvre_policy.Chooser` takes it: the best score, a tie to index 0."""
    with torch.no_grad():
        s = net.logits(d["ctx"], d["cands"], d["costs"], d["mask"])
    i = s.argmax(1)
    c0 = d["costs"][:, 0].double()
    eps = (net.base(c0) - net.base(c0 - 1e-9)).float() / net.log_t.exp()
    tie = s.gather(1, i.view(-1, 1)).squeeze(1) <= s[:, 0] + eps
    return torch.where(tie & d["mask"][:, 0], torch.zeros_like(i), i)


def report(net, d):
    i = greedy(net, d)
    qi = d["q"].gather(1, i.view(-1, 1)).squeeze(1)
    qa = d["q"].gather(1, d["a"].view(-1, 1)).squeeze(1)
    crit = (qa <= T.CONTACT_R / 2) & (d["best"] > T.CONTACT_R / 2)     # a contact another candidate avoids
    return {"regret": float((d["best"] - qi).mean()), "regret_base": float((d["best"] - qa).mean()),
            "good": float(d["good"].gather(1, i.view(-1, 1)).float().mean()),
            "good_base": float(d["good"].gather(1, d["a"].view(-1, 1)).float().mean()),
            "contact_decisions": int(crit.sum()), "contact_avoided": int((crit & (qi > T.CONTACT_R / 2)).sum()),
            "differs": float((i != d["a"]).float().mean())}


def loss_of(net, d):
    b, k, _ = d["cands"].shape
    h = torch.cat([d["ctx"].unsqueeze(1).expand(b, k, d["ctx"].shape[1]), d["cands"]], dim=2)
    f = net.f(h).squeeze(2)
    s = (-net.base(d["costs"]) / net.log_t.exp() + f).masked_fill(~d["mask"], -1e9)
    lsm = torch.log_softmax(s, dim=1)
    set_nll = -torch.logsumexp(lsm.masked_fill(~d["good"], -1e9), dim=1).mean()
    return set_nll + F_L2 * (f.pow(2) * d["mask"]).sum() / d["mask"].sum()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--labels", nargs="+", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--epochs", type=int, default=60)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--evaluate", action="store_true")
    p.add_argument("--jobs", type=int, default=6)
    p.add_argument("--eval-per-map", type=int, default=10)
    args = p.parse_args()
    torch.manual_seed(args.seed)
    data, run = load(args.labels)
    runs = sorted(set(run))
    rng = np.random.RandomState(args.seed)
    held = set(rng.choice(runs, int(round(HELD_OUT * len(runs))), replace=False))
    is_held = torch.tensor([r in held for r in run])
    tr, va = subset(data, ~is_held), subset(data, is_held)
    print("decisions %d (%d runs): training %d, held out %d" % (len(run), len(runs), len(tr["a"]), len(va["a"])))
    net = T.Net(cost="log")
    opt = torch.optim.Adam(list(net.f.parameters()) + [net.log_t], lr=args.lr)
    best, best_state = None, None
    r0 = report(net, va)
    print("epoch 0 (the base policy's scores): held out %s" % json.dumps(r0))
    n = len(tr["a"])
    for ep in range(1, args.epochs + 1):
        perm = torch.randperm(n)
        tot = 0.0
        for s in range(0, n, 256):
            mb = subset(tr, perm[s:s + 256])
            loss = loss_of(net, mb)
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
            opt.step()
            tot += loss.item() * len(mb["a"])
        rv = report(net, va)
        if best is None or rv["regret"] < best["regret"]:
            best, best_state = dict(rv, epoch=ep), {k: v.clone() for k, v in net.state_dict().items()}
        if ep % 5 == 0 or ep == 1:
            print("epoch %d: loss %.3f, T %.2f, held out %s" % (ep, tot / n, net.log_t.exp().item(), json.dumps(rv)),
                  flush=True)
    net.load_state_dict(best_state)
    k = int(data["mask"][0].sum())
    T.export(net, args.out, (data["ctx"][0], data["cands"][0, :k], data["costs"][0, :k]))
    print("kept epoch %d: held out %s, training %s" % (best["epoch"], json.dumps(best), json.dumps(report(net, tr))))
    if not args.evaluate:
        return
    folder = os.path.dirname(os.path.abspath(args.out))
    base_file = os.path.join(folder, "eval_planner.json")
    with multiprocessing.get_context("spawn").Pool(args.jobs, initializer=T._init) as pool:
        if not os.path.exists(base_file):
            zero = os.path.join(folder, "policy_round0.json")
            T.export(T.Net(cost="log"), zero)
            ev0 = T.evaluate(pool, zero, args.eval_per_map)
            with open(base_file, "w") as f:
                json.dump(ev0, f)
        t0 = time.time()
        ev = T.evaluate(pool, args.out, args.eval_per_map)
    with open(base_file) as f:
        ev0 = json.load(f)
    with open(os.path.splitext(args.out)[0] + "_eval.json", "w") as f:
        json.dump(ev, f)
    print("rule 1, warehouses 2020 to 2029 (%.0f s):\n  the manoeuvre planner %s\n  this policy           %s" % (
        time.time() - t0, json.dumps(ev0), json.dumps(ev)))


if __name__ == "__main__":
    main()
