"""Train the people predictor (ADR-046) with PyTorch and export it for the robot. Runs on Windows in its own environment.

The robot does not need PyTorch: the trained weights are written to a JSON file that `people_predictor.PeopleNet`
runs with numpy, and the file carries example inputs with PyTorch's outputs so a test in WSL checks that both give
the same answer.

The network, borrowed from pedestrian prediction (Social-GAN, Trajectron++, MultiPath):
    input    the FEATURES numbers of `people_predictor.features` (track history in the person's own frame, how they
             last walked and how long ago, the robot, a map patch)
    output   MODES possible futures, each the position at the HORIZONS (0.5 to 6 s), and a probability per future
    form     a correction to walking on at the present velocity, so a network that outputs nothing predicts what
             the planner assumed before (constant velocity)
    loss     best of MODES ("winner takes all"): only the future closest to what really happened learns from it, and
             the probabilities learn which one that was. One future can then mean "stays" and another "walks on",
             where a single averaged prediction would be wrong in both cases.

Data: `test/record_people.py` (WSL) writes train.npz and val.npz. Run (Windows, the torch environment):

    %USERPROFILE%\\torch-env\\Scripts\\python ros1\\turtlebot_control\\learn\\train_people_net.py ^
        --data \\\\wsl.localhost\\Ubuntu-20.04\\home\\<user>\\people_data --out ros1\\turtlebot_control\\config\\people_net.json

It prints, on the validation set, the error of the network against the constant-velocity assumption (average and
final displacement, best of MODES and the most likely future), for people who walk and people who stand.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import torch
from torch import nn

sys.path.insert(0, os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts")))
import people_predictor as pp  # noqa: E402

MODES = 3
VEL = 3 * pp.HISTORY_STEPS          # index of the present velocity (vx, vy) in the features
STOOD = VEL + 5                     # index of "stood for" (0 while walking)


class PeopleNet(nn.Module):
    def __init__(self, hidden=128, modes=MODES):
        super().__init__()
        self.modes = modes
        self.body = nn.Sequential(nn.Linear(pp.FEATURES, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU())
        self.paths = nn.Linear(hidden, modes * pp.TARGETS)
        self.logits = nn.Linear(hidden, modes)
        nn.init.zeros_(self.paths.weight)          # starts as constant velocity in every mode
        nn.init.zeros_(self.paths.bias)

    def forward(self, x):
        h = self.body(x)
        n = x.shape[0]
        cv = constant_velocity(x)                                  # (n, TARGETS)
        paths = cv.unsqueeze(1) + self.paths(h).view(n, self.modes, pp.TARGETS)
        return paths, self.logits(h)


def constant_velocity(x):
    """Walking on at the present velocity, in the target's units (positions / SCALE_M)."""
    t = torch.tensor(pp.HORIZONS, dtype=x.dtype, device=x.device)
    v = x[:, VEL:VEL + 2] * pp.SCALE_MPS / pp.SCALE_M              # per second, in target units
    return torch.stack([v[:, :1] * t, v[:, 1:2] * t], dim=2).reshape(x.shape[0], -1)


def displacement(paths, y, m):
    """Per sample and mode: (mean error over the horizons present, error at the last horizon present) in metres."""
    n, k = paths.shape[0], paths.shape[1]
    d = (paths.view(n, k, -1, 2) - y.view(n, 1, -1, 2)).norm(dim=3) * pp.SCALE_M      # (n, k, H)
    mm = m.unsqueeze(1)
    ade = (d * mm).sum(2) / mm.sum(2).clamp(min=1.0)
    last = (m * torch.arange(m.shape[1], device=m.device)).argmax(1)                   # the last horizon present
    fde = d.gather(2, last.view(n, 1, 1).expand(n, k, 1)).squeeze(2)
    return ade, fde


HIST_MASK = 2 * pp.HISTORY_STEPS    # index of the history mask (1 per past scan seen)
ROBOT = VEL + 6                     # index of the robot's position in the person's frame


def weights_of(x, extra=2.0):
    """ADR-047: a sample counts 1, plus `extra` when the robot is within 2.5 m and in the person's way (ahead, at
    most 1 m to the side), plus `extra` when the robot has seen at most 4 of the person's last 10 scans."""
    rx, ry = x[:, ROBOT] * pp.SCALE_M, x[:, ROBOT + 1] * pp.SCALE_M
    in_way = ((rx ** 2 + ry ** 2).sqrt() < 2.5) & (rx > 0) & (ry.abs() <= 1.0)
    fresh = x[:, HIST_MASK:HIST_MASK + pp.HISTORY_STEPS].sum(1) <= 4
    return 1.0 + extra * in_way.float() + extra * fresh.float()


def loss_of(net, x, y, m, w=None):
    paths, logits = net(x)
    ade, _fde = displacement(paths, y, m)
    best = ade.argmin(1)
    w = torch.ones(x.shape[0]) if w is None else w
    reg = (ade.gather(1, best.view(-1, 1)).squeeze(1) * w).sum() / w.sum()
    cls = (nn.functional.cross_entropy(logits, best, reduction="none") * w).sum() / w.sum()
    return reg + 0.5 * cls, reg.item(), cls.item()


def pairs_of(meta):
    """ADR-047: (earlier index, later index, seconds between, the later frame's origin in the earlier frame (x, y) in
    target units, the angle between the frames) for samples of the same run and worker about 0.4 s apart. meta
    columns: map, situation, class, driver, time, worker, frame x, frame y, frame angle (record_people.py)."""
    if meta.shape[1] < 9:
        return None
    key = [tuple(r) for r in meta[:, [0, 1, 2, 3, 5]].tolist()]
    order = sorted(range(len(key)), key=lambda i: (key[i], meta[i, 4]))
    a, b = [], []
    for i, j in zip(order, order[1:]):
        if key[i] == key[j] and 0.3 < meta[j, 4] - meta[i, 4] < 0.5:
            a.append(i)
            b.append(j)
    a, b = np.asarray(a), np.asarray(b)
    fa, fb = meta[a, 6:9], meta[b, 6:9]
    c, s = np.cos(fa[:, 2]), np.sin(fa[:, 2])
    dx, dy = fb[:, 0] - fa[:, 0], fb[:, 1] - fa[:, 1]
    ox, oy = (c * dx + s * dy) / pp.SCALE_M, (-s * dx + c * dy) / pp.SCALE_M
    t = lambda v: torch.from_numpy(np.asarray(v, dtype=np.float32))
    return (torch.from_numpy(a), torch.from_numpy(b), t(meta[b, 4] - meta[a, 4]), t(ox), t(oy),
            t(fb[:, 2] - fa[:, 2]))


def mean_path(net, x):
    """The futures weighted by their chances: (n, horizons, 2) in target units."""
    paths, logits = net(x)
    p = logits.softmax(1)
    return (paths * p.unsqueeze(2)).sum(1).view(x.shape[0], -1, 2)


def consistency(net, xa, xb, dt, ox, oy, da):
    """ADR-047: how far, in metres, the later prediction of a person lies from the earlier one at the same moments
    (the mean of the futures; only where both predict)."""
    pa, pb = mean_path(net, xa), mean_path(net, xb)
    c, s = da.cos().view(-1, 1), da.sin().view(-1, 1)
    bx = c * pb[:, :, 0] - s * pb[:, :, 1] + ox.view(-1, 1)          # the later prediction in the earlier frame
    by = s * pb[:, :, 0] + c * pb[:, :, 1] + oy.view(-1, 1)
    hz = torch.tensor(pp.HORIZONS)
    step = hz[1] - hz[0]
    tau = dt.view(-1, 1) + hz.view(1, -1)                           # the same moments on the earlier prediction
    ext = torch.cat([torch.zeros(pa.shape[0], 1, 2), pa], dim=1)    # position 0 at time 0
    i0 = (tau / step).floor().long().clamp(0, len(pp.HORIZONS) - 1)
    f = (tau - i0.float() * step) / step
    a0 = ext.gather(1, i0.unsqueeze(2).expand(-1, -1, 2))
    a1 = ext.gather(1, (i0 + 1).unsqueeze(2).expand(-1, -1, 2))
    ax = a0[:, :, 0] * (1 - f) + a1[:, :, 0] * f
    ay = a0[:, :, 1] * (1 - f) + a1[:, :, 1] * f
    valid = (tau <= hz[-1] + 1e-6).float()
    d = ((ax - bx) ** 2 + (ay - by) ** 2 + 1e-10).sqrt() * pp.SCALE_M      # no infinite gradient at 0
    return (d * valid).sum() / valid.sum().clamp(min=1.0)


def evaluate(net, x, y, m, label):
    with torch.no_grad():
        paths, logits = net(x)
        ade, fde = displacement(paths, y, m)
        likely = logits.argmax(1)
        cv = constant_velocity(x).unsqueeze(1)
        cv_ade, cv_fde = displacement(cv, y, m)
    standing = x[:, VEL:VEL + 2].norm(dim=1) * pp.SCALE_MPS < pp.WALK_MPS
    rows = {}
    for name, sel in (("all", torch.ones_like(standing)), ("walking", ~standing), ("standing", standing)):
        if int(sel.sum()) == 0:
            continue
        r = {
            "n": int(sel.sum()),
            "cv_ade": cv_ade[sel, 0].mean().item(), "cv_fde": cv_fde[sel, 0].mean().item(),
            "min_ade": ade[sel].min(1).values.mean().item(), "min_fde": fde[sel].min(1).values.mean().item(),
            "likely_ade": ade[sel].gather(1, likely[sel].view(-1, 1)).mean().item(),
        }
        rows[name] = r
        print("  %-5s %-8s n %7d | constant velocity ADE %.3f FDE %.3f | net best of %d ADE %.3f FDE %.3f | most likely ADE %.3f"
              % (label, name, r["n"], r["cv_ade"], r["cv_fde"], MODES, r["min_ade"], r["min_fde"], r["likely_ade"]))
    return rows


def load(path):
    d = np.load(path)
    x, y, m = (torch.from_numpy(d[k].astype(np.float32)) for k in ("X", "Y", "M"))
    assert x.shape[1] == pp.FEATURES and y.shape[1] == pp.TARGETS, "the data was recorded with other features"
    return x, y, m


def load_all(folder, names):
    """Several recorded files as one set: (x, y, m, pairs); pairs (ADR-047) only from files with frames."""
    xs, ys, ms, pairs, n = [], [], [], [], 0
    for name in names:
        x, y, m = load(os.path.join(folder, name))
        p = pairs_of(np.load(os.path.join(folder, name))["meta"])
        if p is not None:
            pairs.append((p[0] + n, p[1] + n) + p[2:])
        xs.append(x)
        ys.append(y)
        ms.append(m)
        n += x.shape[0]
    joined = tuple(torch.cat(parts) for parts in zip(*pairs)) if pairs else None
    return torch.cat(xs), torch.cat(ys), torch.cat(ms), joined


def export(net, path, x_val, metrics, args):
    """The weights as JSON for the numpy forward pass, with example inputs and PyTorch's outputs for the test."""
    lin = [net.body[0], net.body[2], net.paths, net.logits]
    with torch.no_grad():
        ex = x_val[:8]
        paths, logits = net(ex)
    doc = {
        "about": "people predictor of ADR-046, trained by learn/train_people_net.py",
        "features": pp.FEATURES, "targets": pp.TARGETS, "horizons": list(pp.HORIZONS), "modes": MODES,
        "scale_m": pp.SCALE_M, "scale_mps": pp.SCALE_MPS, "velocity_index": VEL,
        "layers": [{"w": l.weight.detach().numpy().round(6).tolist(), "b": l.bias.detach().numpy().round(6).tolist()}
                   for l in lin],
        "examples": {"x": ex.numpy().round(6).tolist(), "paths": paths.numpy().round(6).tolist(),
                     "logits": logits.numpy().round(6).tolist()},
        "validation": metrics, "trained": time.strftime("%Y-%m-%d %H:%M"), "args": vars(args),
        "smooth": args.smooth,
    }
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        json.dump(doc, f, separators=(",", ":"))
    print("exported %s (%.0f kB)" % (path, os.path.getsize(path) / 1024.0))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--data", required=True, help="folder with train.npz and val.npz")
    p.add_argument("--out", required=True, help="the JSON file for the robot")
    p.add_argument("--hidden", type=int, default=128)
    p.add_argument("--epochs", type=int, default=40)
    p.add_argument("--batch", type=int, default=512)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--seed", type=int, default=1)
    # ADR-047
    p.add_argument("--train", default="train.npz", help="comma-separated files in --data to train on")
    p.add_argument("--val", default="val.npz", help="comma-separated files in --data to choose the pass with")
    p.add_argument("--consistency", type=float, default=0.0, help="weight of the consistency term (ADR-047: 0.5)")
    p.add_argument("--weighting", type=float, default=0.0, help="extra weight of decisive samples (ADR-047: 2)")
    p.add_argument("--smooth", type=float, default=1.0, help="written to the file for Predictor (ADR-047: 0.5 or 1)")
    p.add_argument("--wd", type=float, default=0.0, help="weight decay (ADR-057: 1e-4; ADR-046 had none)")
    args = p.parse_args()
    torch.manual_seed(args.seed)
    xt, yt, mt, pt = load_all(args.data, args.train.split(","))
    xv, yv, mv, pv = load_all(args.data, args.val.split(","))
    wt, wv = weights_of(xt, args.weighting), weights_of(xv, args.weighting)
    print("train %d samples (%d pairs), validation %d (%d pairs)" % (
        xt.shape[0], 0 if pt is None else len(pt[0]), xv.shape[0], 0 if pv is None else len(pv[0])))
    use_pairs = args.consistency > 0 and pt is not None
    net = PeopleNet(args.hidden)
    opt = torch.optim.Adam(net.parameters(), lr=args.lr, weight_decay=args.wd)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)
    best, best_state, best_epoch = math.inf, None, 0
    evaluate(net, xv, yv, mv, "start")

    def steadiness(pairs, x):
        if pairs is None:
            return float("nan")
        with torch.no_grad():
            return consistency(net, x[pairs[0]], x[pairs[1]], *pairs[2:]).item()

    for epoch in range(1, args.epochs + 1):
        t0 = time.time()
        net.train()
        perm = torch.randperm(xt.shape[0])
        regs, clss, cons = [], [], []
        for i in range(0, xt.shape[0], args.batch):
            idx = perm[i:i + args.batch]
            loss, reg, cls = loss_of(net, xt[idx], yt[idx], mt[idx], wt[idx])
            if use_pairs:
                j = torch.randint(0, len(pt[0]), (args.batch,))
                c = consistency(net, xt[pt[0][j]], xt[pt[1][j]], pt[2][j], pt[3][j], pt[4][j], pt[5][j])
                loss = loss + args.consistency * c
                cons.append(c.item())
            opt.zero_grad()
            loss.backward()
            opt.step()
            regs.append(reg)
            clss.append(cls)
        sched.step()
        net.eval()
        with torch.no_grad():
            paths, _l = net(xv)
            ade = displacement(paths, yv, mv)[0].min(1).values
            v_ade = ((ade * wv).sum() / wv.sum()).item()
        v_steady = steadiness(pv, xv)
        score = v_ade + (args.consistency * v_steady if use_pairs else 0.0)   # the training objective, on validation
        print("epoch %2d  train best-of-%d ADE %.3f m, class %.3f, change %.3f m | validation ADE %.3f m, change %.3f m"
              "  (%.0f s)" % (epoch, MODES, float(np.mean(regs)), float(np.mean(clss)),
                              float(np.mean(cons)) if cons else float("nan"), v_ade, v_steady, time.time() - t0))
        if score < best - 1e-4:
            best, best_epoch = score, epoch
            best_state = {k: v.clone() for k, v in net.state_dict().items()}
    net.load_state_dict(best_state)
    net.eval()
    print("best epoch %d" % best_epoch)
    metrics = evaluate(net, xv, yv, mv, "val")
    metrics["change_m"] = steadiness(pv, xv)
    print("  change of the mean prediction between scans 0.4 s apart (validation): %.3f m" % metrics["change_m"])
    export(net, args.out, xv, metrics, args)


if __name__ == "__main__":
    main()
