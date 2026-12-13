"""Neural A* (Yonetani et al., ICML 2021) for the ADR-059 study. PyTorch.

`search` is A* written with whole-map tensor operations, so it is differentiable: the node to expand is the arg max
of exp(-f / tau) over the open list, taken hard in the forward pass and with the softmax's gradient in the backward
pass (straight-through). f = G_RATIO * g + (1 - G_RATIO) * (h + phi), h the Chebyshev distance plus 0.001 x the
Euclidean distance to the goal, and a node's neighbours get g + phi of the node (the update rules of the official code,
`minimal` branch, read 2026-11-19). With phi = 1 on every cell it is classical A* (unit moves, optimal); with
G_RATIO = 0 it is best-first search. `Encoder` is a small U-Net from (map, start + goal) to phi in [0, 1]; training
minimises the L1 distance between the cells the search expanded and the optimal path.
"""
import math

import torch
import torch.nn as nn
import torch.nn.functional as F

G_RATIO = 0.5
TB = 0.001                 # Euclidean tie-break in the heuristic


def _block(cin, cout):
    return nn.Sequential(nn.Conv2d(cin, cout, 3, padding=1), nn.BatchNorm2d(cout), nn.ReLU(),
                         nn.Conv2d(cout, cout, 3, padding=1), nn.BatchNorm2d(cout), nn.ReLU())


class Encoder(nn.Module):
    """U-Net with three levels (16, 32, 64 channels); input (B, 2, H, W) with H, W divisible by 4; output phi."""

    def __init__(self, ch=(16, 32, 64)):
        super().__init__()
        a, b, c = ch
        self.e1, self.e2, self.e3 = _block(2, a), _block(a, b), _block(b, c)
        self.u2, self.d2 = nn.ConvTranspose2d(c, b, 2, stride=2), _block(2 * b, b)
        self.u1, self.d1 = nn.ConvTranspose2d(b, a, 2, stride=2), _block(2 * a, a)
        self.out = nn.Conv2d(a, 1, 1)

    def forward(self, maps, starts, goals):
        x = torch.stack([maps, starts + goals], 1)
        x1 = self.e1(x)
        x2 = self.e2(F.max_pool2d(x1, 2))
        x3 = self.e3(F.max_pool2d(x2, 2))
        y2 = self.d2(torch.cat([self.u2(x3), x2], 1))
        y1 = self.d1(torch.cat([self.u1(y2), x1], 1))
        return torch.sigmoid(self.out(y1)).squeeze(1)


def heuristic(goals):
    """Chebyshev distance to the goal plus TB x the Euclidean distance, per cell (B, H, W)."""
    B, H, W = goals.shape
    gi = goals.flatten(1).argmax(1)
    gy, gx = (gi // W).float(), (gi % W).float()
    ys = torch.arange(H, dtype=torch.float32).view(1, H, 1)
    xs = torch.arange(W, dtype=torch.float32).view(1, 1, W)
    dy, dx = (ys - gy.view(B, 1, 1)).abs(), (xs - gx.view(B, 1, 1)).abs()
    return torch.maximum(dy, dx) + TB * torch.sqrt(dy * dy + dx * dx)


_NB = torch.ones(1, 1, 3, 3)
_NB[0, 0, 1, 1] = 0.0


def _neighbours(x):
    return F.conv2d(x.unsqueeze(1), _NB, padding=1).squeeze(1)


def search(cost, maps, starts, goals, g_ratio=G_RATIO, tmax=1.0):
    """The (differentiable) search. cost: phi (B, H, W); maps: 1 on free cells. Returns (expanded cells (B, H, W),
    path maps (B, H, W), solved (B,) bool, path length in moves (B,))."""
    B, H, W = maps.shape
    n = H * W
    tau = math.sqrt(W)
    h = heuristic(goals) + cost
    goal_idx = goals.flatten(1).argmax(1)
    open_ = starts.clone()
    hist = torch.zeros_like(maps)
    g = torch.zeros_like(maps)
    parents = torch.full((B, n), -1, dtype=torch.long)
    solved = torch.zeros(B, dtype=torch.bool)
    for _ in range(max(1, int(tmax * n))):
        f = g_ratio * g + (1.0 - g_ratio) * h
        f_exp = torch.exp(-f / tau) * open_
        p = (f_exp / f_exp.flatten(1).sum(1).clamp_min(1e-12).view(B, 1, 1)).flatten(1)
        idx = p.argmax(1)
        hard = F.one_hot(idx, n).float()
        sel = (hard + p - p.detach()).view(B, H, W)
        live = (~solved).float().view(B, 1, 1)
        sel = sel * live
        hist = (hist + sel).clamp(0.0, 1.0)
        open_ = (open_ - sel).clamp(0.0, 1.0)
        nb = _neighbours(sel) * maps
        g2 = _neighbours((g + cost) * sel)
        with torch.no_grad():
            upd = (((1.0 - open_) * (1.0 - hist) + open_ * (g > g2).float()) * nb).clamp(0.0, 1.0)
        g = g2 * upd + g * (1.0 - upd)
        open_ = (open_ + upd).clamp(0.0, 1.0)
        parents = torch.where(upd.flatten(1) > 0.5, idx.view(B, 1).expand(B, n), parents)
        solved = solved | ((idx == goal_idx) & (live.view(B) > 0.5))
        if bool(solved.all()):
            break
    paths = torch.zeros(B, n)
    length = torch.full((B,), -1, dtype=torch.long)
    start_idx = starts.flatten(1).argmax(1)
    for b in range(B):
        if not solved[b]:
            continue
        c, k = int(goal_idx[b]), 0
        paths[b, c] = 1.0
        while c != int(start_idx[b]) and k <= n:
            c = int(parents[b, c])
            if c < 0:
                break
            paths[b, c] = 1.0
            k += 1
        length[b] = k if c == int(start_idx[b]) else -1
    return hist, paths.view(B, H, W), solved, length


def vanilla(maps, starts, goals, g_ratio=G_RATIO, tmax=1.0):
    """Classical A* (phi = 1) or, with g_ratio 0, best-first search, through the same search."""
    return search(torch.ones_like(maps), maps, starts, goals, g_ratio, tmax)
