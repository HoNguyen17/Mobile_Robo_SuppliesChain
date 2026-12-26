"""ADR-113 K2, registered displacement: a world model whose tracks take their speed from a translation-only trimmed
ICP of each new cluster against the track's accumulated point model, instead of from the visible cluster centre.
Every value is frozen by ADR-113 amendment 2 (table in amendment 5); nothing is set on data.

Only the speed estimate differs from K0 (world_model.WorldModel): clustering, association, the moving decision and its
threshold, confirmation, was_moving, pausing, the standing clock and the memory rules are the parent's. K2 feeds the
parent's alpha-beta filter a measured position z = the aligned reference point (plus a fixed offset set at each
re-anchor so that a re-anchor never jumps the estimate), where K0 feeds it the cluster centre.

K2 reads only what the robot has: the map-frame points of the clusters, the tracker's association and time. It reads
no ground-truth field (a unit test checks this module's source). No ROS.
"""
import numpy as np

import world_model as wm

PAIR_MAX_M = 0.30        # correspondences farther than this are rejected first (1.5 x CLUSTER_EPS_M)
TRIM = 0.70              # the closest 70 % of the remaining pairs are kept ...
MIN_PAIRS = 3            # ... and at least this many
MIN_POINTS = 3           # fewer points in the cluster: no alignment, no model update, the filter predicts
MAX_ITER = 10
STEP_STOP_M = 0.001
RMS_MAX_M = 0.05         # trimmed RMS above this (one grid cell): a mismatch, re-anchor
MODEL_CELL_M = 0.05      # one model point per cell of the model frame (the newest kept)
MODEL_WINDOW_S = 5.0
MODEL_MAX = 400


class Model:
    """A track's accumulated points, relative to its reference point (the model frame), with the reference point's
    map position `ref`, and the offset between the filter's estimate and ref (set at each re-anchor)."""

    def __init__(self, pts, t, ref, offset=(0.0, 0.0)):
        self.ref = np.array(ref, dtype=float)
        self.offset = np.array(offset, dtype=float)
        self.cells = {}                              # model cell -> (x, y, t), relative to ref
        self.add(pts, t)

    def add(self, pts, t):
        for x, y in pts:
            rx, ry = x - self.ref[0], y - self.ref[1]
            self.cells[(int(np.floor(rx / MODEL_CELL_M)), int(np.floor(ry / MODEL_CELL_M)))] = (rx, ry, t)
        old = [c for c, v in self.cells.items() if t - v[2] > MODEL_WINDOW_S + 1e-9]
        for c in old:
            del self.cells[c]
        if len(self.cells) > MODEL_MAX:
            for c, _v in sorted(self.cells.items(), key=lambda kv: kv[1][2])[:len(self.cells) - MODEL_MAX]:
                del self.cells[c]

    def points(self):
        return np.array([(v[0], v[1]) for v in self.cells.values()], dtype=float)


def align(model_pts, new_pts, guess):
    """Translation-only trimmed ICP. model_pts: Nx2 in the model frame; new_pts: Mx2 in the map frame; guess: the
    predicted map position of the model frame's origin. Returns (ok, origin, trimmed rms, iterations)."""
    T = np.array(guess, dtype=float)
    rms, it = np.inf, 0
    converged = False
    for it in range(1, MAX_ITER + 1):
        rel = new_pts - T
        d2 = ((rel[:, None, :] - model_pts[None, :, :]) ** 2).sum(axis=2)
        nn = d2.argmin(axis=1)
        dist = np.sqrt(d2[np.arange(len(rel)), nn])
        keep = np.where(dist <= PAIR_MAX_M)[0]
        if len(keep) < MIN_PAIRS:
            return False, T, np.inf, it
        keep = keep[np.argsort(dist[keep], kind="stable")]
        keep = keep[:max(MIN_PAIRS, int(np.floor(TRIM * len(keep))))]
        resid = rel[keep] - model_pts[nn[keep]]
        step = resid.mean(axis=0)
        T = T + step
        rms = float(np.sqrt(((resid - step) ** 2).sum(axis=1).mean()))
        if np.hypot(step[0], step[1]) < STEP_STOP_M:
            converged = True
            break
    if not converged and rms > RMS_MAX_M:
        return False, T, rms, it
    return rms <= RMS_MAX_M, T, rms, it


class K2WorldModel(wm.WorldModel):
    """world_model.WorldModel with K2's speed estimate (see the module)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.models = {}            # track id -> Model
        self.k2_counts = {"aligned": 0, "reanchor": 0, "few_points": 0, "new": 0}
        self._pts_of = {}           # id(cell list of a cluster) -> its points, for this scan's _track
        self._centres = []          # (cx, cy, points) of this scan's clusters, for new tracks

    def _track(self, t, dt, groups, points, cell_groups):
        self._pts_of = {}
        self._centres = []
        for idx, cells in zip(groups, cell_groups):
            pts = [points[k] for k in idx]
            self._pts_of[id(cells)] = pts
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            self._centres.append((sum(xs) / len(xs), sum(ys) / len(ys), pts))
        before = {tr.id for tr in self.tracks}
        super()._track(t, dt, groups, points, cell_groups)
        for tr in self.tracks:
            if tr.id not in before and tr.id not in self.models:      # a new track: its cluster's centre is (x, y)
                pts = next((c[2] for c in self._centres if c[0] == tr.x and c[1] == tr.y), None)
                if pts is not None:
                    self.models[tr.id] = Model(pts, t, (tr.x, tr.y))
                    self.k2_counts["new"] += 1
        alive = {tr.id for tr in self.tracks}
        for i in [i for i in self.models if i not in alive]:
            del self.models[i]

    def _measure(self, tr, t, pts):
        """The measured position z for the filter, or None for 'predict only' (no speed update)."""
        m = self.models.get(tr.id)
        dt = t - tr.last_t
        if m is None:
            if len(pts) >= MIN_POINTS:
                xs, ys = [p[0] for p in pts], [p[1] for p in pts]
                self.models[tr.id] = Model(pts, t, (sum(xs) / len(xs), sum(ys) / len(ys)))
            return None
        if len(pts) < MIN_POINTS:
            self.k2_counts["few_points"] += 1
            return None
        guess = m.ref + np.array([tr.vx, tr.vy]) * dt
        ok, T, _rms, _it = align(m.points(), np.array(pts, dtype=float), guess)
        if not ok:
            self.k2_counts["reanchor"] += 1
            px, py = tr.at(dt)
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            mean = (sum(xs) / len(xs), sum(ys) / len(ys))
            self.models[tr.id] = Model(pts, t, mean, (px - mean[0], py - mean[1]))
            return None
        self.k2_counts["aligned"] += 1
        m.ref = T
        m.add(pts, t)
        z = m.ref + m.offset
        return float(z[0]), float(z[1])

    def _correct(self, tr, t, cluster):
        cx, cy, r, cells = cluster
        if t - tr.last_t <= 1e-6:
            return wm.WorldModel._correct(tr, t, cluster)
        pts = self._pts_of.get(id(cells), [])
        z = self._measure(tr, t, pts)
        if z is None:                                    # no speed update: the filter's prediction is the measurement
            z = tr.at(t - tr.last_t)
            if tr.hits == 1:                             # the parent's two-point start would set v = 0: keep it
                saved = (tr.vx, tr.vy)
                wm.WorldModel._correct(tr, t, (z[0], z[1], r, cells))
                tr.vx, tr.vy = saved
                return None
        return wm.WorldModel._correct(tr, t, (z[0], z[1], r, cells))

    def _reanchor(self, tr, t, cluster):
        out = wm.WorldModel._reanchor(tr, t, cluster)
        pts = self._pts_of.get(id(cluster[3]), [])
        if len(pts) >= 1:
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            mean = (sum(xs) / len(xs), sum(ys) / len(ys))
            self.models[tr.id] = Model(pts, t, mean, (tr.x - mean[0], tr.y - mean[1]))
        return out
