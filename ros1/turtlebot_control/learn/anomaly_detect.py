"""ADR-077: window features of the monitor's telemetry, rule baselines and a numpy Isolation Forest.

Windows of WINDOW_S seconds ending every STRIDE_S seconds. Rules are one statistic and one threshold each, set on
clean training runs to a false-alarm budget per run; the forest (Liu, Ting and Zhou 2008) is trained on clean
training windows only and its threshold set to the same kind of budget. Nothing here acts on the robot.
"""
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

WINDOW_S = 3.0
STRIDE_S = 0.5
FEATURES = ("v_cmd", "v_odo", "v_pose", "slip_ratio", "progress", "w_flips", "w_abs", "residual", "scan_age",
            "replans", "hold", "person")
# a rule: (statistic, direction): fires when the statistic is >= (+1) or <= (-1) the threshold
RULES = {
    "stuck": ("slip_ratio_moving", -1),   # wheels turn (odometry >= 0.08 m/s) but the pose does not follow
    "oscillation": ("w_flips", +1),       # sign changes of the commanded turn rate above 0.3 rad/s
    "drift": ("residual", +1),            # lidar hits off the static map, from the estimated pose
    "stale": ("scan_age", +1),            # the newest scan is this old
}
MOVING_ODO = 0.08
FLIP_W = 0.3


def windows(tel: Dict[str, np.ndarray]) -> Tuple[np.ndarray, np.ndarray, Dict[str, np.ndarray]]:
    """(window end times, feature matrix [n, len(FEATURES)], extra statistics by name)."""
    t = tel["t"]
    if len(t) < 2:
        return np.zeros(0), np.zeros((0, len(FEATURES))), {k: np.zeros(0) for k, _ in RULES.values()}
    ends = np.arange(t[0] + WINDOW_S, t[-1] + 1e-9, STRIDE_S)
    rows, slip_mv = [], []
    step = np.hypot(np.diff(tel["x"]), np.diff(tel["y"]))
    for e in ends:
        s = (t > e - WINDOW_S) & (t <= e)
        idx = np.where(s)[0]
        if len(idx) < 3:
            rows.append([0.0] * len(FEATURES))
            slip_mv.append(1.0)
            continue
        a, b = idx[0], idx[-1]
        dur = max(t[b] - t[a], 1e-6)
        v_pose = float(np.sum(step[a:b]) / dur)
        v_odo = float(np.mean(np.abs(tel["v_odo"][idx])))
        slip = v_pose / max(v_odo, 0.02) if v_odo >= 0.03 else 1.0
        w = tel["w_cmd"][idx]
        big = w[np.abs(w) > FLIP_W]
        flips = float(np.sum(np.sign(big[1:]) != np.sign(big[:-1]))) if len(big) > 1 else 0.0
        ss = (tel["scan_t"] > e - WINDOW_S) & (tel["scan_t"] <= e)
        resid = float(np.mean(tel["residual"][ss])) if ss.any() else 0.0
        age = float(np.max(tel["scan_age"][ss])) if ss.any() else 0.0
        rep = float(np.sum((tel["replans"] > e - WINDOW_S) & (tel["replans"] <= e)))
        rows.append([float(np.mean(tel["v_cmd"][idx])), v_odo, v_pose, slip,
                     float((tel["dist_goal"][a] - tel["dist_goal"][b]) / dur), flips,
                     float(np.mean(np.abs(w))), resid, age, rep, float(np.mean(tel["hold"][idx])),
                     float(np.min(tel["person"][idx]))])
        slip_mv.append(slip if v_odo >= MOVING_ODO else 1.0)
    X = np.array(rows, dtype=float)
    extra = {"slip_ratio_moving": np.array(slip_mv, dtype=float)}
    for f in ("w_flips", "residual", "scan_age"):
        extra[f] = X[:, FEATURES.index(f)]
    return ends, X, extra


def run_extreme(stat: np.ndarray, direction: int) -> float:
    """The run's most alarming value of a statistic (max for >= rules, min for <= rules)."""
    if len(stat) == 0:
        return -math.inf if direction > 0 else math.inf
    return float(np.max(stat)) if direction > 0 else float(np.min(stat))


def budget_threshold(extremes: Sequence[float], direction: int, budget: float) -> float:
    """The threshold that lets at most floor(budget * n) clean runs fire: just beyond the (k+1)-th most alarming run
    extreme. Ties stay on the quiet side."""
    v = np.asarray(extremes, dtype=float) * (1.0 if direction > 0 else -1.0)   # as a >= statistic
    v = np.sort(v)[::-1]              # most alarming first
    k = int(math.floor(budget * len(v)))
    edge = v[k] if k < len(v) else -math.inf
    thr = np.nextafter(edge, math.inf)
    return float(thr) if direction > 0 else float(-thr)


def fires(stat: np.ndarray, direction: int, thr: float) -> np.ndarray:
    return stat >= thr if direction > 0 else stat <= thr


# ---------------- Isolation Forest (numpy) ----------------

def _c(n: float) -> float:
    """Average path length of an unsuccessful search in a binary search tree of n points (Liu et al. 2008)."""
    if n <= 1:
        return 0.0
    if n == 2:
        return 1.0
    return 2.0 * (math.log(n - 1.0) + 0.5772156649) - 2.0 * (n - 1.0) / n


class IsolationForest:
    def __init__(self, n_trees: int = 100, sample: int = 256, seed: int = 0) -> None:
        self.n_trees, self.sample, self.seed = n_trees, sample, seed
        self.trees: List[list] = []
        self.psi = 0

    def fit(self, X: np.ndarray) -> "IsolationForest":
        rng = np.random.RandomState(self.seed)
        self.psi = min(self.sample, len(X))
        limit = int(math.ceil(math.log2(max(self.psi, 2))))
        self.trees = []
        for _ in range(self.n_trees):
            idx = rng.choice(len(X), self.psi, replace=False)
            nodes: list = []
            self._grow(X[idx], 0, limit, rng, nodes)
            self.trees.append(nodes)
        return self

    def _grow(self, X: np.ndarray, depth: int, limit: int, rng, nodes: list) -> int:
        """Nodes as lists: [feature, split, left, right] or [-1, size]. Returns the node index."""
        me = len(nodes)
        nodes.append(None)
        lo, hi = (X.min(axis=0), X.max(axis=0)) if len(X) else (None, None)
        spread = np.where(hi > lo)[0] if len(X) > 1 else np.zeros(0, dtype=int)
        if depth >= limit or len(X) <= 1 or len(spread) == 0:
            nodes[me] = [-1, len(X)]
            return me
        f = int(rng.choice(spread))
        s = rng.uniform(lo[f], hi[f])
        left = X[X[:, f] < s]
        right = X[X[:, f] >= s]
        li = self._grow(left, depth + 1, limit, rng, nodes)
        ri = self._grow(right, depth + 1, limit, rng, nodes)
        nodes[me] = [f, s, li, ri]
        return me

    def _path(self, nodes: list, x: np.ndarray) -> float:
        i, depth = 0, 0
        while True:
            n = nodes[i]
            if n[0] < 0:
                return depth + _c(n[1])
            i = n[2] if x[n[0]] < n[1] else n[3]
            depth += 1

    def _arrays(self, nodes: list) -> Tuple[np.ndarray, ...]:
        f = np.array([n[0] for n in nodes], dtype=int)
        split = np.array([n[1] if n[0] >= 0 else 0.0 for n in nodes], dtype=float)
        left = np.array([n[2] if n[0] >= 0 else 0 for n in nodes], dtype=int)
        right = np.array([n[3] if n[0] >= 0 else 0 for n in nodes], dtype=int)
        leaf = np.array([_c(n[1]) if n[0] < 0 else 0.0 for n in nodes], dtype=float)
        return f, split, left, right, leaf

    def score(self, X: np.ndarray) -> np.ndarray:
        """Anomaly score in (0, 1): 2 ** (-mean path length / c(psi)); higher is more anomalous. All rows of X go
        down each tree together (vectorised; the same paths as `_path`)."""
        if len(X) == 0:
            return np.zeros(0)
        if not hasattr(self, "_arr") or len(self._arr) != len(self.trees):
            self._arr = [self._arrays(t) for t in self.trees]
        X = np.asarray(X, dtype=float)
        rows = np.arange(len(X))
        total = np.zeros(len(X))
        for f, split, left, right, leaf in self._arr:
            node = np.zeros(len(X), dtype=int)
            depth = np.zeros(len(X))
            active = f[node] >= 0
            while active.any():
                a = np.where(active)[0]
                n = node[a]
                go_left = X[rows[a], f[n]] < split[n]
                node[a] = np.where(go_left, left[n], right[n])
                depth[a] += 1.0
                active = f[node] >= 0
            total += depth + leaf[node]
        h = total / len(self.trees)
        return 2.0 ** (-h / _c(self.psi))


# ---------------- events ----------------

def detection(ends: np.ndarray, alarm: np.ndarray, onset: Optional[float], duration: Optional[float],
              end_t: float) -> Dict[str, Optional[float]]:
    """For one run: false alarms (alarm windows ending before the onset, or anywhere in a clean run, merged into
    events), whether the fault was detected (an alarm ending within [onset, onset + duration + WINDOW_S]), and the
    delay from the onset to that first alarm."""
    if onset is None:
        return {"false_events": float(_events(ends, alarm)), "detected": None, "delay": None, "happened": None}
    happened = onset < end_t
    before = alarm & (ends < onset)
    stop = onset + (duration if duration is not None and math.isfinite(duration) else math.inf) + WINDOW_S
    inside = alarm & (ends >= onset) & (ends <= stop)
    hit = np.where(inside)[0]
    return {"false_events": float(_events(ends, before)), "detected": bool(len(hit)) if happened else None,
            "delay": float(ends[hit[0]] - onset) if len(hit) else None, "happened": happened}


def _events(ends: np.ndarray, alarm: np.ndarray) -> int:
    """Alarm windows merged into events: consecutive alarm windows are one event."""
    if not alarm.any():
        return 0
    a = alarm.astype(int)
    return int(a[0] + np.sum((a[1:] == 1) & (a[:-1] == 0)))
