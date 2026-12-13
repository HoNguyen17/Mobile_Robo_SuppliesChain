"""ADR-075: task ETA models and conformal ranges, numpy only (no scikit-learn on the Python that ROS uses).

Models (all fitted on training warehouses only):
    rate        t = L * s, s = sum(t) / sum(L): the "planned length over an effective speed" baseline
    ols         least squares with an intercept on a named feature set (eta_model.FEATURE_SETS)
Ranges (fitted on calibration warehouses only, never on the rows they are scored on):
    signed      split conformal on the signed residual r = y - prediction: lo at the floor((n+1) a/2)-th smallest,
                hi at the ceil((n+1)(1 - a/2))-th smallest, so each tail misses at most a/2 (Romano, Patterson and
                Candes 2019, the asymmetric variant; Angelopoulos and Bates 2021, section 2)
    absolute    split conformal on |r|: one half-width, the ceil((n+1)(1 - a))-th smallest
    Mondrian    either of the two, run within each group (here the worker mix); coverage holds per group
                (Angelopoulos and Bates 2021, section 4.1)
"""
import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

FEATURE_SETS = {
    "length": ("L",),
    "deployable": ("L", "corners", "turn_rad"),                    # the planner knows these at departure
    "oracle": ("L", "corners", "turn_rad", "n_workers", "n_stop", "dwell_s", "n_nonreactive"),   # upper bound only
}
EXCLUDED = ("stopped_s", "stops_n", "contacts", "contacts_moving", "contacts_standing", "gap", "detour_ratio",
            "personal_space_s", "spin_s", "within_reach_s", "verdicts", "touched_classes", "contact_workers")


def design(rows: Sequence[Dict], features: Sequence[str]) -> np.ndarray:
    """The design matrix: a column of ones, then one column per feature. A post-run field is refused (leakage)."""
    bad = [f for f in features if f in EXCLUDED]
    if bad:
        raise ValueError("post-run fields cannot be features: %s" % ", ".join(bad))
    return np.array([[1.0] + [float(r[f]) for f in features] for r in rows], dtype=float)


def fit_ols(X: np.ndarray, y: np.ndarray) -> np.ndarray:
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    return beta


def fit_rate(L: np.ndarray, y: np.ndarray) -> float:
    """Seconds per planned metre, the ratio estimator sum(t) / sum(L)."""
    return float(np.sum(y) / np.sum(L))


def signed_offsets(res: Sequence[float], alpha: float) -> Tuple[float, float]:
    """(lo, hi) offsets for prediction + offset; -inf / +inf when n is too small for the tail."""
    r = np.sort(np.asarray(res, dtype=float))
    n = len(r)
    k_lo = int(math.floor((n + 1) * alpha / 2.0))
    k_hi = int(math.ceil((n + 1) * (1.0 - alpha / 2.0)))
    lo = r[k_lo - 1] if 1 <= k_lo <= n else -math.inf
    hi = r[k_hi - 1] if 1 <= k_hi <= n else math.inf
    return float(lo), float(hi)


def absolute_offsets(res: Sequence[float], alpha: float) -> Tuple[float, float]:
    r = np.sort(np.abs(np.asarray(res, dtype=float)))
    n = len(r)
    k = int(math.ceil((n + 1) * (1.0 - alpha)))
    q = float(r[k - 1]) if 1 <= k <= n else math.inf
    return -q, q


OFFSETS = {"signed": signed_offsets, "absolute": absolute_offsets}


def bands(res: np.ndarray, groups: Optional[Sequence[str]], alpha: float, kind: str = "signed"
          ) -> Dict[str, Tuple[float, float]]:
    """{'pooled': (lo, hi)} plus one entry per group when groups are given (Mondrian)."""
    f = OFFSETS[kind]
    out = {"pooled": f(res, alpha)}
    if groups is not None:
        g = np.asarray(groups)
        for k in sorted(set(g.tolist())):
            out[k] = f(res[g == k], alpha)
    return out


def interval(pred: np.ndarray, groups: Optional[Sequence[str]], b: Dict[str, Tuple[float, float]],
             mondrian: bool) -> Tuple[np.ndarray, np.ndarray]:
    lo = np.empty(len(pred))
    hi = np.empty(len(pred))
    for i, p in enumerate(pred):
        key = groups[i] if (mondrian and groups is not None and groups[i] in b) else "pooled"
        lo[i], hi[i] = p + b[key][0], p + b[key][1]
    return lo, hi


def point_metrics(y: np.ndarray, pred: np.ndarray) -> Dict[str, float]:
    e = y - pred
    ss = float(np.sum((y - y.mean()) ** 2)) if len(y) > 1 else 0.0
    return {"n": int(len(y)), "mae": float(np.mean(np.abs(e))), "mape": float(np.mean(np.abs(e) / y)),
            "bias": float(np.mean(e)), "rmse": float(np.sqrt(np.mean(e ** 2))),
            "r2": (1.0 - float(np.sum(e ** 2)) / ss) if ss > 0 else float("nan")}


def interval_metrics(y: np.ndarray, lo: np.ndarray, hi: np.ndarray, alpha: float) -> Dict[str, float]:
    """Coverage, misses below and above, mean width and the interval (Winkler) score of Gneiting and Raftery 2007:
    width + (2 / alpha) * distance outside; lower is better."""
    below, above = y < lo, y > hi
    width = hi - lo
    score = width + (2.0 / alpha) * ((lo - y) * below + (y - hi) * above)
    return {"n": int(len(y)), "coverage": float(np.mean(~(below | above))), "below": float(np.mean(below)),
            "above": float(np.mean(above)), "width": float(np.mean(width)), "score": float(np.mean(score))}


def warehouse_bootstrap(groups: Sequence[int], values: np.ndarray, n_boot: int = 2000, seed: int = 0
                        ) -> Tuple[float, float, float]:
    """Mean of `values` and its 95 % percentile interval, resampling whole warehouses (the runs of one warehouse
    move together, so rows are not independent)."""
    g = np.asarray(groups)
    keys = np.unique(g)
    idx = {k: np.where(g == k)[0] for k in keys}
    rng = np.random.RandomState(seed)
    means = []
    for _ in range(n_boot):
        pick = rng.choice(keys, size=len(keys), replace=True)
        rows = np.concatenate([idx[k] for k in pick])
        means.append(float(np.mean(values[rows])))
    return float(np.mean(values)), float(np.percentile(means, 2.5)), float(np.percentile(means, 97.5))


def terciles(x: np.ndarray, edges: Optional[Iterable[float]] = None) -> Tuple[np.ndarray, List[float]]:
    """Bin 0, 1, 2 by the given edges (or this sample's terciles)."""
    e = list(edges) if edges is not None else [float(np.percentile(x, 100 / 3.0)), float(np.percentile(x, 200 / 3.0))]
    return np.digitize(x, e), e
