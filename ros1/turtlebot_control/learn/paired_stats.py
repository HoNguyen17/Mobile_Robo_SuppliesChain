"""Paired-comparison statistics for the ADR-109 step 3 reading (pure Python + numpy, no ROS).

- mcnemar_exact: exact two-sided McNemar test on the discordant counts (the form every earlier reading used).
- holm: Holm's step-down adjustment of a family of p-values.
- tango_z / tango_noninferiority_p / tango_ci: Tango's (1998) score test and interval for a difference of paired
  proportions (Statistics in Medicine 17:891-908, eqs. 24-26 and 33).
- cluster_bootstrap: a stratified cluster bootstrap that resamples whole clusters within each stratum and keeps every
  item (a paired observation) whole, so the pairing holds (ADR-110 amendment 4's form).

Conventions (Tango's): a paired table of n pairs; b = first positive and second negative, c = first negative and
second positive. The difference is lambda = p1 - p2, estimated by (b - c) / n. In step 3 the "first" is the fix arm and
the "second" is base, so lambda > 0 means more events in the arm.
"""
import math
from statistics import NormalDist
from typing import Callable, Dict, Hashable, List, Sequence, Tuple

import numpy as np

_N = NormalDist()


def mcnemar_exact(b: int, c: int) -> float:
    """Exact two-sided McNemar p-value: 2 x the binomial(b + c, 1/2) tail at min(b, c), capped at 1."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def holm(ps: Sequence[float]) -> List[float]:
    """Holm-adjusted p-values, in the input order (step-down, monotone, capped at 1)."""
    m = len(ps)
    order = sorted(range(m), key=lambda i: ps[i])
    adj = [0.0] * m
    running = 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (m - rank) * ps[i]))
        adj[i] = running
    return adj


def tango_z(b: int, c: int, n: int, delta: float) -> float:
    """Tango's score statistic Z(b, c; n, delta) for H0: lambda = -delta (eq. 24), with q21 the larger root of
    A x^2 + B x + C = 0, A = 2n, B = -b - c - (2n - b + c) delta, C = c delta (delta + 1) (eqs. 25-26)."""
    if n <= 0:
        raise ValueError("no pairs")
    a2 = 2.0 * n
    bq = -b - c - (2.0 * n - b + c) * delta
    cq = c * delta * (delta + 1.0)
    q21 = (math.sqrt(max(0.0, bq * bq - 4.0 * a2 * cq)) - bq) / (2.0 * a2)
    var = n * (2.0 * q21 - delta * (delta + 1.0))
    num = b - c + n * delta
    if var <= 1e-15:
        return 0.0 if abs(num) < 1e-12 else math.copysign(math.inf, num)
    return num / math.sqrt(var)


def tango_noninferiority_p(b: int, c: int, n: int, margin: float) -> float:
    """One-sided p for H0: lambda >= margin against H1: lambda < margin (the arm raises the event rate by less than
    the margin). Z is Tango's statistic at lambda = margin, i.e. delta = -margin; p = Phi(Z)."""
    return _N.cdf(tango_z(b, c, n, -margin))


def _solve(f: Callable[[float], float], target: float, lo: float, hi: float) -> float:
    """lambda in [lo, hi] with f(lambda) = target, for f decreasing (bisection to 1e-10)."""
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if f(mid) > target:
            lo = mid
        else:
            hi = mid
        if hi - lo < 1e-10:
            break
    return 0.5 * (lo + hi)


def tango_ci(b: int, c: int, n: int, level: float = 0.95) -> Tuple[float, float]:
    """Tango's score interval for lambda (eq. 33): the lower limit solves Z(b, c; n, -lambda) = +z, the upper
    Z(b, c; n, -lambda) = -z, with z the upper (1 - level) / 2 normal point. Z(.., -lambda) decreases in lambda."""
    z = _N.inv_cdf(1.0 - (1.0 - level) / 2.0)
    f = lambda lam: tango_z(b, c, n, -lam)
    return _solve(f, z, -1.0, 1.0), _solve(f, -z, -1.0, 1.0)


def cluster_bootstrap(values: np.ndarray, clusters: Sequence[Hashable], strata: Sequence[Hashable],
                      stat: Callable[[np.ndarray], float], n_boot: int = 10000, seed: int = 0) -> np.ndarray:
    """Stratified cluster bootstrap. Item i (one paired observation, e.g. one run in base and in the arm, so the pair
    stays whole) belongs to clusters[i] within strata[i]. Each resample draws, within each stratum, as many clusters as
    it has, with replacement, and takes every item of each drawn cluster. Returns stat of each resample."""
    values = np.asarray(values, dtype=float)
    if len(values) != len(clusters) or len(values) != len(strata):
        raise ValueError("values, clusters and strata differ in length")
    groups: Dict[Hashable, Dict[Hashable, List[int]]] = {}
    for i, (s, k) in enumerate(zip(strata, clusters)):
        groups.setdefault(s, {}).setdefault((s, k), []).append(i)
    per_stratum = [[np.array(ix) for ix in sorted(g.values(), key=lambda ix: ix[0])] for _s, g in sorted(
        groups.items(), key=lambda kv: str(kv[0]))]
    rng = np.random.default_rng(seed)
    out = np.empty(n_boot)
    for r in range(n_boot):
        parts = []
        for cl in per_stratum:
            for j in rng.integers(0, len(cl), size=len(cl)):
                parts.append(cl[j])
        out[r] = stat(values[np.concatenate(parts)])
    return out


def percentile_interval(boot: np.ndarray, level: float = 0.95) -> Tuple[float, float]:
    """The percentile interval of a bootstrap distribution."""
    a = (1.0 - level) / 2.0
    lo, hi = np.percentile(boot, [100 * a, 100 * (1 - a)])
    return float(lo), float(hi)
