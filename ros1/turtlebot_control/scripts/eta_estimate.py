"""ADR-075: the task ETA of one leg with a conformal P10-P90 range, from what the planner knows at departure.

Pure Python, standard library only, so a ROS node can use it as it is (the planned corners come from the planner's
`Planned:` line or `/planned_path`). Nothing here changes how the robot moves: the estimate is for people (the
mission, the dashboard), never for the safety layer.

    model = EtaModel.load("config/eta_model.json")       # written by learn/eta_eval.py export
    est = model.estimate(corners, mix="realistic", leg="dropoff")
    json.dumps(est)    # {"leg": "dropoff", "eta_s": 41.2, "lo_s": 35.0, "hi_s": 49.8, "planned_m": 8.9, ...}

The model is a least-squares line on the deployable features (planned length, corner count, total turn angle) and
two conformal offsets of the signed residual (each tail at most alpha / 2), one pair per worker mix where calibrated
(Mondrian) and one pooled pair for an unknown mix. It is calibrated on offline harness runs, not on Unity; the
estimate carries that note.
"""
import json
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

DEPLOYABLE = ("L", "corners", "turn_rad")   # known at departure from the planned path (ADR-075)
TURN_DEG = 20.0                              # a heading change above this counts as a turn (reported, not a feature)
NOTE = "calibrated on offline harness runs, not on Unity"


def path_features(corners: Sequence[Point]) -> Dict[str, float]:
    """The planned path's features: length L (m), corners (the planner's count, start and goal included, as in its
    `Planned: N corners` line), turn_rad (sum of the absolute heading changes at the inner corners) and turns (inner
    corners turning more than TURN_DEG)."""
    pts = [(float(p[0]), float(p[1])) for p in corners]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    turn, turns = 0.0, 0
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        if (a[0] == b[0] and a[1] == b[1]) or (b[0] == c[0] and b[1] == c[1]):
            continue
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        d = abs((h2 - h1 + math.pi) % (2.0 * math.pi) - math.pi)
        turn += d
        turns += d > math.radians(TURN_DEG)
    return {"L": length, "corners": float(len(pts)), "turn_rad": turn, "turns": float(turns)}


class EtaModel:
    """A fitted ETA: intercept and weights on named features, and conformal offsets (lo, hi) of the residual
    y - prediction per band ('pooled' and, if calibrated, one per mix)."""

    def __init__(self, features: Sequence[str], beta: Sequence[float], bands: Dict[str, Sequence[float]],
                 alpha: float = 0.2, name: str = "eta-ols-v1", info: Optional[Dict[str, Any]] = None) -> None:
        if len(beta) != len(features) + 1:
            raise ValueError("beta needs an intercept and one weight per feature")
        if "pooled" not in bands:
            raise ValueError("a model needs the pooled band")
        self.features = list(features)
        self.beta = [float(b) for b in beta]
        self.bands = {k: (float(v[0]), float(v[1])) for k, v in bands.items()}
        self.alpha = float(alpha)
        self.name = name
        self.info = dict(info or {})

    @classmethod
    def from_dict(cls, d: Dict[str, Any]) -> "EtaModel":
        return cls(d["features"], d["beta"], d["bands"], d.get("alpha", 0.2), d.get("model", "eta-ols-v1"),
                   d.get("info"))

    @classmethod
    def load(cls, path: str) -> "EtaModel":
        with open(path, encoding="utf-8") as fh:
            return cls.from_dict(json.load(fh))

    def to_dict(self) -> Dict[str, Any]:
        return {"model": self.name, "features": self.features, "beta": self.beta,
                "bands": {k: list(v) for k, v in self.bands.items()}, "alpha": self.alpha, "info": self.info}

    def predict(self, feats: Dict[str, float]) -> float:
        return self.beta[0] + sum(b * float(feats[f]) for b, f in zip(self.beta[1:], self.features))

    def band(self, mix: Optional[str]) -> Tuple[str, Tuple[float, float]]:
        key = mix if (mix is not None and mix in self.bands) else "pooled"
        return key, self.bands[key]

    def estimate(self, corners: Sequence[Point], mix: Optional[str] = None, leg: Optional[str] = None,
                 elapsed_s: float = 0.0) -> Dict[str, Any]:
        """The ETA of a leg that departs along `corners` (the planned path); the P10-P90 range is lo_s to hi_s.
        elapsed_s: seconds already spent on the leg; every value is raised to at least this. That is a display rule
        only: the range is calibrated for the estimate at departure, not for one made part way."""
        feats = path_features(corners)
        eta = self.predict(feats)
        key, (q_lo, q_hi) = self.band(mix)
        lo, hi = eta + q_lo, eta + q_hi
        floor = max(0.0, float(elapsed_s))
        return {"leg": leg, "eta_s": round(max(eta, floor), 1), "lo_s": round(max(lo, floor), 1),
                "hi_s": round(max(hi, floor), 1) if math.isfinite(hi) else None,
                "planned_m": round(feats["L"], 2), "corners": int(feats["corners"]), "band": key,
                "coverage": round(1.0 - self.alpha, 2), "model": self.name, "note": NOTE}


def to_json(est: Dict[str, Any]) -> str:
    """The String payload for `/mission/eta` (std_msgs/String, JSON)."""
    return json.dumps(est, sort_keys=True)


def corners_from_path_msg(poses: List[Any]) -> List[Point]:
    """Corner points from a nav_msgs/Path's poses (each with .pose.position.x/.y); duck-typed, no ROS import."""
    return [(p.pose.position.x, p.pose.position.y) for p in poses]
