"""Where will each person be in the next seconds? The input of the learned predictor (ADR-046). Pure Python and numpy.

The manoeuvre planner (ADR-044) predicted every walking person at constant velocity and every standing person as
standing for good. On the test set of benchmark v2 that assumption is where contacts come from: two thirds of them
were avoidable by a robot that knew where the person would walk (ADR-044, "Final results"). A person in an aisle
does not follow that rule, and a robot cannot be given a rule for every case; it can learn from experience what
people do. This module is the robot's side of that: what it observes about a person, in the form the network reads.

The form is borrowed from pedestrian trajectory prediction (Social-GAN, Trajectron++): the recent track of the
person, relative to where they are now and turned so that their walking direction points along +x, so the network
learns one behaviour, not one per compass direction. Added for this setting: how the person last walked and how
long ago they stopped (a pause of a few seconds is often followed by walking on), where the robot is relative to
them (people who look react to it), and a small patch of the static map around them (racks bound where they can go).

    TrackHistory   the scans of one person, updated every scan from the tracker (world_model tracks)
    features       one person's input vector at one moment (FEATURES numbers)
    targets        their real future, for training: positions at HORIZONS seconds in the same frame

Nothing here imports ROS or a learning library; the network itself is in `PeopleNet` (a numpy forward pass of the
weights exported by the training script, ADR-046).
"""
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

SCAN_DT_S = 0.2              # the tracker updates at the lidar's 5 Hz
HISTORY_STEPS = 10           # 2 s of track, sampled every SCAN_DT_S
WALK_MPS = 0.15              # faster than this is walking (as world_model.MOVING_SPEED_MPS)
VELOCITY_SPAN_S = 0.6        # velocity from the displacement over this long
STOOD_CAP_S = 15.0           # "stopped walking this long ago", clipped
PATCH_CELLS = 8              # the map patch: PATCH_CELLS x PATCH_CELLS cells ...
PATCH_CELL_M = 0.3           # ... of this size, centred on the person, turned with their frame
ROBOT_CAP_M = 6.0            # the robot's relative position is clipped to this
HORIZONS = tuple(0.5 * (k + 1) for k in range(12))   # the future predicted: 0.5 to 6.0 s
SCALE_M = 2.0                # positions are divided by this, speeds by SCALE_MPS, so inputs are about unit size
SCALE_MPS = 1.0

FEATURES = (2 * HISTORY_STEPS + HISTORY_STEPS    # history (x, y) and its mask
            + 2 + 2 + 2                          # velocity now, the last walking velocity, has walked / stood for
            + 4                                  # robot position and velocity
            + PATCH_CELLS * PATCH_CELLS)         # map patch
TARGETS = 2 * len(HORIZONS)


class TrackHistory:
    """What the robot has seen of one person: (time, x, y) per scan, the last walking velocity and when they stopped."""

    def __init__(self) -> None:
        self.samples = []            # type: List[Tuple[float, float, float]]
        self.last_walk = None        # type: Optional[Tuple[float, float]]   # (vx, vy) the last time they walked
        self.walked_until = None     # type: Optional[float]                  # when they last walked

    def add(self, t: float, x: float, y: float) -> None:
        if self.samples and t <= self.samples[-1][0] + 1e-9:
            return
        self.samples.append((t, x, y))
        keep_from = t - (HISTORY_STEPS + 2) * SCAN_DT_S - VELOCITY_SPAN_S
        while len(self.samples) > 2 and self.samples[1][0] < keep_from:
            self.samples.pop(0)
        v = self.velocity()
        if math.hypot(*v) >= WALK_MPS and len(self.samples) >= 2:
            # walking over the whole span and in the last scan too: not the slowing down into a stop
            t0, x0, y0 = self.samples[-2]
            if math.hypot(x - x0, y - y0) / max(1e-6, t - t0) >= WALK_MPS:
                self.last_walk, self.walked_until = v, t

    def velocity(self) -> Point:
        """Displacement over the last VELOCITY_SPAN_S (or what there is) per second."""
        if len(self.samples) < 2:
            return 0.0, 0.0
        t1, x1, y1 = self.samples[-1]
        old = self.samples[0]
        for s in reversed(self.samples[:-1]):
            old = s
            if t1 - s[0] >= VELOCITY_SPAN_S - 1e-9:
                break
        dt = t1 - old[0]
        return ((x1 - old[1]) / dt, (y1 - old[2]) / dt) if dt > 1e-6 else (0.0, 0.0)

    def at(self, t: float) -> Optional[Point]:
        """The position at time t by linear interpolation (None before the first sample)."""
        s = self.samples
        if not s or t < s[0][0] - 1e-9:
            return None
        if t >= s[-1][0]:
            return s[-1][1], s[-1][2]
        for (ta, xa, ya), (tb, xb, yb) in zip(s, s[1:]):
            if ta <= t <= tb:
                f = (t - ta) / (tb - ta) if tb > ta else 0.0
                return xa + f * (xb - xa), ya + f * (yb - ya)
        return s[-1][1], s[-1][2]


class Histories:
    """The TrackHistory of every track id, updated from the tracker's dicts each scan; old ids are dropped."""

    def __init__(self, forget_s: float = 2.0) -> None:
        self.by_id = {}              # type: Dict[int, TrackHistory]
        self.seen = {}               # type: Dict[int, float]
        self.first = {}              # type: Dict[int, float]   # when each id was first seen (ADR-054)
        self.forget_s = forget_s

    def update(self, t: float, tracks: Sequence[Dict[str, float]]) -> None:
        for tr in tracks:
            k = int(tr["id"])
            self.by_id.setdefault(k, TrackHistory()).add(t, float(tr["x"]), float(tr["y"]))
            self.seen[k] = t
            self.first.setdefault(k, t)
        for k in [k for k, ts in self.seen.items() if t - ts > self.forget_s]:
            del self.by_id[k], self.seen[k], self.first[k]


def frame_of(h: TrackHistory, robot_xy: Point) -> Tuple[float, float, float]:
    """(x, y, angle) of the person's frame: at their last position, +x along their walking direction now, else the one
    they last walked in, else towards the robot (someone who never walked is most likely to step towards the aisle)."""
    t, x, y = h.samples[-1]
    vx, vy = h.velocity()
    if math.hypot(vx, vy) >= WALK_MPS:
        a = math.atan2(vy, vx)
    elif h.last_walk is not None:
        a = math.atan2(h.last_walk[1], h.last_walk[0])
    else:
        a = math.atan2(robot_xy[1] - y, robot_xy[0] - x)
    return x, y, a


def to_frame(frame: Tuple[float, float, float], px: float, py: float) -> Point:
    x, y, a = frame
    c, s = math.cos(a), math.sin(a)
    dx, dy = px - x, py - y
    return c * dx + s * dy, -s * dx + c * dy


def rotate(frame: Tuple[float, float, float], vx: float, vy: float) -> Point:
    c, s = math.cos(frame[2]), math.sin(frame[2])
    return c * vx + s * vy, -s * vx + c * vy


def from_frame(frame: Tuple[float, float, float], fx: float, fy: float) -> Point:
    x, y, a = frame
    c, s = math.cos(a), math.sin(a)
    return x + c * fx - s * fy, y + s * fx + c * fy


def features(h: TrackHistory, robot: Tuple[float, float, float, float, float],
             occupied: Callable[[float, float], bool]) -> Tuple[List[float], Tuple[float, float, float]]:
    """(the FEATURES input numbers, the frame they are in) for one person. robot: (x, y, yaw, v, w) now; occupied(x, y):
    the static map (racks, walls)."""
    frame = frame_of(h, robot[:2])
    t_now = h.samples[-1][0]
    out = []        # type: List[float]
    mask = []       # type: List[float]
    for k in range(HISTORY_STEPS, 0, -1):          # oldest first, the newest is the frame's origin and left out
        p = h.at(t_now - k * SCAN_DT_S)
        if p is None:
            out += [0.0, 0.0]
            mask.append(0.0)
        else:
            fx, fy = to_frame(frame, p[0], p[1])
            out += [fx / SCALE_M, fy / SCALE_M]
            mask.append(1.0)
    out += mask
    vx, vy = rotate(frame, *h.velocity())
    out += [vx / SCALE_MPS, vy / SCALE_MPS]
    if h.last_walk is not None:
        wx, wy = rotate(frame, *h.last_walk)
        stood = min(STOOD_CAP_S, max(0.0, t_now - (h.walked_until or t_now)))
        out += [wx / SCALE_MPS, wy / SCALE_MPS, 1.0, stood / STOOD_CAP_S]
    else:
        out += [0.0, 0.0, 0.0, 0.0]
    rx, ry = to_frame(frame, robot[0], robot[1])
    d = math.hypot(rx, ry)
    if d > ROBOT_CAP_M:
        rx, ry = rx * ROBOT_CAP_M / d, ry * ROBOT_CAP_M / d
    rvx, rvy = rotate(frame, robot[3] * math.cos(robot[2]), robot[3] * math.sin(robot[2]))
    out += [rx / SCALE_M, ry / SCALE_M, rvx / SCALE_MPS, rvy / SCALE_MPS]
    half = PATCH_CELLS / 2.0
    for j in range(PATCH_CELLS):
        for i in range(PATCH_CELLS):
            gx, gy = from_frame(frame, (i + 0.5 - half) * PATCH_CELL_M, (j + 0.5 - half) * PATCH_CELL_M)
            out.append(1.0 if occupied(gx, gy) else 0.0)
    return out, frame


def targets(frame: Tuple[float, float, float], future: Callable[[float], Optional[Point]], t_now: float
            ) -> Tuple[List[float], List[float]]:
    """(the TARGETS numbers, a mask per horizon) of where the person really was HORIZONS seconds later, in the frame of
    `features`; future(t) is their true position at time t, None when they had left."""
    out, mask = [], []
    for h in HORIZONS:
        p = future(t_now + h)
        if p is None:
            out += [0.0, 0.0]
            mask.append(0.0)
        else:
            fx, fy = to_frame(frame, p[0], p[1])
            out += [fx / SCALE_M, fy / SCALE_M]
            mask.append(1.0)
    return out, mask


# ---------------- the trained network (numpy) ----------------
_LOADED = {}                 # path -> PeopleNet, one per process


def load_net(path: str) -> "PeopleNet":
    if path not in _LOADED:
        _LOADED[path] = PeopleNet.load(path)
    return _LOADED[path]


class Predictor:
    """What the planner node (and the offline harness) runs every scan: the track histories and the network. `update`
    returns the tracks with `futures` and `horizons` added for every person (walking, or standing after having
    walked), the form manoeuvre_planner.people_of reads; other tracks are returned unchanged.

    smooth (ADR-047): the chance of each future is `smooth` times the network's new chance plus the rest of the
    previous scan's, so one scan's change of mind moves it only part of the way (1.0: no smoothing; the default is
    the network file's `smooth`). The futures keep their meaning from scan to scan (one stays, one walks on, ...)."""

    def __init__(self, net: "PeopleNet", smooth: Optional[float] = None) -> None:
        self.net = net
        self.histories = Histories()
        self.smooth = float(getattr(net, "smooth", 1.0) if smooth is None else smooth)
        self.chances = {}            # type: Dict[int, List[float]]   # track id -> the chances of the last scan

    def update(self, t: float, tracks: Sequence[Dict], robot: Tuple[float, float, float, float, float],
               occupied: Callable[[float, float], bool]) -> List[Dict]:
        self.histories.update(t, tracks)
        people = [tr for tr in tracks if tr.get("person") or tr.get("moving")]
        rows = [features(self.histories.by_id[int(tr["id"])], robot, occupied) for tr in people]
        futures = self.net.predict(rows)
        for k in [k for k in self.chances if k not in self.histories.by_id]:
            del self.chances[k]
        for tr, f in zip(people, futures):
            k = int(tr["id"])
            new = [p for p, _pts in f]
            old = self.chances.get(k)
            if old is not None and len(old) == len(new) and self.smooth < 1.0:
                mixed = [self.smooth * a + (1.0 - self.smooth) * b for a, b in zip(new, old)]
                total = sum(mixed)
                new = [p / total for p in mixed]
                f[:] = [(p, pts) for p, (_q, pts) in zip(new, f)]
            self.chances[k] = new
        by_id = {int(tr["id"]): f for tr, f in zip(people, futures)}
        out = []
        for tr in tracks:
            f = by_id.get(int(tr["id"]))
            if f is None:
                out.append(dict(tr))
            else:
                out.append(dict(tr, futures=[(round(p, 4), [(round(x, 3), round(y, 3)) for x, y in pts]) for p, pts in f],
                                horizons=list(HORIZONS), futures_t=t))
        return out


class PeopleNet:
    """The predictor trained by learn/train_people_net.py, run with numpy: for one person, MODES possible futures
    (positions in the world at HORIZONS seconds) with their probabilities. Loaded from the exported JSON; the robot
    needs no learning library."""

    def __init__(self, doc: Dict) -> None:
        import numpy as np            # only the trained network needs numpy; the rest of this module does not
        if int(doc["features"]) != FEATURES or int(doc["targets"]) != TARGETS or \
                [round(h, 6) for h in doc["horizons"]] != [round(h, 6) for h in HORIZONS]:
            raise ValueError("the network was trained on other features than this people_predictor.py")
        self.modes = int(doc["modes"])
        self.vel = int(doc["velocity_index"])
        self.layers = [(np.asarray(l["w"], dtype=np.float64), np.asarray(l["b"], dtype=np.float64)) for l in doc["layers"]]
        self.horizons = np.asarray(HORIZONS, dtype=np.float64)
        self.smooth = float(doc.get("smooth", 1.0))      # ADR-047: how Predictor carries the chances between scans

    @classmethod
    def load(cls, path: str) -> "PeopleNet":
        import json
        with open(path) as f:
            return cls(json.load(f))

    def forward(self, x):
        """(paths, logits) for rows of features: paths (n, modes, TARGETS) in the frame's scaled units."""
        import numpy as np
        x = np.asarray(x, dtype=np.float64)
        (w0, b0), (w1, b1), (w2, b2), (w3, b3) = self.layers
        h = np.maximum(0.0, x @ w0.T + b0)
        h = np.maximum(0.0, h @ w1.T + b1)
        v = x[:, self.vel:self.vel + 2] * SCALE_MPS / SCALE_M
        cv = np.stack([v[:, :1] * self.horizons, v[:, 1:2] * self.horizons], axis=2).reshape(x.shape[0], -1)
        paths = cv[:, None, :] + (h @ w2.T + b2).reshape(x.shape[0], self.modes, TARGETS)
        return paths, h @ w3.T + b3

    def predict(self, rows: Sequence[Tuple[List[float], Tuple[float, float, float]]]
                ) -> List[List[Tuple[float, List[Point]]]]:
        """For each (features, frame) of `features`: [(probability, world positions at HORIZONS)] per future."""
        import numpy as np
        if not rows:
            return []
        paths, logits = self.forward([r[0] for r in rows])
        e = np.exp(logits - logits.max(axis=1, keepdims=True))
        probs = e / e.sum(axis=1, keepdims=True)
        out = []
        for (_x, frame), pa, pr in zip(rows, paths, probs):
            futures = []
            for k in range(self.modes):
                pts = [from_frame(frame, float(pa[k, 2 * i]) * SCALE_M, float(pa[k, 2 * i + 1]) * SCALE_M)
                       for i in range(len(HORIZONS))]
                futures.append((float(pr[k]), pts))
            out.append(futures)
        return out
