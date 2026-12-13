"""The learned manoeuvre choice (ADR-048): which of the manoeuvre planner's candidates to take. Pure Python and numpy,
no ROS.

The manoeuvre planner (ADR-044) builds its candidates and prices each with one hand-written cost. Here a small network
adds a correction to that price, learned by reinforcement learning in the offline harness
(learn/train_manoeuvre_policy.py):

    score(candidate) = -cost / T + f(situation, candidate)

The last layer of f starts at zero, so an untrained policy is the manoeuvre planner itself. Everything the network
sees is relative to the robot and the route (`context`, `candidate_features`), nothing about the map. The candidates
are the planner's, so every path the policy can pick is one the planner found free of racks.

`Chooser` is what `ManoeuvrePlanner(chooser=...)` calls every scan in which it compares candidates: it takes the best
score, or in training samples one by the softmax of the scores and keeps a log of what it saw and chose.
"""
import json
import math
import os
from typing import Dict, List, Optional, Sequence

import numpy as np

from lane_shift import _tangent, project, room, STEP_M
import manoeuvre_planner as mp

PEOPLE = 3                   # the nearest people the policy sees
PERSON = 6                   # present, along, across (/ SCALE_M), velocity along, across (m/s), walking
SCALE_M = 3.0
CTX = 10 + PEOPLE * PERSON   # 28
CAND = 16
COST_CLIP = 50.0
MAX_CANDS = 48


def context(planner: "mp.ManoeuvrePlanner", robot: Sequence[float], pts: Sequence[Sequence[float]],
            tracks: Sequence[Dict], free, v_now: float) -> List[float]:
    """The situation, in the route's frame at the robot (along it, and to its left)."""
    x, y, yaw = robot[0], robot[1], robot[2]
    s_r, d_r, _k = project(pts, (x, y))
    i = max(0, min(len(pts) - 1, int(round(s_r / STEP_M))))
    tx, ty = _tangent(pts, i)
    on = pts[i]
    left = room(free, on, (-ty, tx), mp.ROOM_MAX_M) / mp.ROOM_MAX_M
    right = room(free, on, (ty, -tx), mp.ROOM_MAX_M) / mp.ROOM_MAX_M
    kind = planner.kind
    out = [v_now / mp.V_NOMINAL, d_r, mp.heading_slope(pts, s_r, yaw),
           1.0 if kind == "route" else 0.0, 1.0 if kind == "lane" else 0.0, 1.0 if kind == "wait" else 0.0,
           planner.d, 1.0 if planner.reached else 0.0, left, right]
    people = [tr for tr in tracks if tr.get("person") or tr.get("moving")]
    people.sort(key=lambda tr: math.hypot(tr["x"] - x, tr["y"] - y))
    for k in range(PEOPLE):
        if k < len(people):
            tr = people[k]
            dx, dy = tr["x"] - x, tr["y"] - y
            vx, vy = tr.get("vx", 0.0), tr.get("vy", 0.0)
            out += [1.0, (dx * tx + dy * ty) / SCALE_M, (-dx * ty + dy * tx) / SCALE_M,
                    vx * tx + vy * ty, -vx * ty + vy * tx, 1.0 if tr.get("moving") else 0.0]
        else:
            out += [0.0] * PERSON
    return out


def _clip(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def candidate_features(c: "mp.Candidate", best_cost: float) -> List[float]:
    """One candidate as the policy sees it: what it is, and its price and the parts of it."""
    p = c.profile
    cost = min(c.cost, 1e6)
    return [1.0 if c.kind == "lane" else 0.0, 1.0 if c.kind == "wait" else 0.0, 1.0 if c.same else 0.0,
            1.0 if c.quick else 0.0, c.d, abs(c.d), c.mean_offset, c.pivot_s / 2.0,
            _clip(p.gap, -0.5, 2.0), p.lost / mp.HORIZON_S, p.v / mp.V_NOMINAL,
            0.0 if p.s_stop == math.inf else 1.0, _clip(c.standing_gap, -0.5, 2.0),
            min(cost, COST_CLIP) / 10.0, math.log1p(max(0.0, cost)) / 3.0, min(cost - best_cost, COST_CLIP) / 10.0]


def log_cost(costs):
    """sign(c) log(1 + |c|): rises with the cost, so the best candidate is the same, but differences of hundreds
    (a predicted hit) become a few units a small network can outweigh (ADR-049)."""
    return np.sign(costs) * np.log1p(np.abs(costs))


class Policy:
    """The trained network, exported by learn/train_manoeuvre_policy.py or learn/train_from_search.py: f as dense
    layers (ReLU between), T, and how the hand cost enters the score ("linear": -cost / T, ADR-048; "log":
    -log_cost(cost) / T, ADR-049)."""

    def __init__(self, doc: Dict) -> None:
        assert doc["ctx"] == CTX and doc["cand"] == CAND, "the policy was trained with other features"
        self.layers = [(np.asarray(l["w"], dtype=np.float64), np.asarray(l["b"], dtype=np.float64)) for l in doc["f"]]
        self.t = math.exp(float(doc["log_t"]))
        self.cost = doc.get("cost", "linear")

    def base(self, costs: np.ndarray) -> np.ndarray:
        return log_cost(costs) if self.cost == "log" else costs

    def tie(self, cost0: float) -> float:
        """The score difference that counts as a tie with the committed manoeuvre: the planner's 1e-9 of cost."""
        c = np.array([cost0, cost0 - 1e-9])
        b = self.base(c)
        return float(b[0] - b[1]) / self.t

    @classmethod
    def load(cls, path: str) -> "Policy":
        with open(path) as f:
            return cls(json.load(f))

    def scores(self, ctx: Sequence[float], cands: np.ndarray, costs: np.ndarray) -> np.ndarray:
        n = cands.shape[0]
        h = np.concatenate([np.repeat(np.asarray(ctx, dtype=np.float64)[None, :], n, axis=0), cands], axis=1)
        for k, (w, b) in enumerate(self.layers):
            h = h @ w.T + b
            if k < len(self.layers) - 1:
                h = np.maximum(0.0, h)
        return -self.base(costs) / self.t + h[:, 0]


class Chooser:
    """policy None: the hand cost alone (score -cost). sample: draw by the softmax of the scores (training), with
    `rng` (numpy Generator); otherwise the best score, the committed manoeuvre (index 0) keeping ties as the planner
    does. record: keep (t, context, candidate features, costs, chosen, its log-probability, whether it is the same
    manoeuvre) per decision in `log`; `t` is set by the caller before the planner's update."""

    def __init__(self, policy: Optional[Policy] = None, sample: bool = False, rng=None, record: bool = False) -> None:
        self.policy, self.sample, self.rng, self.record = policy, sample, rng, record
        self.t = 0.0
        self.log = []   # type: List[tuple]

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now) -> int:
        cands = cands[:MAX_CANDS]
        costs = np.array([c.cost for c in cands], dtype=np.float64)
        need = self.policy is not None or self.record
        ctx = context(planner, robot, pts, tracks, free, v_now) if need else None
        feats = np.array([candidate_features(c, float(costs.min())) for c in cands]) if need else None
        s = self.policy.scores(ctx, feats, costs) if self.policy is not None else -costs
        z = s - s.max()
        logp = z - math.log(float(np.exp(z).sum()))
        if self.sample:
            a = int(self.rng.choice(len(cands), p=np.exp(logp) / np.exp(logp).sum()))
        else:
            a = int(np.argmax(s))
            if s[a] <= s[0] + (self.policy.tie(costs[0]) if self.policy is not None else 1e-9):
                a = 0
        if self.record:
            self.log.append((self.t, ctx, feats, costs, a, float(logp[a]), bool(cands[a].same or a == 0)))
        return a


# ---------------------------------------------------------------- ADR-051: a learned risk on speed, a rescue when sure

def _dense(layers, x):
    for k, (w, b) in enumerate(layers):
        x = x @ w.T + b
        if k < len(layers) - 1:
            x = np.maximum(0.0, x)
    return x


def _layers(spec):
    return [(np.asarray(l["w"], dtype=np.float64), np.asarray(l["b"], dtype=np.float64)) for l in spec]


def gate_inputs(planner, cands, robot, pts, tracks, free, v_now, only=None) -> np.ndarray:
    """The inputs of the gated chooser per candidate (all, or the indices in `only`): the situation, the candidate's
    features (against the best cost of all of them), its log cost and people_hypotheses.extra. The dense risk data of
    ADR-053 records the planner's own choice with this same function."""
    import people_hypotheses as ph
    costs = np.array([c.cost for c in cands], dtype=np.float64)
    idx = list(range(len(cands))) if only is None else list(only)
    ctx = np.asarray(context(planner, robot, pts, tracks, free, v_now), dtype=np.float64)
    best = float(costs.min())
    feats = np.array([candidate_features(cands[i], best) for i in idx], dtype=np.float64)
    hyp, moving = ph.hypotheses(tracks, pts, robot[:2])
    ex = np.array([ph.extra(cands[i], robot, v_now, hyp, moving) for i in idx], dtype=np.float64)
    return np.hstack([np.repeat(ctx[None, :], len(idx), 0), feats, log_cost(costs[idx])[:, None], ex])


def gate_inputs_v2(planner, cands, robot, pts, tracks, free, v_now, only=None) -> np.ndarray:
    """ADR-054: `gate_inputs` and the inputs of gate_futures (the people network's futures and the track history), for
    the time-to-contact risk. Without gate futures on the tracks the futures part is 'nobody near' (tested)."""
    import gate_futures as gf
    idx = list(range(len(cands))) if only is None else list(only)
    base = gate_inputs(planner, cands, robot, pts, tracks, free, v_now, idx)
    return np.hstack([base, gf.extra_inputs(cands, robot, tracks, v_now, idx)])


class GatedChooser:
    """The gated choice of ADR-051, exported by learn/train_gated.py. At a decision: the hand choice h (the planner's
    own, ties to the committed manoeuvre); a risk network says how likely h ends in a contact. Risk at least
    tau_path: the rescue network's candidate; else at least tau_stop: h with a stop for HOLD_S; else at least
    tau_slow: h at SLOW share of full speed for HOLD_S; else h. After it acts, the planner alone decides until
    WINDOW_S after that action (a label scores an action as "this for HOLD_S, then the planner", ADR-051 amendment).
    `cap(t)` is the speed cap the harness (and, later, the follower) applies. Every input is per candidate
    (`gate_inputs`).
    ADR-053: with `risk_ensemble` in the doc, the risk is the smallest of the members' (act only when all agree); with
    `persist` k, an action needs the risk at its level at k consecutive decisions (less than PERSIST_GAP_S apart)."""
    HOLD_S = 2.0
    WINDOW_S = 8.0
    SLOW = 0.5
    PERSIST_GAP_S = 0.5

    def __init__(self, doc: Dict, record: bool = False) -> None:
        assert doc.get("gated") and doc["ctx"] == CTX and doc["cand"] == CAND, "not a gated policy of these features"
        self.risk, self.rescue = _layers(doc["risk"]), _layers(doc["rescue"])
        self.risk_mu, self.risk_sd = np.asarray(doc["risk_mu"]), np.asarray(doc["risk_sd"])
        self.members = [(_layers(m["layers"]), np.asarray(m["mu"]), np.asarray(m["sd"]))
                        for m in doc.get("risk_ensemble", [])]
        self.rescue_mu, self.rescue_sd = np.asarray(doc["rescue_mu"]), np.asarray(doc["rescue_sd"])
        self.tau = doc["tau"]
        self.persist = int(doc.get("persist", 1))
        self.streak, self.last_t, self.streak_level = 0, -math.inf, None
        self.t, self.until, self.share = 0.0, -math.inf, None
        self.acted = -math.inf                # when the chooser last acted
        self.record, self.log = record, []   # (t, risk of h, action: 'hand' | 'slow' | 'stop' | 'path')

    @classmethod
    def load(cls, path: str, record: bool = False) -> "GatedChooser":
        with open(path) as f:
            return cls(json.load(f), record)

    def cap(self, t: float) -> Optional[float]:
        return self.share * mp.V_NOMINAL if (self.share is not None and t < self.until) else None

    def inputs(self, planner, cands, robot, pts, tracks, free, v_now, only=None) -> np.ndarray:
        return gate_inputs(planner, cands, robot, pts, tracks, free, v_now, only)

    @staticmethod
    def _sigmoid(z: float) -> float:
        return 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, z))))

    def risk_of(self, x: np.ndarray) -> float:
        if self.members:
            return min(self._sigmoid(float(_dense(l, (x - mu) / sd)[0])) for l, mu, sd in self.members)
        return self._sigmoid(float(_dense(self.risk, (x - self.risk_mu) / self.risk_sd)[0]))

    def _level(self, p: float) -> str:
        if p >= self.tau["path"]:
            return "path"
        if p >= self.tau["stop"]:
            return "stop"
        if p >= self.tau["slow"]:
            return "slow"
        return "hand"

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now) -> int:
        cands = cands[:MAX_CANDS]
        costs = np.array([c.cost for c in cands], dtype=np.float64)
        h = int(np.argmin(costs))
        if costs[h] >= costs[0] - 1e-9:
            h = 0
        if self.t < self.acted + self.WINDOW_S:
            self.streak = 0
            if self.record:
                self.log.append((self.t, math.nan, "window"))
            return 0 if (self.t < self.acted + self.HOLD_S and self.share is None) else h
        x_h = self.inputs(planner, cands, robot, pts, tracks, free, v_now, only=[h])[0]
        p = self.risk_of(x_h)
        level = self._level(p)
        # persistence (ADR-053): the same level or higher at `persist` consecutive decisions
        if level == "hand" or self.t - self.last_t > self.PERSIST_GAP_S:
            self.streak = 0
        self.last_t = self.t
        if level != "hand":
            self.streak += 1
        action, a = "hand", h
        if level != "hand" and self.streak >= self.persist:
            action = level
            if action == "path":
                X = self.inputs(planner, cands, robot, pts, tracks, free, v_now)
                a = int(np.argmax(_dense(self.rescue, (X - self.rescue_mu) / self.rescue_sd)[:, 0]))
                self.share = None
            elif action == "stop":
                self.share, self.until = 0.0, self.t + self.HOLD_S
            else:
                self.share, self.until = self.SLOW, self.t + self.HOLD_S
            self.acted, self.streak = self.t, 0
        if self.record:
            self.log.append((self.t, p, action))
        return a


CONFIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config")


class ValueGatedChooser(GatedChooser):
    """The gate of ADR-054. Each risk member gives the chance of a contact in each lead bin (LEAD_EDGES of
    dense_risk_data: 0-1, 1-2, 2-3, 3-5, 5-8 s) or none within 8 s (softmax over 6 outputs), from `gate_inputs_v2`.
    A member's value of acting = sum over bins of P(bin) x p_save(bin) - 2 x P(none) x p_cause; the gate's value is
    the smallest member's. The rescue's candidate (from `gate_inputs`, as ADR-053) is taken, held HOLD_S, when the value
    is at least theta at `persist` consecutive decisions; then the planner until WINDOW_S after the action. Never a
    stop or a slower speed. `gate_predictor`: the people network the harness or the planner node runs for the gate."""

    def __init__(self, doc: Dict, record: bool = False) -> None:
        assert doc.get("value_gate") and doc["ctx"] == CTX and doc["cand"] == CAND, "not a value gate of these features"
        self.rescue = _layers(doc["rescue"])
        self.rescue_mu, self.rescue_sd = np.asarray(doc["rescue_mu"]), np.asarray(doc["rescue_sd"])
        self.members = [(_layers(m["layers"]), np.asarray(m["mu"]), np.asarray(m["sd"])) for m in doc["hazard_ensemble"]]
        self.p_save = np.asarray(doc["p_save"], dtype=np.float64)
        self.p_cause = float(doc["p_cause"])
        self.theta = float(doc["theta"])
        self.persist = int(doc.get("persist", 1))
        self.gate_predictor = os.path.join(CONFIG_DIR, doc["gate_predictor"]) if doc.get("gate_predictor") else None
        self.streak, self.last_t = 0, -math.inf
        self.t, self.until, self.share = 0.0, -math.inf, None
        self.acted = -math.inf
        self.record, self.log = record, []

    @classmethod
    def load(cls, path: str, record: bool = False) -> "ValueGatedChooser":
        with open(path) as f:
            return cls(json.load(f), record)

    def value_of(self, x: np.ndarray) -> float:
        out = math.inf
        for layers, mu, sd in self.members:
            z = np.ravel(_dense(layers, (x - mu) / sd))       # the 6 logits of one decision
            e = np.exp(z - z.max())
            p = e / e.sum()
            out = min(out, float(p[:-1] @ self.p_save - 2.0 * p[-1] * self.p_cause))
        return out

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now) -> int:
        cands = cands[:MAX_CANDS]
        costs = np.array([c.cost for c in cands], dtype=np.float64)
        h = int(np.argmin(costs))
        if costs[h] >= costs[0] - 1e-9:
            h = 0
        if self.t < self.acted + self.WINDOW_S:
            self.streak = 0
            if self.record:
                self.log.append((self.t, math.nan, "window"))
            return 0 if self.t < self.acted + self.HOLD_S else h
        v = self.value_of(gate_inputs_v2(planner, cands, robot, pts, tracks, free, v_now, only=[h])[0])
        if v < self.theta or self.t - self.last_t > self.PERSIST_GAP_S:
            self.streak = 0
        self.last_t = self.t
        if v >= self.theta:
            self.streak += 1
        action, a = "hand", h
        if v >= self.theta and self.streak >= self.persist:
            X = gate_inputs(planner, cands, robot, pts, tracks, free, v_now)
            a = int(np.argmax(_dense(self.rescue, (X - self.rescue_mu) / self.rescue_sd)[:, 0]))
            action, self.acted, self.streak = "path", self.t, 0
        if self.record:
            self.log.append((self.t, v, action))
        return a


class EscapeChooser:
    """ADR-058: a rule decides when, a hand rule or a network decides which escape. The manoeuvre planner chooses its
    candidate as without it (the hand cost, ties to the committed manoeuvre). At each call (every scan with a person)
    the trigger of `escape_moves` is updated; when it fires, the option is decided:
        mode 'off'      always continue (the label tool logs the firings)
        mode 'rule'     escape_moves.hand_rule (arm R)
        mode 'learned'  the network's chance of a contact within 8 s per option; the escape with the smallest chance
                        when the chance of continue minus it is at least delta (arm L)
    A chosen move runs up to escape_moves.MOVE_S; `escape(t, pose, free)` is its command, which the harness (and later
    the follower) passes through escape_moves.safety_pass. The trigger is not updated while a move runs. `log` keeps
    (t, time to conflict, option, chances or None) per firing; `last` the inputs of the last firing (modes 'off' and
    'learned'); `forced` imposes an option at the next firing (`at_firing`, which the label tool overrides)."""

    def __init__(self, mode: str = "rule", doc: Optional[Dict] = None) -> None:
        import escape_moves as em
        assert mode in ("off", "rule", "learned")
        self.em, self.mode = em, mode
        self.trigger = em.Trigger()
        self.move = None
        self.t = 0.0
        self.log = []   # type: List[tuple]
        self.last = None   # (gate inputs of h, firing features) of the last firing, for the label tool
        self.forced = None
        if mode == "learned":
            assert doc and doc.get("escape") and len(doc["options"]) == len(em.OPTIONS)
            self.net = _layers(doc["net"])
            self.mu, self.sd = np.asarray(doc["mu"]), np.asarray(doc["sd"])
            self.delta = float(doc["delta"])

    @classmethod
    def load(cls, path: str) -> "EscapeChooser":
        with open(path) as f:
            return cls("learned", json.load(f))

    def chances(self, x_h: np.ndarray, f: Sequence[float]) -> np.ndarray:
        """The chance of a contact within 8 s for each option of escape_moves.OPTIONS."""
        n = len(self.em.OPTIONS)
        X = np.hstack([np.repeat(np.concatenate([x_h, np.asarray(f, dtype=np.float64)])[None, :], n, 0), np.eye(n)])
        z = _dense(self.net, (X - self.mu) / self.sd)[:, 0]
        return 1.0 / (1.0 + np.exp(-np.clip(z, -30.0, 30.0)))

    def at_firing(self, n: int) -> Optional[str]:
        """The option imposed at the n-th firing of the run, or None to decide as the mode says. Here: `forced`, once;
        the label tool overrides it to copy the run once per option."""
        forced, self.forced = self.forced, None
        return forced

    def escape(self, t: float, pose, free) -> Optional[tuple]:
        if self.move is None:
            return None
        cmd = self.em.move_command(self.move, t, pose, free)
        if cmd is None:
            self.move = None
        return cmd

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now) -> int:
        em = self.em
        cands = cands[:MAX_CANDS]
        costs = np.array([c.cost for c in cands], dtype=np.float64)
        h = int(np.argmin(costs))
        if costs[h] >= costs[0] - 1e-9:
            h = 0
        if self.move is not None:
            if self.t < self.move["t0"] + em.MOVE_S:
                return h
            self.move = None
            self.trigger.reset()
        fired = self.trigger.update(self.t, robot, v_now, tracks)
        if fired is None:
            return h
        ttc, tr = fired
        u = em.threat_dir(tr, robot)
        option, p, x_h, f = "continue", None, None, None
        if self.mode in ("off", "learned"):
            x_h = gate_inputs(planner, cands, robot, pts, tracks, free, v_now, only=[h])[0]
            f = em.features(robot, v_now, ttc, tr, u, free)
        self.last = (x_h, f)
        forced = self.at_firing(len(self.log))
        if forced is not None:
            option = forced
        elif self.mode == "rule":
            option = em.hand_rule(robot, u, free)
        elif self.mode == "learned":
            p = self.chances(x_h, f)
            k = 1 + int(np.argmin(p[1:]))
            if p[0] - p[k] >= self.delta:
                option = em.OPTIONS[k]
        if option != "continue":
            self.move = em.move_spec(option, u, robot, self.t)
        self.log.append((self.t, ttc, option, None if p is None else [float(x) for x in p]))
        return h


class RiskWatcher(Chooser):
    """ADR-060: the learned risk for the robot's warning to workers, never for its motion. At every decision it returns
    the planner's own choice (the hand cost, ties to the committed manoeuvre, as the dense data of ADR-053 recorded it)
    and computes the risk of a contact within 8 s from `gate_inputs` of that choice: the mean of the ensemble's members.
    `warning_on(t)`: the risk was at least tau at a decision within the last `hold_s` seconds."""

    def __init__(self, doc: Dict) -> None:
        super().__init__(None)
        assert doc.get("warning") and doc["ctx"] == CTX and doc["cand"] == CAND, "not a warning risk of these features"
        self.members = [(_layers(m["layers"]), np.asarray(m["mu"]), np.asarray(m["sd"])) for m in doc["risk_ensemble"]]
        self.tau, self.hold_s = float(doc["tau"]), float(doc.get("hold_s", 2.0))
        self.until = -math.inf
        self.log = []                       # (t, risk) per decision

    def risk_of(self, x: np.ndarray) -> float:
        return float(np.mean([GatedChooser._sigmoid(float(_dense(l, (x - mu) / sd)[0])) for l, mu, sd in self.members]))

    def __call__(self, planner, cands, robot, pts, tracks, free, v_now) -> int:
        cands = cands[:MAX_CANDS]
        a = super().__call__(planner, cands, robot, pts, tracks, free, v_now)
        p = self.risk_of(gate_inputs(planner, cands, robot, pts, tracks, free, v_now, only=[a])[0])
        if p >= self.tau:
            self.until = self.t + self.hold_s
        self.log.append((self.t, p))
        return a

    def warning_on(self, t: float) -> bool:
        return t < self.until


def load_chooser(path: str):
    """The chooser a policy file describes: the warning risk (ADR-060), the escape chooser (ADR-058), the value gate
    (ADR-054), gated (ADR-051) or the scored policy of ADR-048 / ADR-049."""
    with open(path) as f:
        doc = json.load(f)
    if doc.get("warning"):
        return RiskWatcher(doc)
    if doc.get("escape"):
        return EscapeChooser("learned", doc)
    if doc.get("value_gate"):
        return ValueGatedChooser(doc)
    return GatedChooser(doc) if doc.get("gated") else Chooser(Policy(doc))
