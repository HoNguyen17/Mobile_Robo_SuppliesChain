#!/usr/bin/env python3
"""Measures of human-like navigation (ADR-042), the same for the offline harness and the Unity runs (`ab_run.py`).

From plain traces of one leg:
  poses    [(t, x, y, yaw)]               the robot (ground truth, map frame)
  cmds     [(t, v, w)]                    the velocity commands of the follower
  workers  [(t, [(x, y), ...])]           ground-truth worker positions, list index = worker (metrics only, ADR-019)

it computes what an industrial, human-like robot is judged on besides collisions (SocNavBench, Arena-Rosnav,
"Principles and Guidelines for Evaluating Social Robot Navigation", 2023):
  safety      contacts split by whether the robot was moving (its fault) or standing (the worker walked in, ISO 3691-4
              asks a driverless truck to stop before contact, not to dodge), smallest time-to-collision
  reaction    how long before the closest approach the robot first slowed down or left its route for a worker
  smoothness  turn reversals, spinning on the spot, angular acceleration, linear jerk, stops and time stopped
  path        detour against the route, passing side for head-on workers (keep right) and crossing ones (behind)
  comfort     time inside a person's personal space (gap below 0.5 m), speed near people

No ROS imports: testable anywhere."""
import math
from typing import Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]
Pose = Tuple[float, float, float, float]          # t, x, y, yaw
Cmd = Tuple[float, float, float]                  # t, v, w
WorkerSample = Tuple[float, Sequence[Optional[Point]]]   # t, positions (None: that worker is not in the scene)

ROBOT_RADIUS_M = 0.257
WORKER_RADIUS_M = 0.15
MOVING_MPS = 0.05           # faster than this at a contact: the robot was driving into it
PERSONAL_GAP_M = 0.5        # personal-space compliance threshold (gap, not centre distance)
NEAR_PERSON_M = 1.0         # centre distance for "speed near people" (ADR-040: at most 0.15 m/s there)
ENCOUNTER_M = 1.5           # centre distance of an encounter (ab_run.ENCOUNTER_RANGE_M)
SENSOR_RANGE_M = 3.5        # lidar range: the earliest the robot could know about a worker
TTC_CAP_S = 10.0
REVERSAL_W = 0.5            # a clear turn (rad/s); a reversal is a clear turn the other way than the last one
SPIN_W, SPIN_V = 0.3, 0.03  # turning on the spot
SPIN_NEAR_M = 3.0           # ADR-064: spin near people, a worker within this centre distance and ahead along the route
CORRIDOR_M = 0.557          # ADR-064 amendment 8: a walker's line this close to the robot (gap rule 0.15 m + contact
#                             0.407 m, manoeuvre_planner.CORRIDOR_M) puts a standing robot in their way
STAND_V = 0.02              # ... and commanding less than this is standing
STOP_V, STOP_MIN_S = 0.02, 0.5
RESPONSE_V = 0.18           # m/s: slower than this counts as a response (cruise is 0.26)
RESPONSE_LAT_M = 0.15       # leaving the route sideways by this much counts as a response
CORNER_IGNORE_M = 0.6       # slowing within this of a route corner is the corner, not a response
STANDING_MPS = 0.15         # a worker slower than this at the closest approach is standing
SPEED_WINDOW_S = 0.15       # half-width of the window for speeds from positions


# ---------------- small helpers ----------------
def _dist_to_segment(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    seg2 = dx * dx + dy * dy
    t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def dist_to_polyline(p: Point, line: Sequence[Point]) -> float:
    if len(line) == 1:
        return math.hypot(p[0] - line[0][0], p[1] - line[0][1])
    return min(_dist_to_segment(p, a, b) for a, b in zip(line, line[1:]))


def travel_direction(p: Point, line: Sequence[Point]) -> Optional[Point]:
    """The unit direction of the route segment nearest to p (None without a route): the direction of travel, which a
    lane change or a turn on the spot does not change."""
    best = None  # type: Optional[Tuple[float, Point]]
    for a, b in zip(line, line[1:]):
        n = math.hypot(b[0] - a[0], b[1] - a[1])
        if n < 1e-9:
            continue
        d = _dist_to_segment(p, a, b)
        if best is None or d < best[0]:
            best = (d, ((b[0] - a[0]) / n, (b[1] - a[1]) / n))
    return best[1] if best is not None else None


def polyline_length(line: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(line, line[1:]))


def _index_at(times: Sequence[float], t: float) -> int:
    """Index of the last sample at or before t (0 if none)."""
    lo, hi = 0, len(times) - 1
    if hi < 0 or t <= times[0]:
        return 0
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if times[mid] <= t:
            lo = mid
        else:
            hi = mid - 1
    return lo


def robot_velocity(poses: Sequence[Pose], t: float, times: Optional[Sequence[float]] = None) -> Tuple[float, float]:
    """(vx, vy) of the robot at t from the positions within +/- SPEED_WINDOW_S."""
    if len(poses) < 2:
        return 0.0, 0.0
    times = times if times is not None else [p[0] for p in poses]
    i0 = _index_at(times, t - SPEED_WINDOW_S)
    i1 = min(len(poses) - 1, _index_at(times, t + SPEED_WINDOW_S) + 1)
    if i1 <= i0:
        i0, i1 = max(0, i1 - 1), min(len(poses) - 1, i0 + 1)
    dt = poses[i1][0] - poses[i0][0]
    if dt <= 1e-6:
        return 0.0, 0.0
    return (poses[i1][1] - poses[i0][1]) / dt, (poses[i1][2] - poses[i0][2]) / dt


def robot_speed(poses: Sequence[Pose], t: float, times: Optional[Sequence[float]] = None) -> float:
    vx, vy = robot_velocity(poses, t, times)
    return math.hypot(vx, vy)


def worker_tracks(workers: Sequence[WorkerSample]) -> List[List[Tuple[float, float, float]]]:
    """Per worker (list index), its samples [(t, x, y)]."""
    out = []  # type: List[List[Tuple[float, float, float]]]
    for t, positions in workers:
        for k, p in enumerate(positions):
            while len(out) <= k:
                out.append([])
            if p is not None:          # None: this worker is not in the scene (yet)
                out[k].append((t, p[0], p[1]))
    return out


def _times(track: Sequence[Tuple[float, float, float]]) -> List[float]:
    return [s[0] for s in track]


def _worker_at(track: Sequence[Tuple[float, float, float]], t: float,
               times: Optional[Sequence[float]] = None) -> Optional[Point]:
    if not track or t < track[0][0] - 0.1 or t > track[-1][0] + 0.1:
        return None
    i = _index_at(times if times is not None else _times(track), t)
    return track[i][1], track[i][2]


def _worker_velocity(track: Sequence[Tuple[float, float, float]], t: float, half: float = 0.25,
                     times: Optional[Sequence[float]] = None) -> Tuple[float, float]:
    times = times if times is not None else _times(track)
    i0, i1 = _index_at(times, t - half), min(len(track) - 1, _index_at(times, t + half) + 1)
    dt = track[i1][0] - track[i0][0]
    if dt <= 1e-6:
        return 0.0, 0.0
    return (track[i1][1] - track[i0][1]) / dt, (track[i1][2] - track[i0][2]) / dt


def time_to_collision(p: Point, u: Point, reach: float) -> float:
    """Smallest t >= 0 with |p + u t| <= reach (relative position p, relative velocity u); inf if never."""
    c = p[0] * p[0] + p[1] * p[1] - reach * reach
    if c <= 0.0:
        return 0.0
    a = u[0] * u[0] + u[1] * u[1]
    b = 2.0 * (p[0] * u[0] + p[1] * u[1])
    if a < 1e-12 or b >= 0.0:
        return math.inf
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return math.inf
    return (-b - math.sqrt(disc)) / (2.0 * a)


# ---------------- the measures ----------------
CMD_WINDOW_S = 0.3          # a contact is the robot's when it was commanded to move within this before the contact


def classify_contacts(contact_times: Sequence[float], poses: Sequence[Pose],
                      cmds: Optional[Sequence[Cmd]] = None) -> Tuple[int, int]:
    """(robot moving, robot standing) for the given contact times (e.g. Unity NPC collisions). With the commands, by
    what the robot was told to do in the CMD_WINDOW_S before the contact (a worker pushing a standing robot moves its
    pose, and the pose speed counted that push as the robot's, Unity S-06); without them, by the pose speed."""
    if cmds:
        ct = [c[0] for c in cmds]
        moving = 0
        for t in contact_times:
            i0, i1 = _index_at(ct, t - CMD_WINDOW_S), _index_at(ct, t)
            if any(abs(cmds[k][1]) > MOVING_MPS for k in range(i0, i1 + 1) if t - CMD_WINDOW_S - 0.05 <= ct[k] <= t):
                moving += 1
        return moving, len(contact_times) - moving
    times = [p[0] for p in poses]
    moving = sum(1 for t in contact_times if robot_speed(poses, t, times) > MOVING_MPS)
    return moving, len(contact_times) - moving


def contact_events(poses: Sequence[Pose], workers: Sequence[WorkerSample],
                   worker_radius: float = WORKER_RADIUS_M) -> List[float]:
    """Times at which the robot disc and a worker disc start to overlap (offline: there are no physics contacts)."""
    reach = ROBOT_RADIUS_M + worker_radius
    times = [p[0] for p in poses]
    events, inside = [], set()  # type: List[float], set
    for t, positions in workers:
        i = _index_at(times, t)
        rx, ry = poses[i][1], poses[i][2]
        now = {k for k, p in enumerate(positions) if p is not None and math.hypot(p[0] - rx, p[1] - ry) < reach}
        if now - inside:
            events.append(t)
        inside = now
    return events


def smoothness(cmds: Sequence[Cmd], gap_s: float = 0.25) -> Dict[str, float]:
    """Turn reversals, time spinning on the spot, RMS and 95th-percentile angular acceleration and RMS linear jerk of
    the commands. Samples further apart than gap_s (no command published) are not differenced."""
    reversals, spin, last_side = 0, 0.0, 0
    acc, jerk = [], []  # type: List[float], List[float]
    prev = None  # type: Optional[Cmd]
    prev_dv = None  # type: Optional[Tuple[float, float]]
    for c in cmds:
        t, v, w = c
        if abs(w) > REVERSAL_W:
            side = 1 if w > 0 else -1
            if last_side and side != last_side:
                reversals += 1
            last_side = side
        if prev is not None:
            dt = t - prev[0]
            if 1e-3 < dt <= gap_s:
                if abs(prev[2]) > SPIN_W and abs(prev[1]) < SPIN_V:
                    spin += dt
                acc.append((w - prev[2]) / dt)
                dv = (v - prev[1]) / dt
                if prev_dv is not None and t - prev_dv[0] <= gap_s:
                    jerk.append((dv - prev_dv[1]) / dt)
                prev_dv = (t, dv)
            else:
                prev_dv = None
        prev = c
    rms = lambda xs: math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else 0.0
    p95 = sorted(abs(a) for a in acc)[int(0.95 * (len(acc) - 1))] if acc else 0.0
    return {"reversals": reversals, "spin_s": spin, "ang_acc_rms": rms(acc), "ang_acc_p95": p95,
            "lin_jerk_rms": rms(jerk)}


def spin_near(cmds: Sequence[Cmd], poses: Sequence[Pose], workers: Sequence[WorkerSample], route: Sequence[Point],
              reach: float = SPIN_NEAR_M, gap_s: float = 0.25) -> Dict[str, float]:
    """ADR-064: time turning on the spot (as `smoothness`) while a worker is within `reach` of the robot and ahead of
    it along the direction of travel (the route; the heading without one), which a turn does not change."""
    if len(cmds) < 2 or not poses:
        return {"spin_near_s": 0.0}
    times = [p[0] for p in poses]
    tracks = worker_tracks(workers)
    ttimes = [_times(tr) for tr in tracks]
    spin = 0.0
    for prev, c in zip(cmds, cmds[1:]):
        dt = c[0] - prev[0]
        if not (1e-3 < dt <= gap_s and abs(prev[2]) > SPIN_W and abs(prev[1]) < SPIN_V):
            continue
        p = poses[_index_at(times, prev[0])]
        ahead = travel_direction((p[1], p[2]), route) if len(route) >= 2 else None
        ahead = ahead or (math.cos(p[3]), math.sin(p[3]))
        for track, tt in zip(tracks, ttimes):
            w = _worker_at(track, prev[0], tt)
            if w is not None and math.hypot(w[0] - p[1], w[1] - p[2]) < reach and \
                    (w[0] - p[1]) * ahead[0] + (w[1] - p[2]) * ahead[1] > 0.0:
                spin += dt
                break
    return {"spin_near_s": spin}


def standing_in_corridor(cmds: Sequence[Cmd], poses: Sequence[Pose], workers: Sequence[WorkerSample],
                         reach: float = CORRIDOR_M, gap_s: float = 0.25) -> Dict[str, float]:
    """ADR-064 amendment 8 (ground truth): time the robot stands while a worker ahead of it walks towards it on a line
    that passes within `reach` of the robot: standing in their way."""
    if len(cmds) < 2 or not poses:
        return {"standing_in_corridor_s": 0.0}
    times = [p[0] for p in poses]
    tracks = worker_tracks(workers)
    ttimes = [_times(tr) for tr in tracks]
    total = 0.0
    for prev, c in zip(cmds, cmds[1:]):
        dt = c[0] - prev[0]
        if not (1e-3 < dt <= gap_s and abs(prev[1]) < STAND_V):
            continue
        p = poses[_index_at(times, prev[0])]
        hx, hy = math.cos(p[3]), math.sin(p[3])
        for track, tt in zip(tracks, ttimes):
            w = _worker_at(track, prev[0], tt)
            if w is None:
                continue
            rx, ry = w[0] - p[1], w[1] - p[2]
            vx, vy = _worker_velocity(track, prev[0], half=0.25, times=tt)
            v = math.hypot(vx, vy)
            if v > 0.1 and rx * hx + ry * hy > 0.0 and rx * vx + ry * vy < 0.0 and abs(rx * vy - ry * vx) / v < reach:
                total += dt
                break
    return {"standing_in_corridor_s": total}


def stops(poses: Sequence[Pose], arrive_margin_s: float = 1.0) -> Dict[str, float]:
    """Stops after the robot first moved and before its last arrive_margin_s: count and total time stopped."""
    if len(poses) < 2:
        return {"stops_n": 0, "stopped_s": 0.0}
    times = [p[0] for p in poses]
    start = next((p[0] for p in poses if math.hypot(p[1] - poses[0][1], p[2] - poses[0][2]) > 0.05), None)
    if start is None:
        return {"stops_n": 0, "stopped_s": 0.0}
    end = poses[-1][0] - arrive_margin_s
    n, total, since = 0, 0.0, None  # type: int, float, Optional[float]
    for k in range(1, len(poses)):
        t = poses[k][0]
        if t < start or t > end:
            continue
        slow = robot_speed(poses, t, times) < STOP_V
        if slow and since is None:
            since = t
        elif not slow and since is not None:
            if t - since >= STOP_MIN_S:
                n += 1
                total += t - since
            since = None
    if since is not None and end - since >= STOP_MIN_S:
        n += 1
        total += end - since
    return {"stops_n": n, "stopped_s": total}


def encounters(poses: Sequence[Pose], workers: Sequence[WorkerSample], route: Sequence[Point],
               worker_radius: float = WORKER_RADIUS_M) -> List[Dict[str, float]]:
    """One record per worker that came within ENCOUNTER_M: kind (head-on, crossing, same way, standing), the side the
    robot passed on, the gap, warning time (worker first within lidar range -> closest approach) and reaction lead
    (first response -> closest approach)."""
    times = [p[0] for p in poses]
    corners = list(route[1:-1])
    # a response only counts once the robot has been cruising: starting from rest is not a reaction
    cruise = next((p[0] for p in poses if robot_speed(poses, p[0], times) >= RESPONSE_V), math.inf)
    out = []
    for k, track in enumerate(worker_tracks(workers)):
        best = None  # type: Optional[Tuple[float, float]]
        seen = None  # type: Optional[float]
        for t, x, y in track:
            i = _index_at(times, t)
            d = math.hypot(x - poses[i][1], y - poses[i][2])
            if seen is None and d <= SENSOR_RANGE_M:
                seen = t
            if best is None or d < best[1]:
                best = (t, d)
        if best is None or best[1] > ENCOUNTER_M or seen is None or len(track) < 2:
            continue
        tc = best[0]
        i = _index_at(times, tc)
        rx, ry, ryaw = poses[i][1], poses[i][2], poses[i][3]
        tt = _times(track)
        wx, wy = _worker_at(track, tc, tt)
        wvx, wvy = _worker_velocity(track, tc, times=tt)
        # head-on or crossing, and the passing side, relative to the direction of travel along the route (ADR-042): the
        # robot's heading at the closest approach is turned by the lane change itself
        hx, hy = travel_direction((rx, ry), route) or (math.cos(ryaw), math.sin(ryaw))
        wspeed = math.hypot(wvx, wvy)
        if wspeed < STANDING_MPS:
            kind = "standing"
        else:
            cosang = (wvx * hx + wvy * hy) / wspeed
            kind = "head_on" if cosang < -0.707 else ("same_way" if cosang > 0.707 else "crossing")
        left = hx * (wy - ry) - hy * (wx - rx) > 0.0       # the worker is on the robot's left: the robot keeps right
        behind = wvx * (rx - wx) + wvy * (ry - wy) < 0.0   # the robot is behind the worker's walking direction
        response = None
        for p in poses:
            if p[0] < max(seen, cruise) or p[0] > tc:
                continue
            off = dist_to_polyline((p[1], p[2]), route) if route else 0.0
            near_corner = any(math.hypot(p[1] - c[0], p[2] - c[1]) < CORNER_IGNORE_M for c in corners)
            if off > RESPONSE_LAT_M or (not near_corner and robot_speed(poses, p[0], times) < RESPONSE_V):
                response = p[0]
                break
        out.append({"worker": k, "kind": kind, "t_closest": tc, "gap": best[1] - ROBOT_RADIUS_M - worker_radius,
                    "keep_right": float(left), "behind": float(behind), "warning_s": tc - seen,
                    "reaction_lead_s": (tc - response) if response is not None else 0.0,
                    "reaction_delay_s": (response - seen) if response is not None else tc - seen})
    return out


def people_measures(poses: Sequence[Pose], workers: Sequence[WorkerSample],
                    worker_radius: float = WORKER_RADIUS_M) -> Dict[str, float]:
    """Smallest time-to-collision (constant velocities), time inside personal space, mean speed near people."""
    times = [p[0] for p in poses]
    tracks = worker_tracks(workers)
    ttimes = [_times(tr) for tr in tracks]
    reach = ROBOT_RADIUS_M + worker_radius
    ttc, personal, near_t, near_d = math.inf, 0.0, 0.0, 0.0
    for k in range(1, len(poses)):
        t, rx, ry = poses[k][0], poses[k][1], poses[k][2]
        dt = t - poses[k - 1][0]
        rvx, rvy = robot_velocity(poses, t, times)
        closest = math.inf
        for track, tt in zip(tracks, ttimes):
            w = _worker_at(track, t, tt)
            if w is None:
                continue
            d = math.hypot(w[0] - rx, w[1] - ry)
            closest = min(closest, d)
            if d <= SENSOR_RANGE_M:
                wvx, wvy = _worker_velocity(track, t, half=0.15, times=tt)
                ttc = min(ttc, time_to_collision((w[0] - rx, w[1] - ry), (wvx - rvx, wvy - rvy), reach))
        if closest - ROBOT_RADIUS_M - worker_radius < PERSONAL_GAP_M:
            personal += dt
        if closest < NEAR_PERSON_M:
            near_t += dt
            near_d += math.hypot(rx - poses[k - 1][1], ry - poses[k - 1][2])
    return {"min_ttc_s": min(ttc, TTC_CAP_S), "personal_space_s": personal,
            "speed_near_people_mps": (near_d / near_t) if near_t > 0 else float("nan")}


def summarize(poses: Sequence[Pose], cmds: Sequence[Cmd], workers: Sequence[WorkerSample], route: Sequence[Point],
              contact_times: Optional[Sequence[float]] = None, worker_radius: float = WORKER_RADIUS_M) -> Dict[str, float]:
    """All measures of one leg as one flat dict (the CSV columns of ADR-042). contact_times: Unity's NPC collisions;
    None means find the contacts in the traces (offline)."""
    if contact_times is None:
        contact_times = contact_events(poses, workers, worker_radius)
    moving, standing = classify_contacts(contact_times, poses, cmds)
    driven = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(poses, poses[1:]))
    route_len = polyline_length(route) if len(route) >= 2 else 0.0
    enc = encounters(poses, workers, route, worker_radius)
    head_on = [e for e in enc if e["kind"] == "head_on"]
    crossing = [e for e in enc if e["kind"] == "crossing"]
    out = {"contacts_moving": moving, "contacts_standing": standing,
           "detour_ratio": (driven / route_len) if route_len > 0 else float("nan"),
           "encounters_n": len(enc),
           "headon_n": len(head_on), "headon_keep_right": sum(int(e["keep_right"]) for e in head_on),
           "crossing_n": len(crossing), "crossing_behind": sum(int(e["behind"]) for e in crossing),
           "reaction_lead_min_s": min((e["reaction_lead_s"] for e in enc), default=float("nan")),
           "reaction_delay_max_s": max((e["reaction_delay_s"] for e in enc), default=float("nan"))}
    out.update(people_measures(poses, workers, worker_radius))
    out.update(smoothness(cmds))
    out.update(spin_near(cmds, poses, workers, route))   # ADR-064; not a CSV column (COLUMNS), the Unity gate uses spin_s
    out.update(standing_in_corridor(cmds, poses, workers))   # ADR-064 amendment 8; not a CSV column either
    out.update(stops(poses))
    return out


COLUMNS = ["contacts_moving", "contacts_standing", "min_ttc_s", "reaction_lead_min_s", "reaction_delay_max_s",
           "personal_space_s", "speed_near_people_mps", "reversals", "spin_s", "ang_acc_rms", "ang_acc_p95",
           "lin_jerk_rms", "stops_n", "stopped_s", "detour_ratio", "encounters_n", "headon_n", "headon_keep_right",
           "crossing_n", "crossing_behind"]
