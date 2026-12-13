"""The manoeuvre planner (ADR-044): the model of the follower, the rollout and its cost, the candidates, the choice."""
import json
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import manoeuvre_planner as mp  # noqa: E402

W = mp.DEFAULT_WEIGHTS
ROUTE = [(0.0, 0.0), (10.0, 0.0)]          # along +x; left is +y


def open_floor(_x, _y):
    return True


def aisle(half_width):
    """Free only within half_width of the x axis (the room for the robot's centre)."""
    return lambda _x, y: abs(y) <= half_width


def person(x, y, vx, vy, pid=1):
    return {"id": pid, "x": x, "y": y, "vx": vx, "vy": vy, "r": 0.15, "moving": True, "confirmed": True, "person": True}


def straight(length=6.0):
    return mp.dense_ahead((0.0, 0.0), [(length, 0.0)])


class Cost(unittest.TestCase):
    def test_a_contact_costs_more_than_any_gap_and_a_deeper_one_more(self):
        self.assertGreater(mp.safety(-0.01, False, W), mp.safety(0.0, True, W) + 100.0)
        self.assertGreater(mp.safety(-0.20, False, W), mp.safety(-0.01, False, W))

    def test_a_contact_while_moving_can_be_weighted_more(self):
        w = dict(W, hit_moving=50.0)
        self.assertEqual(mp.safety(-0.01, True, w), mp.safety(-0.01, False, w) + 50.0)
        self.assertEqual(mp.safety(0.05, True, w), mp.safety(0.05, False, w))       # only a contact

    def test_closer_costs_more_and_a_comfortable_gap_costs_nothing(self):
        gaps = [0.0, 0.05, 0.14, 0.16, 0.30, 0.39]
        costs = [mp.safety(g, True, W) for g in gaps]
        self.assertEqual(costs, sorted(costs, reverse=True))
        self.assertEqual(mp.safety(mp.COMFORT_M, True, W), 0.0)
        self.assertEqual(mp.safety(2.0, False, W), 0.0)

    def test_only_walking_people_count(self):
        standing = dict(person(1.0, 0.0, 0.0, 0.0), moving=False)
        self.assertEqual(mp.people_of([standing]), [])
        (xs, ys, reach, chance, _who), = mp.people_of([person(1.0, 2.0, -0.5, 0.0)])
        self.assertEqual(chance, 1.0)
        self.assertEqual((xs[0], ys[0]), (1.0, 2.0))
        self.assertAlmostEqual(xs[10], 1.0 - 0.5 * 10 * mp.DT_S)          # walks on at constant velocity
        self.assertEqual(len(xs), mp.STEPS + 1)
        self.assertAlmostEqual(reach, mp.CONTACT_M)

    def test_a_track_with_predicted_futures_is_one_path_per_likely_future(self):
        stood = dict(person(1.0, 2.0, 0.0, 0.0), moving=False, horizons=[0.5 * (k + 1) for k in range(12)])
        stays = [(1.0, 2.0)] * 12
        walks = [(1.0 + 0.4 * 0.5 * (k + 1), 2.0) for k in range(12)]
        stood["futures"] = [(0.6, stays), (0.35, walks), (0.05, stays)]
        paths = mp.people_of([stood])
        self.assertEqual(len(paths), 2)                                   # the 5 % future is not planned for
        self.assertAlmostEqual(paths[0][3], 0.6 / 0.95)                   # chances among the futures kept
        self.assertAlmostEqual(paths[0][3] + paths[1][3], 1.0)
        self.assertEqual(paths[0][4], paths[1][4])                        # one person
        xs, ys = paths[1][0], paths[1][1]
        self.assertAlmostEqual(xs[0], 1.0)
        self.assertAlmostEqual(xs[5], 1.0 + 0.4 * 5 * mp.DT_S, places=6)  # linear between the predicted points
        self.assertAlmostEqual(xs[-1], 1.0 + 0.4 * mp.HORIZON_S, places=6)  # and walking on beyond the last one
        aged = dict(stood, futures_age=0.2)
        self.assertAlmostEqual(mp.people_of([aged])[1][0][0], 1.0 + 0.4 * 0.2, places=6)

    def test_without_futures_the_risk_is_the_cost_of_the_smallest_gap(self):
        people = mp.people_of([person(3.0, 0.0, -0.6, 0.0), person(2.0, 1.0, 0.0, -0.3, pid=2)])
        self.assertEqual([p[4] for p in people], [0, 1])                  # two people, one future each
        for gaps in ([-0.1, 0.3], [0.2, 0.05], [1.0, 2.0]):
            self.assertAlmostEqual(mp.risk(people, gaps, [True, False], W),
                                   max(mp.safety(gaps[0], True, W), mp.safety(gaps[1], False, W)))
            self.assertAlmostEqual(mp.risk(people, gaps, [False, False], W), mp.safety(min(gaps), False, W))

    def test_a_future_counts_by_its_chance(self):
        stays = (None, None, mp.CONTACT_M, 0.25, 0)
        walks = (None, None, mp.CONTACT_M, 0.75, 0)
        other = (None, None, mp.CONTACT_M, 1.0, 1)
        hit = mp.safety(-0.05, True, W)
        self.assertAlmostEqual(mp.risk([stays, walks], [-0.05, 1.0], [True, True], W), 0.25 * hit)
        # an unlikely contact still costs far more than any comfortable gap or time lost, and a second person counts alone
        self.assertGreater(mp.risk([stays, walks], [-0.05, 1.0], [True, True], W), mp.safety(0.0, True, W) + 100.0)
        self.assertAlmostEqual(mp.risk([stays, walks, other], [1.0, 1.0, -0.05], [True] * 3, W), hit)


class FollowerModel(unittest.TestCase):
    def test_straight_ahead_it_drives_at_full_speed(self):
        d = mp.execute((0.0, 0.0, 0.0), straight())
        self.assertEqual(len(d.xs), mp.STEPS + 1)
        self.assertEqual(d.pivot_s, 0.0)
        self.assertAlmostEqual(d.ss[-1], mp.V_NOMINAL * mp.SLIP_LIN * mp.HORIZON_S, delta=0.05)
        self.assertLess(max(abs(y) for y in d.ys), 0.02)

    def test_a_path_to_the_side_costs_a_turn_on_the_spot_first(self):
        side = mp.dense_ahead((0.0, 0.0), [(0.0, 3.0)])
        d = mp.execute((0.0, 0.0, 0.0), side)
        self.assertGreater(d.pivot_s, 1.0)                      # about 90 degrees at 1 rad/s
        self.assertLess(d.ss[-1], mp.execute((0.0, 0.0, 0.0), straight()).ss[-1] - 0.3)
        self.assertLess(math.hypot(d.xs[5], d.ys[5]), 0.15)     # after 1 s it has hardly left where it stood
        self.assertGreater(d.ys[-1], 1.0)

    def test_from_rest_it_needs_time_to_get_going(self):
        moving = mp.execute((0.0, 0.0, 0.0), straight(), v_now=mp.V_NOMINAL)
        rest = mp.execute((0.0, 0.0, 0.0), straight(), v_now=0.0)
        self.assertLess(rest.ss[5], moving.ss[5])

    def test_it_stops_at_the_end_of_the_path(self):
        d = mp.execute((0.0, 0.0, 0.0), mp.dense_ahead((0.0, 0.0), [(0.5, 0.0)]))
        self.assertLess(d.ss[-1], 0.6)
        self.assertAlmostEqual(d.xs[-1], d.xs[-5], delta=0.02)


class Rollout(unittest.TestCase):
    def setUp(self):
        self.drive = mp.execute((0.0, 0.0, 0.0), straight())

    def test_a_person_walking_at_the_robot_is_a_contact_while_it_moves(self):
        gap, moving, _s = mp.rollout(self.drive, mp.people_of([person(3.0, 0.0, -0.6, 0.0)]), 1.0)
        self.assertLess(gap, 0.0)
        self.assertTrue(moving)

    def test_standing_still_the_same_person_still_walks_into_it(self):
        gap, moving, s = mp.rollout(self.drive, mp.people_of([person(3.0, 0.0, -0.6, 0.0)]), 0.0)
        self.assertLess(gap, 0.0)
        self.assertFalse(moving)
        self.assertEqual(s, 0.0)

    def test_a_station_stops_the_robot_there(self):
        _gap, _m, s = mp.rollout(self.drive, [], 1.0, s_stop=0.6)
        self.assertAlmostEqual(s, 0.6, delta=0.06)

    def test_a_person_crossing_far_ahead_is_let_through_by_waiting_before_their_line(self):
        # crosses the route 1.5 m ahead in about 5 s: full speed meets them there, waiting short of it does not
        people = mp.people_of([person(1.5, -2.5, 0.0, 0.5)])
        full, _m, _s = mp.rollout(self.drive, people, 1.0)
        waits, _m, _s = mp.rollout(self.drive, people, 1.0, s_stop=0.6)
        self.assertLess(full, 0.0)
        self.assertGreater(waits, mp.NEED_M)
        best = mp.best_profile(self.drive, people, mp.V_NOMINAL, W)
        self.assertGreaterEqual(best.gap, mp.NEED_M)

    def test_nobody_about_means_full_speed_at_no_cost(self):
        best = mp.best_profile(self.drive, [], mp.V_NOMINAL, W)
        self.assertEqual((best.v, best.cost), (mp.V_NOMINAL, 0.0))


class FollowerSpeed(unittest.TestCase):
    def test_no_walking_person_no_limit(self):
        v, gap = mp.speed_along((0.0, 0.0, 0.0), 0.2, [], ROUTE)
        self.assertEqual((v, gap), (0.2, math.inf))

    def test_it_never_exceeds_the_cap_it_was_given(self):
        for tracks in ([person(4.0, 2.0, 0.0, -0.4)], [person(3.0, 0.3, -0.5, 0.0)], [person(1.5, -2.5, 0.0, 0.5)]):
            v, _gap = mp.speed_along((0.0, 0.0, 0.0), 0.15, tracks, ROUTE)
            self.assertLessEqual(v, 0.15 + 1e-9)

    def test_it_slows_or_waits_for_a_person_crossing_ahead(self):
        v, gap = mp.speed_along((0.0, 0.0, 0.0), mp.V_NOMINAL, [person(1.5, -2.5, 0.0, 0.5)], ROUTE)
        self.assertLess(v, mp.V_NOMINAL)
        self.assertGreaterEqual(gap, 0.0)

    def test_a_weight_table_may_name_only_what_it_changes(self):
        tracks = [person(1.5, -2.5, 0.0, 0.5)]
        v, gap = mp.speed_along((0.0, 0.0, 0.0), mp.V_NOMINAL, tracks, ROUTE, {"hit_moving": 0.0})
        self.assertEqual((v, gap), mp.speed_along((0.0, 0.0, 0.0), mp.V_NOMINAL, tracks, ROUTE))

    def test_the_momentary_path_speed_is_not_taken_for_the_speed_of_the_whole_manoeuvre(self):
        # the follower is slow for a moment (a bend): the rollout still models the path at the top speed it is given
        tracks = [person(6.0, 0.3, -0.3, 0.0)]
        v, _gap = mp.speed_along((0.0, 0.0, 0.0), 0.10, tracks, ROUTE, v_top=mp.V_NOMINAL)
        self.assertLessEqual(v, 0.10 + 1e-9)

    def test_driving_off_after_a_stop_needs_a_clear_gain(self):
        # a person passing where going on is only slightly better than standing: a stopped robot stays stopped
        tracks = [person(1.5, -2.5, 0.0, 0.5)]
        costs = {}
        for stopped in (False, True):
            drive = mp.execute((0.0, 0.0, 0.0), straight(), 0.0 if stopped else mp.V_NOMINAL)
            costs[stopped] = mp.best_profile(drive, mp.people_of(tracks), mp.V_NOMINAL, W, stopped=stopped).cost
        self.assertGreaterEqual(costs[True], costs[False])


class Candidates(unittest.TestCase):
    def test_a_lane_reaches_its_offset_on_an_open_floor_and_starts_at_the_robot(self):
        pts = mp.resample(ROUTE)
        c = mp.lane_candidate(pts, (1.0, 0.0), 1.0, 0.0, -0.6, open_floor)
        self.assertEqual(c.path[0], (1.0, 0.0))
        self.assertAlmostEqual(min(p[1] for p in c.path), -0.6, delta=0.01)
        self.assertAlmostEqual(c.path[-1][0], 10.0)                     # and it leads back to the route
        self.assertAlmostEqual(c.path[len(c.path) // 2 + 30][1], 0.0, delta=0.01)

    def test_a_lane_goes_no_further_than_the_aisle_allows(self):
        pts = mp.resample(ROUTE)
        c = mp.lane_candidate(pts, (1.0, 0.0), 1.0, 0.0, 1.0, aisle(0.3))
        self.assertLessEqual(max(p[1] for p in c.path), 0.3)
        self.assertGreater(max(p[1] for p in c.path), 0.15)

    def test_no_bend_of_a_lane_is_a_corner_to_the_follower(self):
        pts = mp.resample(ROUTE)
        for d in (0.2, -0.6, 1.2):
            c = mp.lane_candidate(pts, (1.0, 0.0), 1.0, 0.0, d, open_floor)
            self.assertEqual(mp.corners_of(c.dense[1:]), [], d)

    def test_a_lane_laid_while_the_robot_moves_aside_continues_that_move(self):
        pts = mp.resample(ROUTE)
        # the robot is 0.3 m to the right already and heads 35 degrees to the right of the route
        slope = mp.heading_slope(pts, 2.0, math.radians(-35.0))
        self.assertAlmostEqual(slope, -math.tan(math.radians(35.0)), places=6)
        over = mp.lane_candidate(pts, (2.0, -0.3), 2.0, -0.3, -0.8, open_floor)
        on = mp.lane_candidate(pts, (2.0, -0.3), 2.0, -0.3, -0.8, open_floor, slope=slope)
        self.assertLess(on.path[2][1], over.path[2][1] - 0.03)      # 0.2 m on it is further aside than a fresh start
        self.assertAlmostEqual(min(p[1] for p in on.path), -0.8, delta=0.06)   # and still ends on the lane
        first = math.degrees(math.atan2(on.path[2][1] - on.path[1][1], on.path[2][0] - on.path[1][0]))
        self.assertLess(abs(first + 35.0), 12.0)                     # it begins along the robot's heading
        self.assertLess(mp.execute((2.0, -0.3, math.radians(-35.0)), on.dense).pivot_s, 0.3)

    def test_the_way_back_to_the_route_is_a_lane_with_no_offset(self):
        pts = mp.resample(ROUTE)
        c = mp.lane_candidate(pts, (2.0, -0.5), 2.0, -0.5, 0.0, open_floor)
        self.assertEqual(c.path[0], (2.0, -0.5))
        self.assertLess(abs(c.path[20][1]), 0.02)

    def test_a_place_to_wait_is_free_reachable_and_off_the_persons_line(self):
        pts = mp.resample(ROUTE)
        people = mp.people_of([person(4.0, 0.0, -0.6, 0.0)])            # walks down the route at the robot
        found = mp.wait_candidates(pts, (1.0, 0.0), 1.0, people, aisle(1.2))
        self.assertTrue(found)
        for c in found:
            self.assertLessEqual(abs(c.q[1]), 1.2)
            self.assertGreaterEqual(abs(c.q[1]), mp.CONTACT_M + mp.WAIT_CLEAR_M - 1e-6)
            self.assertEqual(c.path[0], (1.0, 0.0))
            self.assertEqual(c.path[1], c.q)

    def test_no_place_to_wait_in_an_aisle_too_narrow_to_stand_aside(self):
        pts = mp.resample(ROUTE)
        people = mp.people_of([person(4.0, 0.0, -0.6, 0.0)])
        self.assertEqual(mp.wait_candidates(pts, (1.0, 0.0), 1.0, people, aisle(0.3)), [])


class Choice(unittest.TestCase):
    def test_with_nobody_about_it_follows_the_route(self):
        m = mp.ManoeuvrePlanner()
        self.assertFalse(m.update(ROUTE, (1.0, 0.0, 0.0), [], open_floor))
        self.assertFalse(m.active)
        self.assertEqual(m.apply(ROUTE, open_floor), ROUTE)

    def test_a_person_walking_the_same_way_far_ahead_changes_nothing(self):
        m = mp.ManoeuvrePlanner()
        self.assertFalse(m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.0, 0.0, 0.6, 0.0)], open_floor))
        self.assertFalse(m.active)

    def test_an_oncoming_person_seen_early_is_passed_at_a_distance(self):
        m = mp.ManoeuvrePlanner()
        self.assertTrue(m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, 0.0, -0.4, 0.0)], open_floor))
        self.assertTrue(m.active)
        self.assertGreaterEqual(m.gap, mp.NEED_M)
        path = m.apply(ROUTE, open_floor)
        self.assertEqual(path[0], (1.0, 0.0))
        self.assertGreater(max(abs(p[1]) for p in path), 0.3)

    def test_the_decision_record_holds_each_cost_by_term(self):
        """ADR-064: every scan with people records the committed, the chosen and each side's cheapest candidate; the
        terms add up to the cost the choice was made on. With nobody about there is no record."""
        m = mp.ManoeuvrePlanner()
        m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, 0.0, -0.4, 0.0)], open_floor)
        rec = m.decision
        self.assertTrue(rec["changed"])
        self.assertEqual(rec["best"]["d"], round(m.d, 2))
        for brief in (rec["mine"], rec["best"], rec["left"], rec["right"]):
            self.assertAlmostEqual(sum(brief["terms"].values()), brief["cost"], places=2)
        self.assertGreater(rec["left"]["d"], 0.0)
        self.assertLess(rec["right"]["d"], 0.0)
        json.dumps(rec)                                   # one log line per scan
        m.update(ROUTE, (1.0, 0.0, 0.0), [], open_floor)
        self.assertTrue(m.decision is None or not m.active)

    def test_with_equal_room_it_keeps_right(self):
        m = mp.ManoeuvrePlanner()
        m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, 0.0, -0.4, 0.0)], open_floor)
        self.assertLess(m.d, 0.0)

    def test_it_passes_on_the_left_when_the_person_walks_on_its_right(self):
        m = mp.ManoeuvrePlanner()
        m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, -0.5, -0.4, 0.0)], aisle(0.8))
        self.assertGreater(m.d, 0.0)

    def test_a_small_change_of_the_estimate_does_not_change_the_side(self):
        m = mp.ManoeuvrePlanner()
        m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, 0.0, -0.4, 0.0)], open_floor)
        kind, side = m.kind, math.copysign(1.0, m.d)
        changes = 0
        for k, (dy, dvy) in enumerate(((0.03, 0.02), (-0.03, -0.02), (0.02, -0.03), (-0.02, 0.03))):
            x = 4.5 - 0.4 * 0.2 * (k + 1)
            changes += m.update(ROUTE, (1.0, 0.0, 0.0), [person(x, dy, -0.4, dvy)], open_floor)
            self.assertEqual((m.kind, math.copysign(1.0, m.d)), (kind, side))     # the same side, whatever the size
            self.assertGreaterEqual(m.gap, mp.NEED_M)
        self.assertLessEqual(changes, 1)        # the lane may be made wider once, it is not laid again every scan

    def test_when_the_person_has_passed_it_goes_back_to_the_route(self):
        m = mp.ManoeuvrePlanner()
        m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, 0.0, -0.4, 0.0)], open_floor)
        d = m.d
        self.assertTrue(m.update(ROUTE, (3.0, d, 0.0), [], open_floor))       # nobody walking any more
        self.assertEqual((m.kind, m.d), ("lane", 0.0))
        path = m.apply(ROUTE, open_floor)
        self.assertEqual(path[0], (3.0, d))
        self.assertAlmostEqual(path[-1][0], 10.0)
        self.assertFalse(m.update(ROUTE, (5.0, 0.01, 0.0), [], open_floor))   # back on it
        self.assertFalse(m.active)

    def test_a_person_who_stands_beside_the_route_is_given_room_where_there_is_some(self):
        stood = dict(person(3.0, 0.55, 0.0, 0.0), moving=False)             # 0.14 m of gap if the robot drives on
        self.assertAlmostEqual(mp.passing_gap(mp.resample(ROUTE), mp.standing_of([stood], (1.0, 0.0), 5.0)),
                               0.55 - mp.CONTACT_M, places=6)
        m = mp.ManoeuvrePlanner()
        self.assertTrue(m.update(ROUTE, (1.0, 0.0, 0.0), [stood], open_floor))
        self.assertEqual(m.kind, "lane")
        self.assertLess(m.d, 0.0)                                           # away from them
        self.assertGreaterEqual(m.gap, 0.3)

    def test_where_there_is_no_room_it_passes_a_person_who_stands_as_the_route_does_and_never_waits(self):
        stood = dict(person(3.0, 0.55, 0.0, 0.0), moving=False)
        m = mp.ManoeuvrePlanner()
        self.assertFalse(m.update(ROUTE, (1.0, 0.0, 0.0), [stood], aisle(0.02)))
        self.assertFalse(m.active)
        # the follower's speed is not held back by a person who stands: only the fields and the people limit are
        self.assertEqual(mp.speed_along((1.0, 0.0, 0.0), mp.V_NOMINAL, [stood], ROUTE), (mp.V_NOMINAL, math.inf))

    def test_a_person_who_stands_far_away_or_never_walked_changes_nothing(self):
        far = dict(person(8.0, 0.5, 0.0, 0.0), moving=False)
        box = dict(person(3.0, 0.5, 0.0, 0.0), moving=False, person=False)
        m = mp.ManoeuvrePlanner()
        self.assertFalse(m.update(ROUTE, (1.0, 0.0, 0.0), [far, box], open_floor))
        self.assertFalse(m.active)

    def test_reset_forgets_the_manoeuvre_and_keeps_the_weights(self):
        m = mp.ManoeuvrePlanner({"left": 9.0})
        m.update(ROUTE, (1.0, 0.0, 0.0), [person(4.5, 0.0, -0.4, 0.0)], open_floor)
        m.reset()
        self.assertFalse(m.active)
        self.assertEqual(m.w["left"], 9.0)
        self.assertEqual(m.w["hit"], W["hit"])

    def test_nothing_here_knows_a_map_or_a_scenario(self):
        with open(mp.__file__.replace(".pyc", ".py")) as f:
            src = f.read()
        for word in ("S-0", "S-1", "warehouse_map", "scenarios.yaml"):
            self.assertNotIn(word, src)


class Wiring(unittest.TestCase):
    """ADR-044: one parameter, /nav/interaction, read by both nodes and set by the launch files; `rules` by default."""

    HERE = os.path.dirname(os.path.abspath(__file__))

    def _read(self, *parts):
        with open(os.path.normpath(os.path.join(self.HERE, "..", *parts))) as f:
            return f.read()

    def test_both_nodes_read_the_same_parameter_with_rules_as_the_default(self):
        for script in ("planner_node.py", "path_follower.py"):
            self.assertIn('rospy.get_param("/nav/interaction", "rules")', self._read("scripts", script), script)

    def test_every_launch_file_passes_the_argument_and_defaults_to_rules(self):
        import xml.etree.ElementTree as ET
        for parts in (("launch", "navigation.launch"), ("launch", "navigation_dstar.launch")):
            root = ET.fromstring(self._read(*parts))
            args = {a.get("name"): a.get("default") for a in root.findall("arg")}
            self.assertEqual(args.get("interaction"), "rules", parts)
            params = {p.get("name"): p.get("value") for p in root.findall("param")}
            self.assertEqual(params.get("/nav/interaction"), "$(arg interaction)", parts)
        for name, nav in (("bringup.launch", "navigation.launch"), ("bringup_dstar.launch", "navigation_dstar.launch")):
            root = ET.fromstring(self._read("..", "warehouse_bringup", "launch", name))
            args = {a.get("name"): a.get("default") for a in root.findall("arg")}
            self.assertEqual(args.get("interaction"), "rules", name)
            inc, = [i for i in root.findall("include") if (i.get("file") or "").endswith("/" + nav)]
            passed = {a.get("name"): a.get("value") for a in inc.findall("arg")}
            self.assertEqual(passed.get("interaction"), "$(arg interaction)", name)

    def test_the_speed_layer_keeps_the_rules_unless_asked(self):
        import motion_control as mc
        self.assertFalse(mc.SpeedLayer().manoeuvre)
        self.assertTrue(mc.SpeedLayer("manoeuvre").manoeuvre)
        tracks = [person(1.5, -2.5, 0.0, 0.5)]
        for layer in (mc.SpeedLayer(), mc.SpeedLayer("manoeuvre")):
            v, _w, _hold, hard = layer.limit((0.0, 0.0, 0.0), 0.26, 0.0, tracks, math.inf, 0.26, ROUTE)
            self.assertLess(v, 0.26)                 # both slow or wait for the person crossing ahead
            self.assertFalse(hard)
        # the protective field stops the robot in either mode
        for layer in (mc.SpeedLayer(), mc.SpeedLayer("manoeuvre")):
            v, _w, hold, hard = layer.limit((0.0, 0.0, 0.0), 0.26, 0.0, tracks, 0.05, 0.26, ROUTE)
            self.assertEqual((v, hard), (0.0, True))
            self.assertIn("obstacle", hold)

if __name__ == "__main__":
    unittest.main()
