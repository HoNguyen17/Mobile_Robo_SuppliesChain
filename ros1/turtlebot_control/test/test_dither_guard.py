#!/usr/bin/env python3
"""Dither guard (development candidate, off by default): detection, the B2 block and its escape conditions."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import dither_guard as dg  # noqa: E402
import planner_core as pc  # noqa: E402


def dither(g, t0=0.0, n=4, dt=2.0, dist=5.0, why=dg.BLOCKED):
    for k in range(n):
        g.on_switch(t0 + k * dt, why, dist)


class Detection(unittest.TestCase):
    def test_off_by_default(self):
        self.assertIsNone(pc.DITHER_GUARD)

    def test_four_switches_without_progress_detect(self):
        g = dg.DitherGuard("B2")
        dither(g, n=3)
        self.assertFalse(g.active(4.0))
        g.on_switch(6.0, dg.BETTER, 4.8)
        self.assertTrue(g.active(6.1))
        self.assertEqual(g.detections, 1)
        self.assertEqual(g.first_t, 6.0)

    def test_progress_is_not_dithering(self):
        g = dg.DitherGuard("B2")
        for k, d in enumerate((5.0, 4.6, 4.3, 4.0)):
            g.on_switch(2.0 * k, dg.BETTER, d)
        self.assertFalse(g.active(6.1))
        self.assertEqual(g.detections, 0)

    def test_switches_spread_beyond_the_window_are_not_dithering(self):
        g = dg.DitherGuard("B2")
        dither(g, n=4, dt=4.0)   # 0, 4, 8, 12 s: never 4 within 10 s
        self.assertEqual(g.detections, 0)

    def test_hold_ends_after_hold_s(self):
        g = dg.DitherGuard("B2")
        dither(g)
        self.assertTrue(g.active(6.0 + dg.HOLD_S - 0.01))
        self.assertFalse(g.active(6.0 + dg.HOLD_S + 0.01))

    def test_goal_resets(self):
        g = dg.DitherGuard("B2")
        dither(g)
        g.on_switch(7.0, dg.GOAL, 9.0)
        self.assertFalse(g.active(7.1))

    def test_observes_without_a_mode(self):
        g = dg.DitherGuard(None)
        dither(g)
        self.assertEqual(g.detections, 1)
        self.assertEqual(g.filter(6.5, True, dg.BETTER), (True, dg.BETTER))
        self.assertFalse(g.gates_soft)

    def test_unknown_mode(self):
        with self.assertRaises(ValueError):
            dg.DitherGuard("B4")


class Block(unittest.TestCase):
    def test_cheaper_switch_held_while_active(self):
        g = dg.DitherGuard("B2")
        dither(g)
        self.assertEqual(g.filter(7.0, True, dg.BETTER), (False, dg.HELD))
        self.assertEqual(g.filter(7.0, True, dg.PERSON), (False, dg.HELD))
        self.assertEqual(g.held, 2)

    def test_blocked_switch_always_taken(self):   # escape: the current path became blocked or unsafe
        g = dg.DitherGuard("B3")
        dither(g)
        self.assertEqual(g.filter(7.0, True, dg.BLOCKED), (True, dg.BLOCKED))

    def test_not_held_once_expired(self):
        g = dg.DitherGuard("B2")
        dither(g)
        self.assertEqual(g.filter(6.0 + dg.HOLD_S + 0.1, True, dg.BETTER), (True, dg.BETTER))

    def test_b1_does_not_block(self):
        g = dg.DitherGuard("B1")
        dither(g)
        self.assertEqual(g.filter(7.0, True, dg.BETTER), (True, dg.BETTER))
        self.assertTrue(g.gates_soft)

    def test_kept_is_unchanged(self):
        g = dg.DitherGuard("B2")
        dither(g)
        self.assertEqual(g.filter(7.0, False, "kept"), (False, "kept"))

    def test_active_time(self):
        g = dg.DitherGuard("B2")
        dither(g)            # detected at 6.0: active until 14.0
        for k in range(30, 101):
            g.tick(k * 0.2)  # 6..20 s, after the detection
        self.assertAlmostEqual(g.active_s, dg.HOLD_S, places=6)


class Semantics(unittest.TestCase):
    """The candidate (dg.SELECTED: B3, 3 switches in 10 s, under 0.5 m progress, a capped 40 s cycle) with
    replan_policy.decide's own reasons: what is held, what always passes, how the hold ends."""

    def setUp(self):
        import replan_policy as rp
        self.rp = rp
        self.g = dg.DitherGuard("B3", **dg.SELECTED)
        dither(self.g, n=3)            # switches at 0, 2, 4 s, no progress: detected at 4 s, active until 44 s

    def step(self, t, reason, cur, new, last_switch=-100.0, new_person=False, wait=False):
        """One planner decision as the harness and planner_node make it: decide, the guard's filter, on_switch."""
        sw, why = self.rp.decide(reason, cur, new, t, last_switch, new_person, wait)
        sw, why = self.g.filter(t, sw, why)
        if sw:
            self.g.on_switch(t, why, 5.0)
        return sw, why

    def test_selected_variant_detects_at_the_third_switch(self):
        self.assertTrue(self.g.active(4.1))
        self.assertEqual(self.g.detections, 1)

    def test_cheaper_path_held(self):
        self.assertEqual(self.step(10.0, "check", 100.0, 50.0), (False, dg.HELD))

    def test_person_cleared_cheaper_path_held(self):
        self.assertEqual(self.step(10.0, "check", 100.0, 50.0, new_person=True), (False, dg.HELD))

    def test_current_path_crossing_a_lethal_cell_switches_at_once(self):   # path_cost None: blocked
        self.assertEqual(self.step(10.0, "check", None, 50.0), (True, dg.BLOCKED))

    def test_follower_or_recovery_replan_switches_at_once(self):   # ticket REPLAN / recovery REPLAN: reason BLOCKED
        self.assertEqual(self.step(10.0, self.rp.BLOCKED, 100.0, 120.0), (True, dg.BLOCKED))

    def test_new_goal_switches_and_ends_the_hold(self):
        self.assertEqual(self.step(10.0, self.rp.GOAL, None, 50.0), (True, dg.GOAL))
        self.assertFalse(self.g.active(10.1))
        self.assertEqual(self.step(11.0, "check", 100.0, 50.0), (True, dg.BETTER))

    def test_waiting_for_a_standing_person_is_unchanged(self):
        self.assertEqual(self.step(10.0, "check", None, 50.0, wait=True), (False, self.rp.WAIT))

    def test_no_path_found_is_unchanged(self):
        self.assertEqual(self.step(10.0, "check", 100.0, None), (False, self.rp.KEPT))

    def test_held_switches_do_not_extend_the_hold(self):   # only taken switches count towards a detection
        for t in range(10, 44, 2):
            self.step(float(t), "check", 100.0, 50.0)
        self.assertFalse(self.g.active(44.01))
        self.assertEqual(self.step(44.1, "check", 100.0, 50.0), (True, dg.BETTER))

    def test_uncapped_development_arms_extend_from_the_last_detection(self):   # the 2026-12-25 bench arms only
        g = dg.DitherGuard("B3", min_switches=3, hold_s=40.0, capped=False)
        dither(g, n=3)
        for t in (30.0, 32.0, 34.0):           # three more blocked switches without progress
            g.on_switch(t, dg.BLOCKED, 5.0)
        self.assertTrue(g.active(73.9))        # 34 + 40
        self.assertFalse(g.active(74.01))
        self.assertEqual(g.detections, 1)      # one onset: it never went inactive


class Capped(unittest.TestCase):
    """The candidate's capped cycle (reviewer, 2026-12-25): at most HOLD_S from its onset, never extended; a new cycle
    only after 0.5 m of progress or a new goal; escapes unchanged."""

    def setUp(self):
        import replan_policy as rp
        self.rp = rp
        self.g = dg.DitherGuard("B3", **dg.SELECTED)
        dither(self.g, n=3)            # onset at 4 s: the cycle ends at 44 s whatever happens in it

    def step(self, t, reason, cur, new, dist=5.0, new_person=False, wait=False):
        sw, why = self.rp.decide(reason, cur, new, t, -100.0, new_person, wait)
        sw, why = self.g.filter(t, sw, why)
        if sw:
            self.g.on_switch(t, why, dist)
        return sw, why

    def test_selected_is_capped_and_module_default_is_not(self):
        self.assertTrue(self.g.capped)
        self.assertFalse(dg.DitherGuard("B3").capped)

    def test_continuous_dithering_does_not_extend_the_cycle(self):
        for t in range(6, 60, 2):              # blocked switches every 2 s without progress, through and past 44 s
            self.step(float(t), "check", None, 50.0)
            if t < 44:
                self.assertTrue(self.g.active(t + 0.01))
        self.assertFalse(self.g.active(44.01))
        self.assertEqual(self.step(60.0, "check", 100.0, 50.0), (True, dg.BETTER))   # cheaper path taken again
        self.assertEqual(self.g.detections, 1)
        self.assertGreater(self.g.record()["suppressed"], 0)

    def test_repeated_detections_after_the_cycle_need_progress(self):
        for t in (50.0, 52.0, 54.0):           # dithering again, no progress: suppressed, no new cycle
            self.step(t, "check", None, 50.0)
        self.assertFalse(self.g.active(54.01))
        self.assertEqual(self.g.suppressed, 1)
        self.step(60.0, "check", None, 50.0, dist=4.4)   # 0.6 m closer than at the onset: re-armed
        self.assertTrue(self.g.armed)
        for t in (75.0, 77.0, 79.0):           # dithering again at the new distance: a new cycle
            self.step(t, "check", None, 50.0, dist=4.4)
        self.assertTrue(self.g.active(79.01))
        self.assertFalse(self.g.active(119.01))
        self.assertEqual(self.g.detections, 2)

    def test_progress_during_the_cycle_does_not_extend_it(self):
        self.step(20.0, "check", None, 50.0, dist=3.0)   # 2 m of progress inside the cycle: re-arms, end unchanged
        self.assertTrue(self.g.armed)
        self.assertFalse(self.g.active(44.01))

    def test_blocked_path_switches_at_once_inside_and_after_the_cycle(self):
        self.assertEqual(self.step(10.0, "check", None, 50.0), (True, dg.BLOCKED))
        self.assertEqual(self.step(50.0, "check", None, 50.0), (True, dg.BLOCKED))

    def test_recovery_replan_is_taken_and_neither_extends_nor_rearms(self):
        for t in (30.0, 32.0, 34.0):           # recovery asks for replans (reason BLOCKED) inside the cycle
            self.assertEqual(self.step(t, self.rp.BLOCKED, 100.0, 120.0), (True, dg.BLOCKED))
        self.assertFalse(self.g.active(44.01))
        for t in (50.0, 52.0, 54.0):           # and after it, without progress
            self.assertEqual(self.step(t, self.rp.BLOCKED, 100.0, 120.0), (True, dg.BLOCKED))
        self.assertFalse(self.g.active(54.01))
        self.assertFalse(self.g.armed)

    def test_goal_change_ends_the_cycle_and_rearms(self):
        self.assertEqual(self.step(10.0, self.rp.GOAL, None, 50.0), (True, dg.GOAL))
        self.assertFalse(self.g.active(10.01))
        self.assertTrue(self.g.armed)
        dither(self.g, t0=20.0, n=3)           # the next leg dithers: a new cycle at once
        self.assertTrue(self.g.active(24.01))
        self.assertFalse(self.g.active(64.01))

    def test_held_time_per_leg_without_progress_is_at_most_one_cycle(self):
        held_until = None
        for t in range(6, 400, 2):             # a long leg, dithering throughout, never closer to the goal
            if self.step(float(t), "check", 100.0, 50.0)[1] == dg.HELD:
                held_until = t
            self.step(t + 0.5, "check", None, 50.0)
        self.assertLess(held_until, 44.0)


class LazyDroppedRings(unittest.TestCase):
    """planner_core.CostView builds the dropped rings when their layer first holds a cell: the costs and the changed
    cells of every sync equal those of rings built at once (the view before the change)."""

    def test_same_costs_and_changes_as_eager_rings(self):
        from grid_planner import Grid, InflatedMaps
        data = bytearray(40 * 30)
        for x in range(10, 30):
            data[15 * 40 + x] = 100                    # a wall across the middle
        maps = InflatedMaps(Grid(bytes(data), 40, 30, 0.05))
        saved = pc.DROPPED_SOFT
        pc.DROPPED_SOFT = True
        try:
            lazy, eager = pc.CostView(maps, 0.15), pc.CostView(maps, 0.15)
            eager.soft = [(n, inc if inc is not None else eager._empty_inflation(r), w, r)
                          for n, inc, w, r in eager.soft]
            self.assertTrue(any(inc is None for _n, inc, _w, _r in lazy.soft))
            steps = [{}, {"predicted": [(5, 5)]}, {"dropped": [(20, 20), (21, 20)], "predicted": [(5, 5)]},
                     {"dropped": []}, {"dropped": [(8, 25)]}, {}]
            for layers in steps:
                a = lazy.sync(frozenset({(3, 3)}), layers)
                b = eager.sync(frozenset({(3, 3)}), layers)
                self.assertEqual(sorted(a), sorted(b))
                self.assertEqual(lazy.cost, eager.cost)
                self.assertEqual(lazy.softmask, eager.softmask)
        finally:
            pc.DROPPED_SOFT = saved

    def test_off_builds_no_dropped_ring(self):
        from grid_planner import Grid, InflatedMaps
        v = pc.CostView(InflatedMaps(Grid(bytes(20 * 20), 20, 20, 0.05)), 0.15)
        self.assertEqual([n for n, _i, _w, _r in v.soft], ["predicted"] * 4)


class NodeSource(unittest.TestCase):
    """planner_node wires the guard as the harness does, off unless ~dither_guard is set; every launch passes it off."""

    def setUp(self):
        here = os.path.dirname(os.path.abspath(__file__))
        self.ros1 = os.path.join(here, "..", "..")
        with open(os.path.join(here, "..", "scripts", "planner_node.py"), encoding="utf-8") as f:
            self.src = f.read()

    def test_off_unless_the_parameter_is_set(self):
        self.assertIn('rospy.get_param("~dither_guard", "") or None', self.src)

    def test_selected_values_are_the_node_defaults(self):
        self.assertEqual(dg.SELECTED, {"window_s": 10.0, "min_switches": 3, "max_progress_m": 0.5, "hold_s": 40.0,
                                       "capped": True})
        for p in ("window_s", "min_switches", "max_progress_m", "hold_s", "capped"):
            self.assertIn('"~dither_%s", sel["%s"]' % (p, p), self.src)

    def test_filter_follows_decide_and_only_taken_switches_count(self):
        i = self.src.index("switch, why = rp.decide(")
        j = self.src.index("switch, why = self.guard.filter(now, switch, why, freed)")
        k = self.src.index("self.guard.on_switch(now, why,")
        self.assertLess(i, j)
        self.assertLess(j, k)
        self.assertIn("if switch:\n            self.guard.on_switch", self.src)

    def test_soft_layer_only_while_active(self):
        self.assertIn("not guard.gates_soft or guard.active(t_scan)", self.src)
        self.assertIn("world.people_layers((robot[0], robot[1]), robot[2]), lay)", self.src)

    def test_every_launch_passes_it_off(self):
        import xml.etree.ElementTree as ET
        for rel in ("turtlebot_control/launch/navigation.launch", "turtlebot_control/launch/navigation_dstar.launch",
                    "warehouse_bringup/launch/bringup.launch", "warehouse_bringup/launch/bringup_dstar.launch"):
            root = ET.parse(os.path.join(self.ros1, rel)).getroot()
            args = {a.get("name"): a.get("default") for a in root.findall("arg")}
            self.assertEqual(args.get("dither_guard"), "", rel)

    def test_b3f_evidence_is_taken_around_the_world_update(self):
        i = self.src.index("mem_before, last_t_before = (dict(world.memory), world.last_t) if guard.releases")
        j = self.src.index("world.update(t_scan, lidar_xy")
        k = self.src.index("guard.on_scan(t_scan, freed_now, world.memory)")
        m = self.src.index("dropped.update(world, t_scan, lidar_xy")
        self.assertLess(m, k)
        self.assertLess(i, j)
        self.assertLess(j, k)

    def test_b3f_path_test_is_the_blocked_test(self):
        self.assertIn("freed = bool(pts) and path_blocked_ahead(corners, pts, start, radius, LIDAR_RANGE_M)", self.src)
        self.assertIn("max(0.05, stats.radius - 0.02)", self.src)


import math  # noqa: E402
import world_model as wm  # noqa: E402

RES, W, H = 0.05, 80, 80
N_BEAMS = 360
INC = 2 * math.pi / N_BEAMS


def ranges_with(r_default, beam=None, r_beam=None):
    """A full-circle scan from the origin, every beam r_default (inf: no return); beam k at r_beam."""
    rs = [r_default] * N_BEAMS
    if beam is not None:
        rs[beam] = r_beam
    return rs


class B3FRelease(unittest.TestCase):
    """B3F: B3 plus one escape: a held BETTER switch whose new path passes a freed cell is taken (FREED)."""

    def active_guard(self, mode="B3F"):
        g = dg.DitherGuard(mode, **dg.SELECTED)
        dither(g, 0.0, n=3, dt=2.0, dist=5.0)    # onset at 4 s, active until 44 s
        self.assertTrue(g.active(5.0))
        return g

    def test_mode_exists_and_is_b3_otherwise(self):
        g = dg.DitherGuard("B3F")
        self.assertTrue(g.blocks)
        self.assertTrue(g.gates_soft)
        self.assertTrue(g.releases)
        self.assertFalse(dg.DitherGuard("B3").releases)
        self.assertIsNone(pc.DITHER_GUARD)

    def test_better_on_a_freed_path_is_taken(self):
        g = self.active_guard()
        g.on_scan(5.0, {(10, 10)}, {})
        self.assertEqual(g.filter(6.0, True, dg.BETTER, True), (True, dg.FREED))
        self.assertEqual((g.released, g.held), (1, 0))
        self.assertEqual(g.record()["released"], 1)

    def test_better_off_the_freed_cells_is_held(self):
        g = self.active_guard()
        g.on_scan(5.0, {(10, 10)}, {})
        self.assertEqual(g.filter(6.0, True, dg.BETTER, False), (False, dg.HELD))

    def test_no_freed_cell_no_release(self):
        g = self.active_guard()
        self.assertEqual(g.filter(6.0, True, dg.BETTER, True), (False, dg.HELD))

    def test_person_switch_is_not_released(self):
        g = self.active_guard()
        g.on_scan(5.0, {(10, 10)}, {})
        self.assertEqual(g.filter(6.0, True, dg.PERSON, True), (False, dg.HELD))

    def test_b3_ignores_the_evidence(self):
        g = self.active_guard("B3")
        g.on_scan(5.0, {(10, 10)}, {})
        self.assertEqual(g.freed, set())
        self.assertEqual(g.filter(6.0, True, dg.BETTER, True), (False, dg.HELD))
        self.assertNotIn("released", g.record())

    def test_cell_back_in_memory_is_no_longer_freed(self):
        g = self.active_guard()
        g.on_scan(5.0, {(10, 10)}, {})
        g.on_scan(5.2, set(), {(10, 10): 5.2})
        self.assertEqual(g.freed, set())
        self.assertEqual(g.filter(6.0, True, dg.BETTER, True), (False, dg.HELD))

    def test_freed_cells_are_forgotten_when_the_cycle_ends(self):
        g = self.active_guard()
        g.on_scan(5.0, {(10, 10)}, {})
        g.on_scan(44.2, set(), {})               # the capped cycle ended at 44 s
        self.assertEqual(g.freed, set())

    def test_nothing_is_collected_outside_a_cycle(self):
        g = dg.DitherGuard("B3F", **dg.SELECTED)
        g.on_scan(1.0, {(10, 10)}, {})
        self.assertEqual(g.freed, set())

    def test_blocked_and_goal_unchanged(self):
        g = self.active_guard()
        self.assertEqual(g.filter(6.0, True, dg.BLOCKED, False), (True, dg.BLOCKED))
        self.assertEqual(g.filter(6.0, True, dg.GOAL, False), (True, dg.GOAL))

    def test_same_as_b3_without_evidence(self):
        seq = [(0.0, dg.BLOCKED, 5.0), (2.0, dg.BLOCKED, 5.0), (4.0, dg.BLOCKED, 5.0), (6.0, dg.BETTER, 5.0),
               (9.0, dg.PERSON, 5.0), (20.0, dg.BETTER, 4.9), (45.0, dg.BETTER, 4.8), (46.0, dg.BLOCKED, 4.8)]
        outs = []
        for mode in ("B3", "B3F"):
            g, out = dg.DitherGuard(mode, **dg.SELECTED), []
            for t, why, d in seq:
                g.on_scan(t, set(), {})
                sw, w = g.filter(t, True, why, False)
                if sw:
                    g.on_switch(t, w, d)
                out.append((sw, w))
            outs.append((out, g.held, g.detections, g.until))
        self.assertEqual(outs[0], outs[1])


class B3FEvidence(unittest.TestCase):
    """seen_through_cleared reports only the memory's own free-space clearing, against the real WorldModel."""

    def setUp(self):
        self.world = wm.WorldModel(RES, -2.0, -2.0, W, H)
        self.world.record_deletions = True
        self.cell = self.world.cell_of(1.0, 0.0)      # about 1 m from the origin
        cx, cy = self.world.centre(self.cell)
        self.beam = int(round(math.atan2(cy, cx) / INC)) % N_BEAMS   # the beam pointing at its centre

    def run_update(self, t, ranges, memory_t=None):
        if memory_t is not None:
            self.world.memory = {self.cell: memory_t}
        before, last_t = dict(self.world.memory), self.world.last_t
        self.world.update(t, (0.0, 0.0), 0.0, ranges, 0.0, INC, 8.0, [], [])
        return dg.seen_through_cleared(self.world, before, last_t, t, (0.0, 0.0), 0.0, ranges, 0.0, INC, 8.0)

    def test_seen_through_is_reported(self):
        self.world.last_t = 9.8
        out = self.run_update(10.0, ranges_with(1.0, self.beam, 3.0), memory_t=9.0)   # its beam returns 3 m out, beyond it
        self.assertNotIn(self.cell, self.world.memory)
        self.assertEqual(out, {self.cell})

    def test_no_return_is_seen_through_as_the_memory_rule(self):
        self.world.last_t = 9.8
        out = self.run_update(10.0, ranges_with(float("inf")), memory_t=9.0)
        self.assertEqual(out, {self.cell})

    def test_timeout_is_not_reported(self):
        self.world.last_t = 9.8
        out = self.run_update(10.0, ranges_with(1.0, self.beam, 3.0), memory_t=3.0)   # older than memory_s (6 s)
        self.assertNotIn(self.cell, self.world.memory)
        self.assertEqual(out, set())

    def test_timeout_without_see_through_is_not_reported(self):
        self.world.last_t = 9.8
        out = self.run_update(10.0, ranges_with(0.5), memory_t=3.0)            # every beam returns in front of it
        self.assertNotIn(self.cell, self.world.memory)
        self.assertEqual(out, set())

    def test_a_cell_still_in_memory_is_not_reported(self):
        self.world.last_t = 9.8
        out = self.run_update(10.0, ranges_with(0.5), memory_t=9.0)            # not seen: kept
        self.assertIn(self.cell, self.world.memory)
        self.assertEqual(out, set())

    def test_tracker_deletion_is_not_reported(self):
        before = {self.cell: 9.0}
        self.world.memory = {}
        self.world.deleted = {"robot": {7: {self.cell}}}                        # the track rules removed it
        out = dg.seen_through_cleared(self.world, before, 9.8, 10.0, (0.0, 0.0), 0.0, ranges_with(1.0, self.beam, 3.0),
                                      0.0, INC, 8.0)
        self.assertEqual(out, set())

    def test_recovery_clear_is_not_reported(self):
        # a recovery CLEAR empties the memory outside world.update: the snapshot before the next update no longer
        # holds the cell; and a cell gone without a beam through it is not seen through either
        self.world.memory = {self.cell: 9.0}
        self.world.memory.clear()                                               # recovery CLEAR
        self.world.last_t = 9.8
        self.assertEqual(self.run_update(10.0, ranges_with(1.0, self.beam, 3.0)), set())
        out = dg.seen_through_cleared(self.world, {self.cell: 9.0}, 9.8, 10.0, (0.0, 0.0), 0.0, ranges_with(0.5),
                                      0.0, INC, 8.0)
        self.assertEqual(out, set())

    def test_soft_layer_absence_is_not_evidence(self):
        import dropped_cost as dc
        soft = dc.DroppedCells(6.0)
        self.assertNotIn(self.cell, soft.cells())                               # absent from the soft layer
        self.world.last_t = 9.8
        out = self.run_update(10.0, ranges_with(0.5), memory_t=9.0)             # and not seen through
        self.assertEqual(out, set())

    def test_clock_restart_reports_nothing(self):
        self.world.last_t = 50.0
        out = self.run_update(10.0, ranges_with(1.0, self.beam, 3.0), memory_t=9.0)
        self.assertEqual(out, set())

    def test_matches_the_memory_clearing_cell_for_cell(self):
        import random
        rnd = random.Random(7)
        cells = {}
        for _ in range(60):
            cells[(rnd.randrange(10, 70), rnd.randrange(10, 70))] = rnd.choice((2.0, 8.0, 9.5))
        rs = [rnd.choice((0.6, 1.5, 3.0, float("inf"))) for _ in range(N_BEAMS)]
        self.world.memory = dict(cells)
        self.world.last_t = 9.8
        before = dict(self.world.memory)
        self.world.update(10.0, (0.0, 0.0), 0.0, rs, 0.0, INC, 8.0, [], [])
        out = dg.seen_through_cleared(self.world, before, 9.8, 10.0, (0.0, 0.0), 0.0, rs, 0.0, INC, 8.0)
        gone = set(before) - set(self.world.memory)
        timed_out = {c for c in gone if before[c] < 10.0 - self.world.memory_s}
        self.assertEqual(out, gone - timed_out)
        self.assertTrue(out)
        self.assertTrue(timed_out)

    # the dropped-cell soft layer: a cell leaves "seen_free" only by the same seen_through rule
    def soft_after(self, t, ranges, stamp_t, hits=(), in_memory=False):
        import dropped_cost as dc
        soft = dc.DroppedCells(6.0)
        soft.stamp, soft.kind, soft.last_t = {self.cell: stamp_t}, {self.cell: "moving"}, t - 0.2
        self.world.memory = {self.cell: t} if in_memory else {}
        before = set(soft.cells())
        soft.update(self.world, t, (0.0, 0.0), 0.0, ranges, 0.0, INC, 8.0, list(hits), [])
        return soft, dg.soft_seen_free(self.world, before, soft, t - 0.2, t, (0.0, 0.0), 0.0, ranges, 0.0, INC, 8.0,
                                       list(hits))

    def test_soft_cell_seen_through_is_reported(self):
        soft, out = self.soft_after(10.0, ranges_with(1.0, self.beam, 3.0), 9.0)
        self.assertEqual(soft.left["seen_free"], 1)
        self.assertEqual(out, {self.cell})

    def test_soft_cell_expired_is_not_reported(self):
        soft, out = self.soft_after(10.0, ranges_with(0.5), 3.0)               # older than hold_s, not seen through
        self.assertEqual(soft.left["expired"], 1)
        self.assertEqual(out, set())

    def test_soft_cell_back_in_memory_is_not_reported(self):
        soft, out = self.soft_after(10.0, ranges_with(1.0, self.beam, 3.0), 9.0, in_memory=True)
        self.assertEqual(soft.left["in_memory"], 1)
        self.assertEqual(out, set())

    def test_soft_cell_hit_is_not_reported(self):
        soft, out = self.soft_after(10.0, ranges_with(1.0, self.beam, 3.0), 9.0, hits=[self.cell])
        self.assertIn(self.cell, soft.cells())
        self.assertEqual(out, set())

    def test_soft_clock_restart_reports_nothing(self):
        import dropped_cost as dc
        soft = dc.DroppedCells(6.0)
        out = dg.soft_seen_free(self.world, {self.cell}, soft, 50.0, 10.0, (0.0, 0.0), 0.0,
                                ranges_with(1.0, self.beam, 3.0), 0.0, INC, 8.0, [])
        self.assertEqual(out, set())


if __name__ == "__main__":
    unittest.main()
