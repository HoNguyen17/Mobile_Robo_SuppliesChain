"""ADR-114 stage 0 code: the box-cluster rule, the box-oracle on identical scans and without a box, and the
contact-initiation rules on constructed motions."""
import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import box_oracle as bo  # noqa: E402
import contact_record as cr  # noqa: E402
import scenario_harness as sh  # noqa: E402

B0, B1, W0 = ('b', 0), ('b', 1), ('w', 0)
_MAPS = None


def maps():
    global _MAPS
    if _MAPS is None:
        from grid_planner import InflatedMaps
        _MAPS = InflatedMaps(sh.GRID)
    return _MAPS


def go(boxes, workers=(), limit_s=40.0, **kw):
    return sh.run("S-00c", 1, maps(), limit_s=limit_s, workers=list(workers), brake=True, release=True, max_lin=0.26,
                  boxes=boxes, lidar_noise=(0.02, 0.01), dropout_inf=True, **kw)


def dump(res):
    return json.dumps(res, sort_keys=True, default=repr)


def line(at_contact, v, c, n):
    """Positions of a body moving at constant v, at at_contact at step c, over n steps."""
    return [(at_contact[0] + v[0] * (j - c) / 100.0, at_contact[1] + v[1] * (j - c) / 100.0) for j in range(n)]


def meet(vr, vw, angle=0.0, c=200, n=400, gap=0.4069):
    """Robot at the origin at step c, walker at `gap` in direction `angle`."""
    return line((0.0, 0.0), vr, c, n), line((gap * math.cos(angle), gap * math.sin(angle)), vw, c, n), c


class ClusterRuleTest(unittest.TestCase):
    def test_rule(self):
        yes = [[B0] * 5, [B0] * 8 + ['map'] * 2, [B0] * 4 + [B1] * 4 + ['map'] * 2, [B0] * 4 + [None]]
        no = [[], [B0] * 7 + ['map'] * 3, [B0] * 99 + [W0], [W0] * 5, ['map'] * 5, [None] * 5]
        for c in yes:
            self.assertTrue(bo.is_box_cluster(c), c)
        for c in no:
            self.assertFalse(bo.is_box_cluster(c), c)


class InitiationTest(unittest.TestCase):
    def check(self, motion, cls, rule, **near):
        out = cr.classify(*motion)
        self.assertEqual((out["cls"], out["rule"]), (cls, rule), out)
        if "K" in out:
            self.assertAlmostEqual(out["K"], out["gap_change"], delta=0.002)
        if "S_r" in out:
            self.assertAlmostEqual(out["S_r"] + out["S_w"], 1.0, places=9)
        for k, v in near.items():
            self.assertAlmostEqual(out[k], v, places=3)
        return out

    def test_robot_standing(self):
        self.check(meet((0, 0), (-0.5, 0)), "walker-led", 6, S_r=0.0, S_w=1.0)

    def test_walker_standing(self):
        self.check(meet((0.22, 0), (0, 0)), "robot-led", 7, S_r=1.0, S_w=0.0)

    def test_head_on(self):
        self.check(meet((0.22, 0), (-0.5, 0)), "walker-led", 6, S_w=0.5 / 0.72)
        self.check(meet((0.3, 0), (-0.4, 0)), "unresolved", 8, S_w=0.4 / 0.7)   # the walker alone, but below 2/3

    def test_both_sufficient(self):
        r, w, c = meet((0.3, 0), (-0.3, 0))
        r = r[:c] + line((0, 0), (0.6, 0), 0, len(r) - c)
        w = w[:c] + line(w[c], (-0.6, 0), 0, len(w) - c)
        self.check((r, w, c), "either sufficient", 4)

    def test_head_on_combined(self):
        r, w, c = meet((0.5, 0), (-0.45, 0))            # both stop soon after contact: neither reaches the other alone
        w, r = w[:c] + [w[c]] * (len(w) - c), r[:c + 40] + [r[c + 40]] * (len(r) - c - 40)
        self.check((r, w, c), "combined motion", 5)

    def test_crossing_combined(self):
        self.check(meet((0.3, 0), (0, 0.3), -math.pi / 4), "combined motion", 5, S_r=0.5)

    def test_moving_away(self):
        out = self.check(meet((-0.1, 0), (-0.5, 0)), "walker-led", 6)
        self.assertLess(out["S_r"], 0.0)
        self.assertGreater(out["S_w"], 1.0)

    def test_grazing(self):
        # the walker passes the standing robot at 0.40 m: it touches by 0.007 m
        y = -math.sqrt(0.4069 ** 2 - 0.40 ** 2)
        r, w = line((0, 0), (0, 0), 200, 400), line((0.40, y), (0, 0.5), 200, 400)
        self.check((r, w, 200), "unresolved", 3)

    def test_unstable_start(self):
        # equal speeds head-on: each body alone just reaches the other
        r, w, c = meet((0.22, 0), (-0.22, 0))
        self.check((r, w, c), "unresolved", 3)

    def test_almost_no_closing(self):
        self.check(meet((0.02, 0), (0, 0)), "unresolved", 2)

    def test_invalid(self):
        r, w, _c = meet((0.22, 0), (-0.5, 0))
        self.check((r[90:], w[90:], 110), "unresolved", 1)      # 1.1 s of record
        w = [None if j < 100 else p for j, p in enumerate(w)]
        self.check((r, w, 200), "unresolved", 1)                # absent 1.2 s before


class BoxOracleRunTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import static_boxes as sb
        cls.boxes, meta = sb.place(sh.REAL, "S-15", 1)
        h = meta["heading"]
        d = sb.DEPTH_M / 2.0 + 0.25
        cx, cy = meta["x"] + d * math.cos(h), meta["y"] + d * math.sin(h)
        nx, ny = -math.sin(h), math.cos(h)
        cls.h = h
        cls.worker = sh._worker([(cx - nx, cy - ny), (cx + nx, cy + ny)], 0.5)
        cls.worker["start_delay_s"] = 6.0

    def shadow(self, cls=None):
        rec = cr.Recorder(sh.REAL, self.boxes, self.worker, self.h, shadow_check=True, shadow_cls=cls)
        res = go(self.boxes, [self.worker], probe=rec.probe, scan_probe=rec.scan)
        return rec, res

    def test_shadow_and_recording(self):
        off = go(self.boxes, [self.worker])
        rec, on = self.shadow()
        self.assertEqual(dump(off), dump(on))
        o = rec.shadow_out
        self.assertGreater(o["scans"], 50)
        self.assertEqual(o["mismatch"], [])
        self.assertEqual(o["changed_walker"], 0)
        self.assertGreater(o["changed"], 0)            # the label does change the box's decision
        self.assertGreater(sum(1 for s in rec.scans if any(k[7] for k in s["walker_tracks"])), 0)

    def test_fault_flipped_walker_decision(self):
        class Flip(bo.BoxOracleWorldModel):
            done = None

            def _track(self, t, dt, groups, points, cell_groups):
                super()._track(t, dt, groups, points, cell_groups)
                if Flip.done is None:
                    for tr in self.tracks:
                        if tr.moving and tr.last_t == t and tr.group in self.walker_clusters:
                            tr.box, Flip.done = True, (round(t, 3), tr.id)
                            break
        rec, _res = self.shadow(Flip)
        self.assertIsNotNone(Flip.done)
        hit = [(m["t"], m["track"]) for m in rec.shadow_out["mismatch"] if m["what"] == "moving"]
        self.assertIn(Flip.done, hit)

    def test_without_box_equals_base(self):
        base = go(None, [self.worker])
        with bo.arm("box_oracle") as kw:
            self.assertEqual(dump(base), dump(go(None, [self.worker], **kw)))

    def test_box_never_moving(self):
        rec = cr.Recorder(sh.REAL, self.boxes, None)
        with bo.arm("box_oracle") as kw:
            go(self.boxes, probe=rec.probe, scan_probe=rec.scan, **kw)
        tr = [k for s in rec.scans for k in s["box_tracks"]]
        self.assertGreater(len(tr), 5)
        self.assertFalse(any(k[7] or k[8] for k in tr))   # neither moving nor was_moving


if __name__ == "__main__":
    unittest.main()
