"""ADR-113 Phase 2 code (amendment 9): the harness's two new options leave a run unchanged when unused or neutral;
the arms set and put back their switches; the closed-loop oracle gets, scan by scan, exactly the labels the recorder
computes for that scan, and never takes the unmapped box for a mover; the recorder's live-only mode scores the driving
world model exactly as the full recorder scores K0."""
import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import world_model as wm  # noqa: E402

_MAPS = None


def maps():
    global _MAPS
    if _MAPS is None:
        import scenario_harness as sh
        from grid_planner import InflatedMaps
        _MAPS = InflatedMaps(sh.GRID)
    return _MAPS


def go(boxes, **kw):
    import scenario_harness as sh
    return sh.run("S-00c", 1, maps(), limit_s=40.0, workers=[], brake=True, release=True, max_lin=0.26,
                  boxes=boxes, lidar_noise=(0.02, 0.01), dropout_inf=True, **kw)


def dump(res):
    return json.dumps(res, sort_keys=True, default=repr)


class Phase2Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import scenario_harness as sh
        import static_boxes as sb
        cls.boxes = sb.place(sh.REAL, "S-15", 1)[0]

    def test_harness_options_neutral(self):
        off = go(self.boxes)
        neutral = go(self.boxes, world_factory=wm.WorldModel, pre_update=lambda *a: None)
        self.assertEqual(dump(off), dump(neutral))

    def test_arms_put_back(self):
        import phase2_arms as pa
        import oracle_tracker as orc
        import phase1_record as p1
        with pa.arm("F3s") as kw:
            self.assertEqual(kw, {})
            self.assertIs(wm.MOTION_EVIDENCE, True)
            self.assertEqual(wm.EVID_STRONG_CELLS, 5)
        self.assertIs(wm.MOTION_EVIDENCE, False)
        self.assertIsNone(wm.EVID_STRONG_CELLS)
        with pa.arm("base") as kw:
            self.assertEqual(kw, {})
            self.assertIs(wm.MOTION_EVIDENCE, False)
        with pa.arm("oracle") as a, pa.arm("oracle") as b:
            self.assertIs(a["world_factory"], orc.OracleWorldModel)
            self.assertIsInstance(a["pre_update"], p1.OracleLabeller)
            self.assertIsNot(a["pre_update"], b["pre_update"])   # a fresh labeller per run
            self.assertIs(wm.MOTION_EVIDENCE, False)
        with self.assertRaises(ValueError):
            with pa.arm("K2"):
                pass
        try:
            with pa.arm("F3s"):
                raise RuntimeError("x")
        except RuntimeError:
            pass
        self.assertIs(wm.MOTION_EVIDENCE, False)

    def test_oracle_closed_loop(self):
        import scenario_harness as sh
        import phase1_record as p1
        import phase2_arms as pa
        rec = p1.Phase1Recorder(sh.REAL, self.boxes, live_only=True)
        set_, seen = [], []

        with pa.arm("oracle") as kw:
            lab = kw["pre_update"]

            def pre(*a):
                lab(*a)
                set_.append(lab.last_labels)

            def probe(*a):
                rec(*a)
                seen.append(rec.last_labels)
                self.assertIsInstance(a[-1], p1.orc.OracleWorldModel)
            res = go(self.boxes, world_factory=kw["world_factory"], pre_update=pre, scan_probe=probe)
        self.assertGreater(len(set_), 20)
        self.assertEqual(set_, seen)                 # the oracle drove with the recorder's labels, every scan
        box = [e for e in rec.episodes() if e["obj"] == "b0"][0]
        self.assertGreater(box["visible"], 5)
        self.assertEqual(set(box["arms"]), {"K0"})
        self.assertEqual(box["arms"]["K0"]["flagged"], 0)   # the oracle never takes the box for a mover
        self.assertIn("ok", res)

    def test_live_recorder_matches_full(self):
        import scenario_harness as sh
        import phase1_record as p1
        full = p1.Phase1Recorder(sh.REAL, self.boxes)
        live = p1.Phase1Recorder(sh.REAL, self.boxes, live_only=True)
        a = go(self.boxes, scan_probe=full)
        b = go(self.boxes, scan_probe=live)
        self.assertEqual(dump(a), dump(b))
        ef, el = full.episodes(), live.episodes()
        self.assertEqual(len(ef), len(el))
        for x, y in zip(ef, el):
            self.assertEqual(x["arms"]["K0"], y["arms"]["K0"])
            self.assertEqual({k: v for k, v in x.items() if k not in ("arms", "k")},
                             {k: v for k, v in y.items() if k not in ("arms", "k")})
        self.assertEqual(live.summary()["k2"], {})


if __name__ == "__main__":
    unittest.main()
