"""The people predictor's input (ADR-046): the track history, the person's frame, the features and the targets."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import people_predictor as pp  # noqa: E402

NOTHING = lambda _x, _y: False                     # an empty floor
ROBOT_AHEAD = (5.0, 0.0, math.pi, 0.0, 0.0)        # a robot standing 5 m along +x, facing the person


def walk(h, x0, y0, vx, vy, t0, t1):
    t = t0
    while t <= t1 + 1e-9:
        h.add(t, x0 + vx * (t - t0), y0 + vy * (t - t0))
        t += pp.SCAN_DT_S


class History(unittest.TestCase):
    def test_velocity_and_interpolation(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.5, 0.0, 0.0, 2.0)
        vx, vy = h.velocity()
        self.assertAlmostEqual(vx, 0.5, places=6)
        self.assertAlmostEqual(vy, 0.0, places=6)
        self.assertEqual(h.at(-1.0), None)
        p = h.at(1.1)
        self.assertAlmostEqual(p[0], 0.55, places=6)
        self.assertEqual(h.at(9.0), h.samples[-1][1:])

    def test_it_remembers_how_they_last_walked_and_when_they_stopped(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.0, 0.6, 0.0, 2.0)          # walks along +y
        walk(h, 0.0, 1.2, 0.0, 0.0, 2.2, 6.0)          # then stands
        self.assertLess(math.hypot(*h.velocity()), pp.WALK_MPS)
        self.assertAlmostEqual(h.last_walk[1], 0.6, places=1)
        self.assertLess(h.walked_until, 3.0)

    def test_old_samples_are_dropped_and_old_tracks_forgotten(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.5, 0.0, 0.0, 20.0)
        self.assertLess(len(h.samples), 20)
        hs = pp.Histories(forget_s=1.0)
        hs.update(0.0, [{"id": 1, "x": 0.0, "y": 0.0}])
        hs.update(2.0, [{"id": 2, "x": 1.0, "y": 0.0}])
        self.assertEqual(sorted(hs.by_id), [2])


class Frame(unittest.TestCase):
    def test_the_frame_points_along_the_walk_whatever_the_compass_direction(self):
        rows = []
        for a in (0.0, 1.0, 2.5, -2.0):
            h = pp.TrackHistory()
            walk(h, 3.0, -1.0, 0.7 * math.cos(a), 0.7 * math.sin(a), 0.0, 2.0)
            robot = (3.0 + 4 * math.cos(a), -1.0 + 4 * math.sin(a), a + math.pi, 0.2, 0.0)   # ahead, coming at them
            x, frame = pp.features(h, robot, NOTHING)
            self.assertAlmostEqual(frame[2], a, places=6)
            rows.append(x)
        for r in rows[1:]:                               # the same situation turned: the same input
            for u, v in zip(rows[0], r):
                self.assertAlmostEqual(u, v, places=5)

    def test_someone_who_never_walked_faces_the_robot(self):
        h = pp.TrackHistory()
        for k in range(10):
            h.add(k * 0.2, 1.0, 1.0)
        _x, frame = pp.features(h, (1.0, 4.0, 0.0, 0.0, 0.0), NOTHING)
        self.assertAlmostEqual(frame[2], math.pi / 2, places=6)

    def test_to_and_from_the_frame_are_inverse(self):
        f = (2.0, -1.0, 0.7)
        p = pp.from_frame(f, *pp.to_frame(f, 3.3, 4.4))
        self.assertAlmostEqual(p[0], 3.3, places=9)
        self.assertAlmostEqual(p[1], 4.4, places=9)


class Features(unittest.TestCase):
    def test_the_layout_and_the_history(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.5, 0.0, 0.0, 3.0)
        x, _f = pp.features(h, ROBOT_AHEAD, NOTHING)
        self.assertEqual(len(x), pp.FEATURES)
        n = pp.HISTORY_STEPS
        self.assertAlmostEqual(x[0], -0.5 * n * pp.SCAN_DT_S / pp.SCALE_M, places=5)   # the oldest point, behind
        self.assertAlmostEqual(x[2 * n - 2], -0.5 * pp.SCAN_DT_S / pp.SCALE_M, places=5)
        self.assertEqual(x[2 * n:3 * n], [1.0] * n)                                     # all history present
        self.assertAlmostEqual(x[3 * n], 0.5 / pp.SCALE_MPS, places=5)                  # velocity along +x

    def test_a_short_track_has_its_missing_history_masked(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.5, 0.0, 0.0, 0.6)
        x, _f = pp.features(h, ROBOT_AHEAD, NOTHING)
        n = pp.HISTORY_STEPS
        self.assertEqual(sum(x[2 * n:3 * n]), 3.0)

    def test_how_long_they_have_stood_is_an_input(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.6, 0.0, 0.0, 2.0)
        walk(h, 1.2, 0.0, 0.0, 0.0, 2.2, 8.0)
        x, _f = pp.features(h, ROBOT_AHEAD, NOTHING)
        n = pp.HISTORY_STEPS
        walked, stood = x[3 * n + 4], x[3 * n + 5]
        self.assertEqual(walked, 1.0)
        self.assertGreater(stood * pp.STOOD_CAP_S, 5.0)

    def test_the_map_patch_sees_a_wall_ahead_of_the_person(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.5, 0.0, 0.0, 2.0)                # at x = 1.0, walking +x
        wall = lambda x, _y: x > 1.5
        x, _f = pp.features(h, ROBOT_AHEAD, wall)
        patch = x[pp.FEATURES - pp.PATCH_CELLS ** 2:]
        rows = [patch[j * pp.PATCH_CELLS:(j + 1) * pp.PATCH_CELLS] for j in range(pp.PATCH_CELLS)]
        for r in rows:
            self.assertEqual(r[:pp.PATCH_CELLS // 2], [0.0] * (pp.PATCH_CELLS // 2))   # behind: free
            self.assertEqual(r[-1], 1.0)                                                # ahead: the wall


class Targets(unittest.TestCase):
    def test_the_future_is_in_the_same_frame_and_missing_future_is_masked(self):
        h = pp.TrackHistory()
        walk(h, 0.0, 0.0, 0.0, 0.5, 0.0, 2.0)                # walking +y: the frame's +x is the world's +y
        _x, frame = pp.features(h, ROBOT_AHEAD, NOTHING)
        t_now = h.samples[-1][0]
        future = lambda t: (0.0, 1.0 + 0.5 * (t - t_now)) if t <= t_now + 2.0 else None
        y, m = pp.targets(frame, future, t_now)
        self.assertEqual(len(y), pp.TARGETS)
        self.assertAlmostEqual(y[0], 0.25 / pp.SCALE_M, places=6)     # 0.5 s ahead, along the walk
        self.assertAlmostEqual(y[1], 0.0, places=6)
        self.assertEqual(m, [1.0] * 4 + [0.0] * (len(pp.HORIZONS) - 4))



def zero_net(modes=3, hidden=4, logit_bias=(2.0, 0.0, -3.0)):
    """A network whose layers are all zero: every future walks on at the present velocity; the probabilities come from
    the biases of the last layer."""
    z = lambda rows, cols: [[0.0] * cols for _ in range(rows)]
    return {"features": pp.FEATURES, "targets": pp.TARGETS, "horizons": list(pp.HORIZONS), "modes": modes,
            "scale_m": pp.SCALE_M, "scale_mps": pp.SCALE_MPS, "velocity_index": 3 * pp.HISTORY_STEPS,
            "layers": [{"w": z(hidden, pp.FEATURES), "b": [0.0] * hidden}, {"w": z(hidden, hidden), "b": [0.0] * hidden},
                       {"w": z(modes * pp.TARGETS, hidden), "b": [0.0] * (modes * pp.TARGETS)},
                       {"w": z(modes, hidden), "b": list(logit_bias)}]}


class Network(unittest.TestCase):
    def test_a_network_of_zeros_predicts_walking_on_in_the_world_frame(self):
        net = pp.PeopleNet(zero_net())
        h = pp.TrackHistory()
        walk(h, 2.0, 1.0, 0.0, 0.5, 0.0, 2.0)            # walking +y, now at (2.0, 2.0)
        (futures,) = net.predict([pp.features(h, ROBOT_AHEAD, NOTHING)])
        self.assertEqual(len(futures), 3)
        self.assertAlmostEqual(sum(p for p, _pts in futures), 1.0, places=9)
        self.assertGreater(futures[0][0], futures[1][0])
        prob, pts = futures[0]
        self.assertAlmostEqual(pts[0][0], 2.0, places=6)
        self.assertAlmostEqual(pts[0][1], 2.0 + 0.5 * 0.5, places=6)
        self.assertAlmostEqual(pts[-1][1], 2.0 + 0.5 * pp.HORIZONS[-1], places=6)

    def test_a_network_for_other_features_is_refused(self):
        doc = zero_net()
        doc["features"] = pp.FEATURES + 1
        with self.assertRaises(ValueError):
            pp.PeopleNet(doc)

    def test_the_predictor_adds_futures_to_people_only_and_the_planner_reads_them(self):
        import manoeuvre_planner as mp
        pred = pp.Predictor(pp.PeopleNet(zero_net(logit_bias=(1.0, 0.5, -3.0))))   # 61 %, 37 %, 1 %
        walker = {"id": 1, "x": 0.0, "y": 0.0, "vx": 0.5, "vy": 0.0, "r": 0.15, "moving": True, "person": True}
        box = {"id": 2, "x": 3.0, "y": 0.0, "vx": 0.0, "vy": 0.0, "r": 0.2, "moving": False, "person": False}
        out = []
        for k in range(8):
            walker = dict(walker, x=0.1 * k)
            out = pred.update(0.2 * k, [walker, box], ROBOT_AHEAD, NOTHING)
        self.assertIn("futures", out[0])
        self.assertNotIn("futures", out[1])
        paths = mp.people_of(out)
        self.assertEqual(len(paths), 2)                  # the futures at least P_MIN likely: 2 of 3 here
        self.assertAlmostEqual(paths[0][0][10], out[0]["x"] + 0.5 * 10 * mp.DT_S, places=2)

    def test_the_chances_are_carried_from_scan_to_scan(self):
        a = pp.PeopleNet(zero_net(logit_bias=(5.0, -5.0, -5.0)))        # about 100 % for the first future
        b = pp.PeopleNet(zero_net(logit_bias=(-5.0, 5.0, -5.0)))        # about 100 % for the second
        walker = {"id": 1, "x": 0.0, "y": 0.0, "vx": 0.5, "vy": 0.0, "r": 0.15, "moving": True, "person": True}
        for smooth, want in ((1.0, 0.0), (0.5, 0.5)):
            pred = pp.Predictor(a, smooth=smooth)
            pred.update(0.0, [walker], ROBOT_AHEAD, NOTHING)
            pred.net = b                                                  # the network changes its mind
            (out,) = pred.update(0.2, [dict(walker, x=0.1)], ROBOT_AHEAD, NOTHING)
            self.assertAlmostEqual(out["futures"][0][0], want, places=3)
            self.assertAlmostEqual(sum(p for p, _pts in out["futures"]), 1.0, places=3)
        self.assertEqual(pp.Predictor(a).smooth, 1.0)                     # the file's value; none: off
        self.assertEqual(pp.Predictor(pp.PeopleNet(dict(zero_net(), smooth=0.5))).smooth, 0.5)
        pred = pp.Predictor(a, smooth=0.5)
        pred.update(0.0, [walker], ROBOT_AHEAD, NOTHING)
        pred.update(5.0, [dict(walker, id=2)], ROBOT_AHEAD, NOTHING)       # track 1 is forgotten
        self.assertEqual(sorted(pred.chances), [2])

    def test_the_network_can_be_sent_to_another_process(self):
        import pickle
        net = pickle.loads(pickle.dumps(pp.PeopleNet(zero_net())))
        self.assertEqual(net.modes, 3)

    def test_the_trained_network_gives_pytorchs_answers(self):
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "people_net.json")
        if not os.path.exists(path):
            self.skipTest("no trained network in config/")
        import json
        with open(path) as f:
            doc = json.load(f)
        net = pp.PeopleNet(doc)
        paths, logits = net.forward(doc["examples"]["x"])
        for got, want in ((paths, doc["examples"]["paths"]), (logits, doc["examples"]["logits"])):
            self.assertLess(float(abs(got - __import__("numpy").asarray(want)).max()), 1e-4)


if __name__ == "__main__":
    unittest.main()
