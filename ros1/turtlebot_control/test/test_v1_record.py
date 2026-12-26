"""ADR-115 step 1: the V1 shadow recorder (learn/v1_record.py) and the counters of amendment 9 (section 13.9).

Synthetic scans in an empty 8 m x 6 m room (no harness run, no robot driven): the recorder is called with the
arguments scenario_harness.run gives a scan_probe, right after the world model's update, as the harness calls it.
- Non-mutation: a digest of the whole robot model (memory, v1_memory, tracks, evidence grid and every other attribute),
  of the scan's arguments, of world_model's settings and of the random state, before and after every call.
- Fields: one entry per call, every field read115.sightings reads, and what the fields mean.
- Instrumentation: the same scans with and without the counters give identical models and return values.
- Boundary: world_model imports no ground-truth module and its update takes sensor data only; the recorder's every
  access to the model is a read of a listed name.
"""
import ast
import collections
import copy
import hashlib
import os
import random
import sys
import types
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "learn"))

import numpy as np  # noqa: E402
import planner_core as pc  # noqa: E402
import world_model as wm  # noqa: E402
import v1_record as vr  # noqa: E402
from test_world_model import INC, RANGE_MAX, RES, W, H, empty_grid  # noqa: E402
from test_adr109_fixes import Switch  # noqa: E402
from test_v1_memory import ROBOT, lidar_of, ranges_of, box_at, crossing  # noqa: E402


def digest(obj):
    """A full, order-independent fingerprint of an object's state (every attribute, recursively)."""
    def d(o):
        if isinstance(o, np.ndarray):
            return ("nd", o.dtype.str, o.shape, o.tobytes())
        if o is None or isinstance(o, (bool, int, float, str, bytes)):
            return repr(o)
        if isinstance(o, dict):
            return ("dict", tuple(sorted((repr(k), d(v)) for k, v in o.items())))
        if isinstance(o, collections.deque):
            return ("deque", o.maxlen, tuple(d(v) for v in o))
        if isinstance(o, (list, tuple)):
            return (type(o).__name__, tuple(d(v) for v in o))
        if isinstance(o, (set, frozenset)):
            return ("set", tuple(sorted(repr(v) for v in o)))
        if isinstance(o, types.ModuleType):
            return ("module", o.__name__)
        if isinstance(o, type) or callable(o) and not hasattr(o, "__dict__"):
            return ("callable", repr(o))
        if hasattr(o, "__dict__"):
            return (type(o).__name__, tuple(sorted((k, d(v)) for k, v in vars(o).items())))
        raise TypeError(type(o))
    return hashlib.sha256(repr(d(obj)).encode()).hexdigest()


def settings():
    return {n: getattr(wm, n) for n in dir(wm) if n.isupper()}


def poly(b):
    x0, y0, x1, y1 = b
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def scan_args(world, grid, t, walkers=(), boxes=(), robot=ROBOT):
    """Update the world model with one synthetic scan, then return the scan_probe arguments of that scan."""
    lx, ly = lidar_of(robot)
    ranges = ranges_of(robot, walkers, boxes)
    cells, kept, _ = pc.scan_hits(grid, robot, ranges, 0.0, INC, 0.12, RANGE_MAX)
    world.update(t, (lx, ly), robot[2], ranges, 0.0, INC, RANGE_MAX, cells, kept)
    spots = [(x, y) for x, y, _r in walkers]
    radii = [r for _x, _y, r in walkers]
    return (t, (lx, ly), robot[2], ranges, list(ranges), cells, kept, spots, radii, list(walkers),
            [poly(b) for b in boxes], world)


BOX = box_at(2.0, 4.2)


def scene(t):
    """A box and a walker who stands until 1.2 s, then crosses the robot's view at 0.5 m/s."""
    return [crossing(t)], [BOX]


def run_scene(mode, scene_fn=scene, scans=40, check=None):
    """Feed scans; call the recorder after each update. check(args, before, after) on every call."""
    grid, world, rec = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H), vr.V1Recorder()
    with Switch(V1_MEMORY=mode):
        for k in range(scans):
            t = round(k * 0.2, 10)
            walkers, boxes = scene_fn(t)
            args = scan_args(world, grid, t, walkers, boxes)
            if check is None:
                rec(*args)
            else:
                check(rec, args, world)
    return rec, world


class NonMutation(unittest.TestCase):
    """Amendment 9, ground truth path (2): the probe call changes nothing of the robot's model or the run."""

    def check(self, rec, args, world):
        before = (digest(world), digest(list(args[:-1])), settings(), random.getstate(),
                  np.random.get_state()[1].tobytes())
        rec(*args)
        after = (digest(world), digest(list(args[:-1])), settings(), random.getstate(),
                 np.random.get_state()[1].tobytes())
        self.assertEqual(before[0], after[0], "the robot's model changed at t=%s" % args[0])
        self.assertEqual(before[1], after[1], "a scan argument changed at t=%s" % args[0])
        self.assertEqual(before[2], after[2], "a world_model setting changed")
        self.assertEqual(before[3], after[3], "the random state changed")
        self.assertEqual(before[4], after[4], "numpy's random state changed")

    def test_every_call_in_shadow_mode_changes_nothing(self):
        rec, world = run_scene("shadow", check=self.check)
        r = rec.result()
        # the scene reaches the paths that read tracks, both memories and the evidence grid
        self.assertGreater(r["divergent_scans"], 0)
        self.assertGreater(r["shown_tracks_max"], 0)
        self.assertTrue(all(r["grid"]))
        col = r["walkers"]["0"]
        self.assertTrue(any(col["label"]) and any(col["shown"]) and any(tid >= 0 for tid in col["track"]))

    def test_with_the_switch_off_too(self):
        rec, world = run_scene("off", scans=20, check=self.check)
        self.assertEqual(world.v1_memory, {})                     # off: V1 keeps no memory, so only "memory" has cells
        self.assertTrue(all(nv == 0 for _nb, nv in rec.result()["div"]))


class Fields(unittest.TestCase):
    def test_one_entry_per_call_and_every_field_read115_reads(self):
        rec, _w = run_scene("shadow")
        r = rec.result()
        self.assertEqual(r["entries"], 40)
        self.assertEqual(vr.missing_fields(r), [])
        scans = vr.scans_for_read115(r)
        self.assertEqual(len(scans), 40)
        for s in scans:
            self.assertEqual(set(s), set(vr.FIELDS))
        self.assertEqual(r["modes"], ["shadow"])
        self.assertEqual(r["worlds_seen"], 1)

    def test_a_missing_field_is_found(self):
        r = run_scene("shadow", scans=5)[0].result()
        self.assertEqual(vr.missing_fields(r), [])
        bad = copy.deepcopy(r)
        del bad["walkers"]["0"]["wv"]
        self.assertTrue(vr.missing_fields(bad))
        bad = copy.deepcopy(r)
        bad["walkers"]["0"]["idx"].append(99)
        self.assertTrue(vr.missing_fields(bad))
        bad = dict(r, grid=r["grid"][:-1])
        self.assertTrue(vr.missing_fields(bad))
        self.assertEqual(vr.missing_fields({}), ["entries", "times", "modes", "grid", "div", "walkers", "boxes"])

    def test_written_means_this_scans_stamp_in_each_memory(self):
        """Section 8.0: written = a cell of the walker's own kept points holds this scan's stamp after the update.
        A standing walker is written in both memories once confirmed; a walking one is released by the baseline
        before V1, and on the same scans V1 writes wherever the baseline does (section 8.0, step 1)."""
        stand = run_scene("shadow", lambda t: ([(2.6, 2.6, 0.15)], []), scans=15)[0].result()["walkers"]["0"]
        self.assertEqual(stand["wb"][:2], [False, False])         # a new track is not written (CONFIRM_HITS)
        self.assertTrue(all(stand["wb"][3:]) and stand["wb"] == stand["wv"])
        walk = run_scene("shadow")[0].result()["walkers"]["0"]
        self.assertTrue(all(v for b, v in zip(walk["wb"], walk["wv"]) if b))
        self.assertTrue(any(v and not b for b, v in zip(walk["wb"], walk["wv"])))
        self.assertTrue(any(m and not b for m, b in zip(walk["moving"], walk["wb"])))

    def test_the_cells_are_the_models_own_cells(self):
        grid, world, rec = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H), vr.V1Recorder()
        with Switch(V1_MEMORY="shadow"):
            args = scan_args(world, grid, 0.0, [(2.6, 2.6, 0.15)], [BOX])
        cells, kept = args[5], args[6]
        per_point = world._cells_by_group([[k] for k in range(len(kept))], kept, cells, 0)
        clusters = world._cells_by_group(wm.cluster_points(kept), kept, cells, 0)
        self.assertEqual(sorted(c for p in per_point for c in p), sorted(c for g in clusters for c in g))
        rec(*args)

    def test_cos_away(self):
        def walker(x0, vx):
            return lambda t: ([(x0 + vx * t, 3.3, 0.15)], [])
        away = run_scene("shadow", walker(1.8, 0.5), scans=4)[0].result()["walkers"]["0"]["cos"]
        toward = run_scene("shadow", walker(3.2, -0.5), scans=4)[0].result()["walkers"]["0"]["cos"]
        across = run_scene("shadow", lambda t: ([(2.6, 2.2 + 0.5 * t, 0.15)], []), scans=4)[0].result()
        self.assertEqual(away[0], -1.0)                           # no previous position
        self.assertTrue(all(c > 0.95 for c in away[1:]), away)
        self.assertTrue(all(c < -0.95 for c in toward[1:]), toward)
        self.assertTrue(all(abs(c) < 0.5 for c in across["walkers"]["0"]["cos"][1:]))
        stand = run_scene("shadow", lambda t: ([(2.6, 2.6, 0.15)], []), scans=3)[0].result()
        self.assertEqual(stand["walkers"]["0"]["cos"], [-1.0, -1.0, -1.0])

    def test_label_and_shown_are_the_matched_tracks(self):
        seen = []

        def check(rec, args, world):
            rec(*args)
            col = rec.walkers[0]
            tid = col["track"][-1]
            if tid >= 0:
                tr = next(x for x in world.tracks if x.id == tid)
                self.assertEqual(col["label"][-1], tr.moving)
                self.assertEqual(col["shown"][-1], tr.v1_shown)
                seen.append(tid)
            else:
                self.assertFalse(col["label"][-1] or col["shown"][-1])
        run_scene("shadow", check=check)
        self.assertGreater(len(seen), 30)

    def test_a_box_shows_motion_only_through_a_matched_track(self):
        still = run_scene("shadow", lambda t: ([], [BOX]))[0].result()
        self.assertEqual(still["boxes"], [False])
        self.assertEqual(still["walkers"], {})
        moved = run_scene("shadow", lambda t: ([], [box_at(2.0 + 0.5 * t, 4.2)]), scans=25)[0].result()
        self.assertEqual(moved["boxes"], [True])                 # a moving object labelled a box by ground truth

    def test_no_walker_and_no_box(self):
        r = run_scene("shadow", lambda t: ([], []), scans=3)[0].result()
        self.assertEqual((r["entries"], r["walkers"], r["boxes"]), (3, {}, []))
        self.assertEqual(vr.missing_fields(r), [])


class Counters(unittest.TestCase):
    """Amendment 9, instrumentation: the wrappers only count."""

    def tearDown(self):
        vr.remove_counters()
        vr.COUNTS.clear()

    def feed(self, counted):
        if counted:
            vr.install_counters()
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        out = []
        with Switch(V1_MEMORY="shadow"):
            for k in range(30):
                t = round(k * 0.2, 10)
                walkers, boxes = scene(t)
                lx, ly = lidar_of(ROBOT)
                ranges = ranges_of(ROBOT, walkers, boxes)
                cells, kept, _ = pc.scan_hits(grid, ROBOT, ranges, 0.0, INC, 0.12, RANGE_MAX)
                ret = world.update(t, (lx, ly), ROBOT[2], ranges, 0.0, INC, RANGE_MAX, cells, kept)
                ev = world.v1
                out.append((ret, digest(world.memory), digest(world.v1_memory), digest(world.tracks),
                            digest([ev.free_run, ev.hit_run, ev.last_obs, ev.confirmed])))
        vr.remove_counters()
        return out, world

    def test_the_same_scans_give_the_same_model_with_and_without_the_counters(self):
        plain, w0 = self.feed(False)
        counted, w1 = self.feed(True)
        self.assertEqual(plain, counted)
        self.assertEqual(digest(w0), digest(w1))
        self.assertEqual(vr.counts_of(w1), [30, 30, 30])

    def test_counts_are_per_instance_and_exceptions_pass(self):
        vr.install_counters()
        vr.install_counters()                                     # a second call wraps nothing again
        self.assertIs(wm.WorldModel.update.__wrapped__, vr._ORIG[(wm.WorldModel, "update")])
        grid = empty_grid()
        a, b = wm.WorldModel(RES, 0.0, 0.0, W, H), wm.WorldModel(RES, 0.0, 0.0, W, H)
        with Switch(V1_MEMORY="shadow"):
            for k in range(5):
                scan_args(a, grid, k * 0.2, [(2.6, 2.6, 0.15)])
            for k in range(3):
                scan_args(b, grid, k * 0.2)
        self.assertEqual((vr.counts_of(a), vr.counts_of(b)), ([5, 5, 5], [3, 3, 3]))
        with Switch(V1_MEMORY="maybe"):
            with self.assertRaises(ValueError):
                scan_args(a, grid, 2.0)
        self.assertEqual(vr.counts_of(a), [6, 5, 5])             # counted, then the original raised
        with Switch(V1_MEMORY="off"):
            c = wm.WorldModel(RES, 0.0, 0.0, W, H)
            scan_args(c, grid, 0.0)
        self.assertEqual(vr.counts_of(c), [1, 0, 0])              # no evidence grid with the switch off
        vr.remove_counters()
        self.assertFalse(hasattr(wm.WorldModel.update, "__wrapped__"))


class Boundary(unittest.TestCase):
    """Amendment 9, ground truth: the robot's model receives sensor data only."""
    GROUND_TRUTH = {"gt_record", "phase1_record", "oracle_tracker", "k2_tracker", "scenario_harness", "v1_record",
                    "eval_step3", "static_boxes"}

    def test_world_model_imports_no_ground_truth_module(self):
        with open(wm.__file__) as fh:
            src = fh.read()
        names = set()
        for node in ast.walk(ast.parse(src)):
            if isinstance(node, ast.Import):
                names.update(a.name.split(".")[0] for a in node.names)
            elif isinstance(node, ast.ImportFrom):
                names.add((node.module or "").split(".")[0])
        self.assertEqual(names & self.GROUND_TRUTH, set())
        for word in ("spots", "true_ranges", "live_boxes", "seen_as", "radii"):
            self.assertNotIn(word, src)

    def test_update_takes_sensor_data_only(self):
        """Read from the source, not from the live method: other recorders (ADR-109's eval_step3) wrap it at run time."""
        with open(wm.__file__) as fh:
            tree = ast.parse(fh.read())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "WorldModel")
        fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "update")
        params = [a.arg for a in fn.args.args]
        self.assertEqual(params, ["self", "t", "lidar_xy", "yaw", "ranges", "angle_min", "angle_increment",
                                  "range_max", "hit_cells", "kept_points", "cells_per_point"])

    # Inside V1Recorder, every name that holds the robot's model or a part of it: the model (world), its memories
    # (mem, vmem), its tracks (tr, c, merged, cand, and g2t, a dict of tracks). Every attribute path reached from them,
    # and nothing else. This list is the data-flow report of the step 1 commit.
    MODEL_NAMES = {"world", "mem", "vmem", "tr", "c", "merged", "cand", "g2t"}
    ALLOWED_PATHS = {"world.v1", "world.memory", "world.v1_memory", "world.tracks", "world._cells_by_group",
                     "mem.get", "vmem.get", "tr.v1_shown", "tr.last_t", "tr.cells", "tr.moving", "tr.id",
                     "c.id", "merged.v1_shown", "g2t[].id"}

    @staticmethod
    def _path(node):
        parts = []
        while isinstance(node, (ast.Attribute, ast.Subscript)):
            parts.append("." + node.attr if isinstance(node, ast.Attribute) else "[]")
            node = node.value
        return (node.id if isinstance(node, ast.Name) else None), "".join(reversed(parts))

    def test_every_access_of_the_recorder_to_the_model_is_a_listed_read(self):
        with open(vr.__file__) as fh:
            tree = ast.parse(fh.read())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "V1Recorder")
        paths = set()
        for node in ast.walk(cls):
            if not isinstance(node, (ast.Attribute, ast.Subscript)):
                continue
            root, path = self._path(node)
            if root not in self.MODEL_NAMES:
                continue
            store = isinstance(node.ctx, (ast.Store, ast.Del))
            if root == "g2t" and path == "[]":
                continue                     # g2t[g] = tr: the recorder's own dict of references, not the model
            self.assertFalse(store, "a store or delete through %s%s at line %d" % (root, path, node.lineno))
            if isinstance(node, ast.Attribute):
                paths.add(root + path)
        self.assertLessEqual(paths, self.ALLOWED_PATHS, sorted(paths - self.ALLOWED_PATHS))
        self.assertEqual({p for p in paths if p.startswith("world.")},
                         {p for p in self.ALLOWED_PATHS if p.startswith("world.")})

    def test_the_access_check_catches_writes(self):
        for line in ("world.memory[c] = 1", "tr.cells.append(1)", "world.tracks[0].x = 1", "del vmem[c]",
                     "g2t[g].id = 3", "mem.pop(c)"):
            node = ast.parse(line)
            bad = []
            for n in ast.walk(node):
                if isinstance(n, (ast.Attribute, ast.Subscript)):
                    root, path = self._path(n)
                    if root in self.MODEL_NAMES and not (root == "g2t" and path == "[]"):
                        if isinstance(n.ctx, (ast.Store, ast.Del)) or (
                                isinstance(n, ast.Attribute) and root + path not in self.ALLOWED_PATHS):
                            bad.append(line)
            self.assertTrue(bad, line)

    def test_the_only_model_method_called_writes_no_state(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        with Switch(V1_MEMORY="shadow"):
            args = scan_args(world, grid, 0.0, [(2.6, 2.6, 0.15)], [BOX])
        before = digest(world)
        world._cells_by_group(wm.cluster_points(args[6]), args[6], args[5], 0)
        world._cells_by_group([[k] for k in range(len(args[6]))], args[6], args[5], 0)
        self.assertEqual(digest(world), before)


if __name__ == "__main__":
    unittest.main()
