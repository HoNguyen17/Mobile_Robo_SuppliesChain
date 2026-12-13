"""ADR-059: coarse grids and optimal paths (numpy, runs anywhere); the differentiable search and the encoder (only
where PyTorch is installed, e.g. %USERPROFILE%/torch-env on Windows)."""
import json
import os
import random
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import neural_astar_data as nd  # noqa: E402

try:
    import torch  # noqa: F401
    HAVE_TORCH = True
except ImportError:
    HAVE_TORCH = False


def open_room(n=12):
    free = np.ones((n, n), bool)
    free[0, :] = free[-1, :] = free[:, 0] = free[:, -1] = False
    return free


class TestData(unittest.TestCase):
    def test_a_generated_warehouse_fits_and_has_aisles(self):
        free = nd.coarse_grid(nd.mg.generate(1000))
        self.assertEqual(free.shape, (nd.SIZE, nd.SIZE))
        region = nd.largest_region(free)
        self.assertGreater(region.sum(), 200)
        self.assertTrue(region.sum() <= free.sum())

    def test_the_real_warehouse_fits(self):
        with open(nd.REAL_MAP) as f:
            free = nd.coarse_grid(json.load(f))
        self.assertGreater(nd.largest_region(free).sum(), 200)

    def test_problems_are_apart_and_reachable(self):
        free = nd.coarse_grid(nd.mg.generate(1001))
        ps = nd.problems(free, random.Random(1), 4)
        self.assertEqual(len(ps), 4)
        for s, g in ps:
            self.assertGreaterEqual(max(abs(s[0] - g[0]), abs(s[1] - g[1])), nd.MIN_APART)
            self.assertIsNotNone(nd.dijkstra(free, s, g))

    def test_dijkstra_and_astar_agree_on_length(self):
        free = nd.coarse_grid(nd.mg.generate(1002))
        for s, g in nd.problems(free, random.Random(2), 4):
            self.assertEqual(len(nd.dijkstra(free, s, g)) - 1, nd.astar_expansions(free, s, g)[0])

    def test_a_wall_makes_the_path_go_round(self):
        free = open_room()
        free[1:9, 6] = False
        p = nd.dijkstra(free, (2, 2), (2, 10))
        self.assertEqual(p[0], (2, 2))
        self.assertEqual(p[-1], (2, 10))
        self.assertTrue(all(free[c] for c in p))
        self.assertGreater(len(p) - 1, 8)


@unittest.skipUnless(HAVE_TORCH, "PyTorch not installed")
class TestSearch(unittest.TestCase):
    def setUp(self):
        import neural_astar as na
        self.na = na

    def _batch(self, cases):
        import torch
        maps = torch.tensor(np.array([f.astype(np.float32) for f, _s, _g in cases]))
        starts, goals = torch.zeros_like(maps), torch.zeros_like(maps)
        for b, (_f, s, g) in enumerate(cases):
            starts[b, s[0], s[1]] = 1.0
            goals[b, g[0], g[1]] = 1.0
        return maps, starts, goals

    def test_vanilla_is_optimal_on_warehouse_grids(self):
        cases = []
        for seed in (1003, 1004):
            free = nd.coarse_grid(nd.mg.generate(seed))
            cases += [(free, s, g) for s, g in nd.problems(free, random.Random(seed), 3)]
        maps, starts, goals = self._batch(cases)
        hist, paths, solved, length = self.na.vanilla(maps, starts, goals)
        self.assertTrue(bool(solved.all()))
        for b, (free, s, g) in enumerate(cases):
            opt = len(nd.dijkstra(free, s, g)) - 1
            self.assertEqual(int(length[b]), opt)
            self.assertEqual(int(paths[b].sum()), opt + 1)
            self.assertTrue(bool((paths[b].numpy()[~free] == 0).all()))

    def test_best_first_finds_a_path(self):
        free = open_room()
        free[1:9, 6] = False
        maps, starts, goals = self._batch([(free, (2, 2), (2, 10))])
        _h, _p, solved, length = self.na.vanilla(maps, starts, goals, g_ratio=0.0)
        self.assertTrue(bool(solved[0]))
        self.assertGreaterEqual(int(length[0]), len(nd.dijkstra(free, (2, 2), (2, 10))) - 1)

    def test_the_encoder_learns_through_the_search(self):
        import torch
        torch.manual_seed(0)
        free = nd.coarse_grid(nd.mg.generate(1005))
        cases = [(free, s, g) for s, g in nd.problems(free, random.Random(5), 2)]
        maps, starts, goals = self._batch(cases)
        path = torch.zeros_like(maps)
        for b, (f, s, g) in enumerate(cases):
            for c in nd.dijkstra(f, s, g):
                path[b, c[0], c[1]] = 1.0
        enc = self.na.Encoder()
        cost = enc(maps, starts, goals)
        self.assertEqual(tuple(cost.shape), tuple(maps.shape))
        hist, _p, _s, _l = self.na.search(cost, maps, starts, goals, tmax=0.25)
        loss = (hist - path).abs().mean()
        loss.backward()
        grads = [p.grad.abs().sum().item() for p in enc.parameters() if p.grad is not None]
        self.assertTrue(grads and sum(grads) > 0.0)


if __name__ == "__main__":
    unittest.main()
