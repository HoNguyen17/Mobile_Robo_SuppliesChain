using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// Rule R1 of ADR-065: the C# reactive worker against the Python one. The golden trajectories and the seeded draws are
/// written by ros1/warehouse_eval/src/warehouse_eval/worker_golden.py (python3 -m warehouse_eval.worker_golden --write);
/// a Python test keeps that file up to date with worker_model.py.
/// </summary>
public class ReactiveWorkerTests
{
    private const double ToleranceM = 0.005;

#pragma warning disable 0649   // filled by JsonUtility
    [Serializable]
    private class GoldenFile
    {
        public int schema;
        public double dt;
        public int steps;
        public int record_every;
        public double free_clearance_m;
        public List<GoldenCase> cases;
        public GoldenDraws draws;
    }

    [Serializable]
    private class GoldenCase
    {
        public string name;
        public NpcWorkerSpec worker;
        public int seed;
        public int index;
        public string mix;
        public string sight;
        public double[] racks;
        public double[] robot;
        public double look_s;          // ADR-065 amendment 1: the worker stands and looks this long first (0: none)
        public string expected_class;
        public double[] expected;
    }

    [Serializable]
    private class GoldenDraws
    {
        public int[] seeds;
        public int[] indices;
        public string[] mixes;
        public int[] classes;
        public long[] values_nano;
    }
#pragma warning restore 0649

    private static GoldenFile golden;

    private static GoldenFile Golden()
    {
        if (golden != null) return golden;
        string path = Path.Combine(Application.dataPath, "Tests", "EditMode", "Fixtures", "reactive_worker_golden.json");
        Assert.IsTrue(File.Exists(path), path + " is missing: run python3 -m warehouse_eval.worker_golden --write");
        golden = JsonUtility.FromJson<GoldenFile>(File.ReadAllText(path));
        Assert.AreEqual(1, golden.schema, "fixture schema");
        Assert.IsNotNull(golden.cases);
        Assert.Greater(golden.cases.Count, 0);
        return golden;
    }

    // ---- the case geometry, the same arithmetic as worker_golden.py ----

    private static void RobotAt(double[] keys, double t, out double x, out double y)
    {
        if (t <= keys[0])
        {
            x = keys[1];
            y = keys[2];
            return;
        }
        for (int k = 0; k < keys.Length / 3 - 1; k++)
        {
            double t0 = keys[3 * k], t1 = keys[3 * k + 3];
            if (t < t1)
            {
                double u = (t - t0) / (t1 - t0);
                x = keys[3 * k + 1] + (keys[3 * k + 4] - keys[3 * k + 1]) * u;
                y = keys[3 * k + 2] + (keys[3 * k + 5] - keys[3 * k + 2]) * u;
                return;
            }
        }
        x = keys[keys.Length - 2];
        y = keys[keys.Length - 1];
    }

    private static bool RectFree(double[] racks, double clearance, double x, double y)
    {
        for (int k = 0; k + 3 < racks.Length; k += 4)
        {
            if (racks[k] - clearance <= x && x <= racks[k + 2] + clearance &&
                racks[k + 1] - clearance <= y && y <= racks[k + 3] + clearance) return false;
        }
        return true;
    }

    private static bool SegmentHits(double ax, double ay, double bx, double by, double x0, double y0, double x1, double y1)
    {
        double dx = bx - ax, dy = by - ay;
        double lo = 0.0, hi = 1.0;
        double[] ps = { -dx, dx, -dy, dy };
        double[] qs = { ax - x0, x1 - ax, ay - y0, y1 - ay };
        for (int k = 0; k < 4; k++)
        {
            double p = ps[k], q = qs[k];
            if (p == 0.0)
            {
                if (q < 0.0) return false;
            }
            else
            {
                double r = q / p;
                if (p < 0.0)
                {
                    if (r > hi) return false;
                    if (r > lo) lo = r;
                }
                else
                {
                    if (r < lo) return false;
                    if (r < hi) hi = r;
                }
            }
        }
        return true;
    }

    private static bool LineClear(double[] racks, double ax, double ay, double bx, double by)
    {
        for (int k = 0; k + 3 < racks.Length; k += 4)
        {
            if (SegmentHits(ax, ay, bx, by, racks[k], racks[k + 1], racks[k + 2], racks[k + 3])) return false;
        }
        return true;
    }

    // ---- R1: trajectories ----

    [Test]
    public void Every_golden_trajectory_is_matched_within_5_mm()
    {
        GoldenFile g = Golden();
        var failures = new StringBuilder();
        double worstAll = 0.0;
        foreach (GoldenCase c in g.cases)
        {
            WorkerReaction reaction = string.IsNullOrEmpty(c.mix) ? null : ReactiveWorker.SeededReaction(c.seed, c.index, c.mix);
            var w = new ReactiveWorker(c.worker, reaction);
            Assert.AreEqual(c.expected_class, w.Class, c.name + ": class of the seeded draw");

            double[] racks = c.racks ?? new double[0];
            double clearance = g.free_clearance_m;
            ReactiveWorker.FreeAt free = (x, y) => RectFree(racks, clearance, x, y);
            ReactiveWorker.LineOfSight sees = null;   // "none": sees through everything (before ADR-065)
            if (c.sight == "grid") sees = (ax, ay, bx, by) => LineClear(racks, ax, ay, bx, by);

            Assert.AreEqual(2 * (g.steps / g.record_every), c.expected.Length, c.name + ": recorded positions");
            double worst = 0.0;
            int worstStep = -1;
            int look = (int)Math.Round(c.look_s / g.dt);   // worker_golden.run: steps the worker stands and looks first
            for (int k = 0; k < g.steps; k++)
            {
                double t = k * g.dt;
                double rx, ry, px, py;
                RobotAt(c.robot, t, out rx, out ry);
                if (k < look)
                {
                    w.Look(t, rx, ry, sees);
                    w.PositionAt(0.0, out px, out py);
                }
                else
                {
                    if (k == look && look > 0) w.Started(look * g.dt);
                    w.Step(t - look * g.dt, g.dt, rx, ry, free, sees, out px, out py);
                }
                if (k % g.record_every != 0) continue;
                int r = 2 * (k / g.record_every);
                double dev = Math.Sqrt((px - c.expected[r]) * (px - c.expected[r]) + (py - c.expected[r + 1]) * (py - c.expected[r + 1]));
                if (dev > worst)
                {
                    worst = dev;
                    worstStep = k;
                }
            }
            worstAll = Math.Max(worstAll, worst);
            if (worst > ToleranceM)
                failures.AppendFormat("{0}: {1:F4} m at t = {2:F2} s\n", c.name, worst, worstStep * g.dt);
        }
        Debug.Log($"ReactiveWorker parity: {g.cases.Count} golden cases, worst deviation {worstAll * 1000.0:F3} mm");
        Assert.IsEmpty(failures.ToString(), "cases off by more than 5 mm:\n" + failures);
    }

    // ---- R1: the seeded draw ----

    [Test]
    public void The_seeded_draw_gives_the_python_class_and_numbers_for_1000_pairs_in_each_mix()
    {
        GoldenDraws d = Golden().draws;
        Assert.IsNotNull(d);
        int pairs = d.seeds.Length;
        Assert.AreEqual(1000, pairs);
        Assert.AreEqual(pairs, d.indices.Length);
        CollectionAssert.AreEquivalent(ReactiveWorker.Mixes, d.mixes);
        Assert.AreEqual(pairs * d.mixes.Length, d.classes.Length);
        Assert.AreEqual(4 * d.classes.Length, d.values_nano.Length);

        int wrong = 0;
        string first = null;
        for (int m = 0; m < d.mixes.Length; m++)
        {
            for (int p = 0; p < pairs; p++)
            {
                int row = m * pairs + p;
                string cls = ReactiveWorker.SeededClass(d.seeds[p], d.indices[p], d.mixes[m]);
                WorkerReaction r = ReactiveWorker.SeededReaction(d.seeds[p], d.indices[p], d.mixes[m]);
                long[] got = r == null
                    ? new long[4]
                    : new[] { Nano(r.LookM), Nano(r.DelayS), Nano(r.GapM), Nano(r.SideM) };
                bool same = cls == ReactiveWorker.Classes[d.classes[row]] && (r == null) == (d.classes[row] == 2);
                for (int j = 0; j < 4; j++) same &= got[j] == d.values_nano[4 * row + j];
                if (same) continue;
                wrong++;
                if (first == null) first = $"{d.mixes[m]} seed {d.seeds[p]} index {d.indices[p]}";
            }
        }
        Assert.AreEqual(0, wrong, "pairs that differ from Python, first: " + first);
    }

    /// <summary>The value in nanounits, rounded half to even like Python's round().</summary>
    private static long Nano(double v)
    {
        return (long)Math.Round(v * 1e9, MidpointRounding.ToEven);
    }

    [Test]
    public void The_mixes_have_their_shares()
    {
        foreach (string mix in ReactiveWorker.Mixes)
        {
            double[] shares = ReactiveWorker.MixShares(mix);
            var counts = new int[3];
            const int n = 20000;
            for (int s = 0; s < n; s++) counts[Array.IndexOf(ReactiveWorker.Classes, ReactiveWorker.SeededClass(s, s % 7, mix))]++;
            for (int k = 0; k < 3; k++) Assert.AreEqual(shares[k], counts[k] / (double)n, 0.01, mix + " " + ReactiveWorker.Classes[k]);
        }
        Assert.IsNull(ReactiveWorker.SeededReaction(3, 0, "blind"));
        Assert.Throws<ArgumentException>(() => ReactiveWorker.SeededClass(1, 0, "mixed"));
        Assert.IsTrue(ReactiveWorker.IsMix("stress"));
        Assert.IsFalse(ReactiveWorker.IsMix("scripted"));
    }

    [Test]
    public void A_drawn_reaction_lies_in_the_range_of_its_class()
    {
        for (int s = 0; s < 500; s++)
        {
            WorkerReaction r = ReactiveWorker.SeededReaction(s, 1, "realistic");
            if (r == null) continue;
            bool distracted = r.Class == "distracted";
            Assert.That(r.LookM, Is.InRange(distracted ? 1.0 : 1.8, distracted ? 1.8 : 3.0));
            Assert.That(r.DelayS, Is.InRange(distracted ? 1.0 : 0.3, distracted ? 2.0 : 1.0));
            Assert.That(r.GapM, Is.InRange(0.25, 0.6));
            Assert.That(r.SideM, Is.InRange(0.0, 0.4));
        }
    }

    // ---- the double-precision walk against NpcPath ----

    [Test]
    public void The_double_precision_walk_matches_NpcPath_on_every_exported_worker()
    {
        string path = Path.Combine(Application.streamingAssetsPath, "scenarios.json");
        Assert.IsTrue(File.Exists(path), path);
        ScenarioFile file = ScenarioFile.FromJson(File.ReadAllText(path));
        int workers = 0;
        foreach (ScenarioEntry entry in file.scenarios)
        {
            foreach (NpcWorkerSpec spec in entry.workers)
            {
                var single = new NpcPath(spec);
                var dbl = new ReactiveWorker(spec, null);
                for (float t = 0f; t < 120f; t += 0.37f)
                {
                    Vector2 a = single.PositionAt(t);
                    double x, y;
                    dbl.PositionAt(t, out x, out y);
                    Assert.AreEqual(a.x, x, 1e-3, $"{entry.id} {spec.name} t={t}");
                    Assert.AreEqual(a.y, y, 1e-3, $"{entry.id} {spec.name} t={t}");
                }
                workers++;
            }
        }
        Assert.Greater(workers, 0);
    }

    [Test]
    public void A_worker_with_no_reaction_walks_its_script_whatever_the_robot_does()
    {
        var spec = new NpcWorkerSpec
        {
            name = "w", speed_mps = 0.5f, radius_m = 0.15f, mode = "once", start_trigger = "reset",
            waypoints = new List<NpcWaypoint> { new NpcWaypoint { x = 0f, y = 0f }, new NpcWaypoint { x = 3f, y = 0f } }
        };
        var w = new ReactiveWorker(spec, null);
        double x, y;
        w.Step(3.0, 0.02, 1.5, 0.0, null, (a, b, c, d) => true, out x, out y);
        Assert.AreEqual(1.5, x, 1e-9);
        Assert.AreEqual(0.0, y, 1e-9);
        Assert.AreEqual("non-reactive", w.Class);
    }

    [Test]
    public void A_reactive_worker_with_nobody_near_walks_exactly_as_the_script()
    {
        var spec = new NpcWorkerSpec
        {
            name = "w", speed_mps = 0.8f, radius_m = 0.15f, mode = "once", start_trigger = "reset",
            waypoints = new List<NpcWaypoint> { new NpcWaypoint { x = 0f, y = 0f }, new NpcWaypoint { x = 4f, y = 2f } }
        };
        var w = new ReactiveWorker(spec, ReactiveWorker.SeededReaction(4, 0, "realistic"));
        var script = new ReactiveWorker(spec, null);
        for (int k = 0; k < 800; k++)
        {
            double t = k * 0.01, x, y, sx, sy;
            w.Step(t, 0.01, 50.0, 50.0, null, (a, b, c, d) => true, out x, out y);
            script.PositionAt(t, out sx, out sy);
            Assert.AreEqual(sx, x, 1e-9, "t=" + t);
            Assert.AreEqual(sy, y, 1e-9, "t=" + t);
        }
    }
}
