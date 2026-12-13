using System.Collections.Generic;
using System.IO;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// The worker path maths, the seeded offset and the reset message of ADR-019. The vectors are the same as in
/// ros1/warehouse_eval/test/test_scenario_spec.py, so Python and C# cannot drift apart.
/// </summary>
public class NpcPathTests
{
    private static NpcWorkerSpec Worker(string mode, params float[][] points)
    {
        var spec = new NpcWorkerSpec
        {
            name = "w", speed_mps = 0.5f, radius_m = 0.15f, mode = mode, start_trigger = "robot_departs",
            waypoints = new List<NpcWaypoint>()
        };
        foreach (float[] p in points)
        {
            spec.waypoints.Add(new NpcWaypoint { x = p[0], y = p[1], dwell_s = p.Length > 2 ? p[2] : 0f });
        }
        return spec;
    }

    [Test]
    public void Seeded_values_match_the_python_vectors()
    {
        Assert.AreEqual(0.330931, NpcPath.SeededUnit(0, 0), 1e-6);
        Assert.AreEqual(0.27441, NpcPath.SeededUnit(7, 0), 1e-6);
        Assert.AreEqual(0.352948, NpcPath.SeededUnit(7, 1), 1e-6);
        Assert.AreEqual(0.479139, NpcPath.SeededUnit(1, 0), 1e-6);
        Assert.AreEqual(0.875656, NpcPath.SeededUnit(int.MaxValue, 5), 1e-6);
    }

    [Test]
    public void The_robot_within_trigger_matches_the_python_vectors()
    {
        // ADR-066; the same vectors as test_the_robot_within_trigger_is_seeded_and_pinned in test_scenario_spec.py (the
        // fields are float in C#, so 1e-6)
        NpcWorkerSpec w = Worker("once", new[] { -1.88f, -2.8f }, new[] { -2.67f, -1.48f });
        w.start_trigger = "robot_within";
        w.trigger_m = 0.922f;
        w.trigger_jitter_m = 0.3f;
        Assert.AreEqual(0.6349805340431631, NpcPath.TriggerDistance(w, 1001, 0), 1e-6);
        Assert.AreEqual(1.012004029683769, NpcPath.TriggerDistance(w, 3001, 0), 1e-6);
        Assert.AreEqual(0.684984458403662, NpcPath.TriggerDistance(w, 7, 2), 1e-6);
    }

    [Test]
    public void The_robot_passes_trigger_matches_the_python_vectors()
    {
        // ADR-066 amendment 1; the same vectors as test_robot_passes_fires_once_the_robot_crosses_the_seeded_line
        NpcWorkerSpec w = Worker("once", new[] { -1.88f, -2.8f }, new[] { -2.67f, -1.48f });
        w.start_trigger = "robot_passes";
        w.trigger_x = -0.9454f;
        w.trigger_y = -2.0546f;
        w.trigger_dx = -0.97335f;
        w.trigger_dy = -0.229323f;
        w.trigger_jitter_m = 0.3f;
        Assert.IsTrue(NpcPath.StandsUntilTriggered(w));
        Assert.IsFalse(NpcPath.Triggered(w, 1001, 0, -0.5486, -2.2693));
        Assert.IsTrue(NpcPath.Triggered(w, 1001, 0, -0.6459, -2.2923));
        Assert.IsFalse(NpcPath.Triggered(w, 3001, 0, -0.9155, -2.3558));
        Assert.IsTrue(NpcPath.Triggered(w, 3001, 0, -1.0129, -2.3787));
        w.start_trigger = "robot_departs";
        Assert.IsFalse(NpcPath.StandsUntilTriggered(w));
        Assert.IsFalse(NpcPath.Triggered(w, 1001, 0, -5.0, -3.0));
    }

    [Test]
    public void A_held_spec_worker_stands_at_its_first_waypoint()
    {
        var go = new GameObject("npc_hold");
        try
        {
            var mover = go.AddComponent<NpcMover>();
            mover.InitFromSpec(new NpcPath(Worker("once", new[] { 1f, 2f }, new[] { 3f, 2f })), 4f, 1f);
            mover.Holding = true;
            Assert.AreEqual(1f, mover.RosPosition.Value.x, 1e-4);
            Assert.AreEqual(2f, mover.RosPosition.Value.y, 1e-4);
        }
        finally
        {
            Object.DestroyImmediate(go);
        }
    }

    [Test]
    public void Start_delay_is_the_base_plus_the_seeded_share_of_the_jitter()
    {
        NpcWorkerSpec w = Worker("once", new[] { 0f, 0f }, new[] { 1f, 0f });
        w.start_delay_s = 2f;
        w.start_jitter_s = 4f;
        Assert.AreEqual(2.0 + 4.0 * 0.27441, NpcPath.StartDelay(w, 7, 0), 1e-5);
        w.start_jitter_s = 0f;
        Assert.AreEqual(2.0, NpcPath.StartDelay(w, 99, 3), 1e-9);
    }

    [Test]
    public void A_once_worker_walks_then_holds_the_last_waypoint()
    {
        var path = new NpcPath(Worker("once", new[] { 0f, 0f }, new[] { 3f, 0f }));
        Assert.AreEqual(6f, path.Duration(), 1e-4);
        Assert.AreEqual(0f, path.PositionAt(0f).x, 1e-4);
        Assert.AreEqual(1.5f, path.PositionAt(3f).x, 1e-4);
        Assert.AreEqual(3f, path.PositionAt(6f).x, 1e-4);
        Assert.AreEqual(3f, path.PositionAt(600f).x, 1e-4);
        Assert.AreEqual(0f, path.PositionAt(-5f).x, 1e-4);
    }

    [Test]
    public void A_dwell_holds_the_worker_then_it_walks_on()
    {
        var path = new NpcPath(Worker("once", new[] { 0f, 0f }, new[] { 3f, 0f, 4f }, new[] { 3f, 3f }));
        Assert.AreEqual(0f, path.PositionAt(9.99f).y, 1e-4);
        Assert.AreEqual(1.5f, path.PositionAt(13f).y, 1e-4);
        Assert.AreEqual(3f, path.PositionAt(16f).y, 1e-4);
    }

    [Test]
    public void A_forever_dwell_never_leaves()
    {
        var path = new NpcPath(Worker("once", new[] { 0f, 0f }, new[] { 3f, 0f, -1f }, new[] { 3f, 3f }));
        Assert.AreEqual(3f, path.PositionAt(1e6f).x, 1e-4);
        Assert.AreEqual(0f, path.PositionAt(1e6f).y, 1e-4);
        Assert.IsTrue(float.IsInfinity(path.Duration()));
    }

    [Test]
    public void Pingpong_goes_there_and_back()
    {
        var path = new NpcPath(Worker("pingpong", new[] { 0f, 0f }, new[] { 3f, 0f }));
        Assert.AreEqual(12f, path.Duration(), 1e-4);
        Assert.AreEqual(1.5f, path.PositionAt(9f).x, 1e-4);
        Assert.AreEqual(0f, path.PositionAt(12f).x, 1e-4);
        Assert.AreEqual(1.5f, path.PositionAt(15f).x, 1e-4);
    }

    [Test]
    public void Pingpong_with_three_waypoints_revisits_the_middle_one()
    {
        var path = new NpcPath(Worker("pingpong", new[] { 0f, 0f }, new[] { 1f, 0f }, new[] { 1f, 1f }));
        Assert.AreEqual(8f, path.Duration(), 1e-4);
        Assert.AreEqual(1f, path.PositionAt(4f).y, 1e-4);
        Assert.AreEqual(0f, path.PositionAt(6f).y, 1e-4);
        Assert.AreEqual(0.5f, path.PositionAt(7f).x, 1e-4);
    }

    [Test]
    public void Heading_points_along_the_leg_and_is_zero_when_the_worker_stands()
    {
        var path = new NpcPath(Worker("once", new[] { 0f, 0f }, new[] { 3f, 0f }));
        Assert.AreEqual(1f, path.HeadingAt(1f).x, 1e-4);
        Assert.AreEqual(0f, path.HeadingAt(100f).magnitude, 1e-4);
    }

    [Test]
    public void A_bad_worker_is_refused()
    {
        Assert.Throws<System.ArgumentException>(() => new NpcPath(Worker("loop", new[] { 0f, 0f }, new[] { 1f, 0f })));
        Assert.Throws<System.ArgumentException>(() => new NpcPath(Worker("once", new[] { 0f, 0f })));
        NpcWorkerSpec still = Worker("once", new[] { 0f, 0f }, new[] { 1f, 0f });
        still.speed_mps = 0f;
        Assert.Throws<System.ArgumentException>(() => new NpcPath(still));
    }

    [Test]
    public void A_plain_id_has_no_seed()
    {
        string id; bool hasSeed; int seed; string error;
        Assert.IsTrue(ResetRequest.TryParse("  S-04\n", out id, out hasSeed, out seed, out error));
        Assert.AreEqual("S-04", id);
        Assert.IsFalse(hasSeed);
    }

    [Test]
    public void A_seeded_id_is_split()
    {
        string id; bool hasSeed; int seed; string error;
        Assert.IsTrue(ResetRequest.TryParse("S-06?seed=7", out id, out hasSeed, out seed, out error));
        Assert.AreEqual("S-06", id);
        Assert.IsTrue(hasSeed);
        Assert.AreEqual(7, seed);
        Assert.IsTrue(ResetRequest.TryParse("S-00c?seed=0", out id, out hasSeed, out seed, out error));
        Assert.AreEqual(0, seed);
    }

    [Test]
    public void The_box_option_is_read_after_the_seed()
    {
        string id; bool hasSeed; int seed; bool boxOn; string error;
        Assert.IsTrue(ResetRequest.TryParse("S-04?seed=1001&box=on", out id, out hasSeed, out seed, out boxOn, out error));
        Assert.AreEqual("S-04", id);
        Assert.IsTrue(hasSeed);
        Assert.AreEqual(1001, seed);
        Assert.IsTrue(boxOn);
        Assert.IsTrue(ResetRequest.TryParse("S-04?seed=1001&box=off", out id, out hasSeed, out seed, out boxOn, out error));
        Assert.IsFalse(boxOn);
        Assert.IsTrue(ResetRequest.TryParse("S-04?seed=1001", out id, out hasSeed, out seed, out boxOn, out error));
        Assert.IsFalse(boxOn);
        Assert.IsTrue(ResetRequest.TryParse("S-04", out id, out hasSeed, out seed, out boxOn, out error));
        Assert.IsFalse(hasSeed);
        Assert.IsFalse(boxOn);
    }

    [Test]
    public void A_box_option_without_a_seed_or_with_another_value_is_refused()
    {
        string[] bad = { "S-04?box=on", "S-04?box=on&seed=1", "S-04?seed=1&box=maybe", "S-04?seed=1&box=", "S-04?seed=1&", "S-04?seed=1&box=on&x=1" };
        foreach (string text in bad)
        {
            string id; bool hasSeed; int seed; bool boxOn; string error;
            Assert.IsFalse(ResetRequest.TryParse(text, out id, out hasSeed, out seed, out boxOn, out error), text);
            Assert.IsNotEmpty(error, text);
        }
    }

    [Test]
    public void The_mix_option_is_read_after_the_seed_in_any_order_with_the_box()
    {
        // the same cases as test_the_mix_option_comes_after_the_seed in test_scenario_spec.py
        string id; bool hasSeed; int seed; bool boxOn; string mix; string error;
        Assert.IsTrue(ResetRequest.TryParse("S-13?seed=4&mix=realistic", out id, out hasSeed, out seed, out boxOn, out mix, out error));
        Assert.AreEqual("S-13", id);
        Assert.AreEqual(4, seed);
        Assert.IsFalse(boxOn);
        Assert.AreEqual("realistic", mix);
        Assert.IsTrue(ResetRequest.TryParse("S-04?seed=1&box=on&mix=stress", out id, out hasSeed, out seed, out boxOn, out mix, out error));
        Assert.IsTrue(boxOn);
        Assert.AreEqual("stress", mix);
        Assert.IsTrue(ResetRequest.TryParse("S-04?seed=1&mix=blind&box=off", out id, out hasSeed, out seed, out boxOn, out mix, out error));
        Assert.IsFalse(boxOn);
        Assert.AreEqual("blind", mix);
        Assert.IsTrue(ResetRequest.TryParse("S-06?seed=7&box=on", out id, out hasSeed, out seed, out boxOn, out mix, out error));
        Assert.IsNull(mix, "no mix: every worker walks its script, as before");
        Assert.IsTrue(ResetRequest.TryParse("S-04", out id, out hasSeed, out seed, out boxOn, out mix, out error));
        Assert.IsNull(mix);
        // the older overloads read the mix and ignore it
        Assert.IsTrue(ResetRequest.TryParse("S-06?seed=7&mix=stress", out id, out hasSeed, out seed, out boxOn, out error));
        Assert.AreEqual(7, seed);
    }

    [Test]
    public void A_mix_option_without_a_seed_twice_or_with_another_value_is_refused()
    {
        string[] bad = { "S-04?mix=stress", "S-04?seed=1&mix=mixed", "S-04?seed=1&mix=", "S-04?seed=1&mix=stress&mix=blind",
                         "S-04?seed=1&box=on&box=off", "S-04?seed=1&box=on&mix=stress&x=1", "S-04?seed=1&mix=Stress" };
        foreach (string text in bad)
        {
            string id; bool hasSeed; int seed; bool boxOn; string mix; string error;
            Assert.IsFalse(ResetRequest.TryParse(text, out id, out hasSeed, out seed, out boxOn, out mix, out error), text);
            Assert.IsNotEmpty(error, text);
        }
    }

    [Test]
    public void Malformed_reset_messages_are_refused_with_a_reason()
    {
        string[] bad = { "S-04?seed=-1", "S-04?seed=", "S-04?seed=x", "?seed=3", "S-04?x=1", "S-04?seed=1&seed=2", "S-04?", "S-04?seed=1234567890" };
        foreach (string text in bad)
        {
            string id; bool hasSeed; int seed; string error;
            Assert.IsFalse(ResetRequest.TryParse(text, out id, out hasSeed, out seed, out error), text);
            Assert.IsNotEmpty(error, text);
        }
    }

    [Test]
    public void The_exported_scenarios_json_parses_and_every_worker_has_a_valid_path()
    {
        string path = Path.Combine(Application.streamingAssetsPath, "scenarios.json");
        Assert.IsTrue(File.Exists(path), path);
        ScenarioFile file = ScenarioFile.FromJson(File.ReadAllText(path));

        Assert.IsNotNull(file.Find("S-04"));
        Assert.IsNotNull(file.Find("s-06"), "the lookup ignores case");
        Assert.IsNull(file.Find("S-99"));
        Assert.AreEqual(0, file.Find("S-00c").workers.Count);
        Assert.AreEqual(2, file.Find("S-08").workers.Count);
        foreach (ScenarioEntry entry in file.scenarios)
        {
            foreach (NpcWorkerSpec w in entry.workers) Assert.DoesNotThrow(() => new NpcPath(w), entry.id + " " + w.name);
        }

        // S-04 is the old hardcoded line: ROS (0, 1.5) to (0, -1.5) at 0.5 m/s, a 6 s leg.
        var s04 = new NpcPath(file.Find("S-04").workers[0]);
        Assert.AreEqual(1.5f, s04.PositionAt(0f).y, 1e-3);
        Assert.AreEqual(-1.5f, s04.PositionAt(6f).y, 1e-3);
    }

    [Test]
    public void A_file_with_another_schema_is_refused()
    {
        Assert.Throws<System.FormatException>(() => ScenarioFile.FromJson("{\"schema\":2,\"scenarios\":[]}"));
        Assert.Throws<System.FormatException>(() => ScenarioFile.FromJson("{\"schema\":1}"));
    }

    [Test]
    public void A_spec_worker_stands_at_its_first_waypoint_in_unity_coordinates_before_it_moves()
    {
        // ROS (x, y) -> Unity (X = -y * scale, Z = x * scale)
        var go = new GameObject("npc_test");
        try
        {
            var mover = go.AddComponent<NpcMover>();
            mover.InitFromSpec(new NpcPath(Worker("once", new[] { 1f, 2f }, new[] { 3f, 2f })), 4f, 1f);
            Assert.AreEqual(-8f, go.transform.position.x, 1e-3);
            Assert.AreEqual(1f, go.transform.position.y, 1e-3);
            Assert.AreEqual(4f, go.transform.position.z, 1e-3);
            Assert.AreEqual(1f, mover.RosPosition.Value.x, 1e-3);
            Assert.AreEqual(2f, mover.RosPosition.Value.y, 1e-3);
        }
        finally
        {
            Object.DestroyImmediate(go);
        }
    }

    [Test]
    public void A_legacy_worker_has_no_spec_position()
    {
        var go = new GameObject("npc_legacy");
        try
        {
            Assert.IsFalse(go.AddComponent<NpcMover>().RosPosition.HasValue);
        }
        finally
        {
            Object.DestroyImmediate(go);
        }
    }
}
