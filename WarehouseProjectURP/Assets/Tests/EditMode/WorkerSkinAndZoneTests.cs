using System.Collections.Generic;
using NUnit.Framework;
using UnityEngine;

/// <summary>
/// ADR-088: the worker body (no collider, scale, gait), the zone a reacting worker keeps out of while the arm works, and
/// the read-only PointAhead added to ReactiveWorker (Step unchanged, so the golden trajectories of ADR-065 R1 hold).
/// The pure tests run without the engine; the body tests need it (Unity Test Runner).
/// </summary>
public class WorkerSkinAndZoneTests
{
    // ---- KeepOutZone (pure) ----

    [Test]
    public void No_zone_holds_nobody()
    {
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(2.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.15));
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(2.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0, 0.15));
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(2.0, 0.0, 1.0, 0.0, 0.0, 0.0, double.NaN, 0.15));
    }

    [Test]
    public void A_worker_about_to_enter_waits_at_the_edge()
    {
        // edge = 1.0 + 0.15: at 1.20 m now, 1.14 m next
        Assert.IsTrue(KeepOutZone.WaitsAtEdge(1.20, 0.0, 1.14, 0.0, 0.0, 0.0, 1.0, 0.15));
        // exactly on the edge counts as outside
        Assert.IsTrue(KeepOutZone.WaitsAtEdge(1.15, 0.0, 1.10, 0.0, 0.0, 0.0, 1.0, 0.15));
    }

    [Test]
    public void A_worker_walking_past_or_away_is_not_held()
    {
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(1.20, 0.0, 1.30, 0.0, 0.0, 0.0, 1.0, 0.15));   // walking away
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(0.0, 2.0, 0.06, 2.0, 0.0, 0.0, 1.0, 0.15));    // passing outside
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(1.30, 0.0, 1.20, 0.0, 0.0, 0.0, 1.0, 0.15));   // still outside next
    }

    [Test]
    public void A_worker_already_inside_walks_on()
    {
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(0.8, 0.0, 0.7, 0.0, 0.0, 0.0, 1.0, 0.15));
    }

    [Test]
    public void The_zone_moves_with_its_centre()
    {
        Assert.IsTrue(KeepOutZone.WaitsAtEdge(3.20, 1.0, 3.14, 1.0, 2.0, 1.0, 1.0, 0.15));
        Assert.IsFalse(KeepOutZone.WaitsAtEdge(3.20, 1.0, 3.14, 1.0, 0.0, 0.0, 1.0, 0.15));
    }

    // ---- ReactiveWorker.PointAhead (pure, read only) ----

    private static NpcWorkerSpec Spec()
    {
        return new NpcWorkerSpec
        {
            name = "w", speed_mps = 0.3f, radius_m = 0.15f, mode = "pingpong", start_trigger = "reset",
            waypoints = new List<NpcWaypoint>
            {
                new NpcWaypoint { x = 0f, y = 4f, dwell_s = 2.2f },
                new NpcWaypoint { x = 0f, y = -4f, dwell_s = 2.2f },
            },
        };
    }

    private static WorkerReaction Reaction()
    {
        return new WorkerReaction { Class = "reactive", LookM = 2.0, DelayS = 0.5, GapM = 0.4, SideM = 0.2 };
    }

    [Test]
    public void PointAhead_is_the_walk_ahead_of_the_clock()
    {
        var w = new ReactiveWorker(Spec(), Reaction());
        double x, y, ax, ay, ex, ey;
        for (int i = 0; i < 200; i++) w.Step(i * 0.02, 0.02, 1e6, 1e6, null, null, out x, out y);
        w.PointAhead(0.2, out ax, out ay);
        w.PositionAt(w.Clock + 0.2, out ex, out ey);   // no robot near: no sideways offset
        Assert.AreEqual(ex, ax, 1e-9);
        Assert.AreEqual(ey, ay, 1e-9);
        Assert.IsTrue(w.HasStarted);
        Assert.AreEqual(0.15, w.RadiusM, 1e-6);
    }

    [Test]
    public void PointAhead_changes_nothing()
    {
        var a = new ReactiveWorker(Spec(), Reaction());
        var b = new ReactiveWorker(Spec(), Reaction());
        double ax = 0, ay = 0, bx = 0, by = 0, px, py;
        // a robot standing on the crosswalk, so the workers react (slow down, step aside)
        for (int i = 0; i < 1500; i++)
        {
            double t = i * 0.02;
            a.Step(t, 0.02, 0.3, 0.5, null, null, out ax, out ay);
            b.PointAhead(KeepOutZone.ProbeS, out px, out py);
            b.Step(t, 0.02, 0.3, 0.5, null, null, out bx, out by);
            Assert.AreEqual(ax, bx, 0.0, "x at step " + i);
            Assert.AreEqual(ay, by, 0.0, "y at step " + i);
        }
        Assert.AreEqual(a.Clock, b.Clock, 0.0);
        Assert.AreEqual(a.Side, b.Side, 0.0);
    }

    [Test]
    public void A_worker_that_never_stepped_has_not_started()
    {
        Assert.IsFalse(new ReactiveWorker(Spec(), Reaction()).HasStarted);
    }

    // ---- WorkerSkin numbers (pure) ----

    [Test]
    public void The_body_is_scaled_to_the_capsule_top()
    {
        Assert.AreEqual(3.0f / 2.05f, WorkerSkin.ScaleFor(3.0f), 1e-6f);
        // shoulders (0.32 + 0.06 units at scale 1) stay inside the 0.15 m capsule at scale 4 Unity units per metre
        float shoulderM = (0.32f + 0.06f) * WorkerSkin.ScaleFor(3.0f) / 4f;
        Assert.Less(shoulderM, 0.15f);
    }

    [Test]
    public void The_gait_follows_the_walking_speed()
    {
        Assert.AreEqual(4.2f, WorkerSkin.GaitFrequency(0.6f), 1e-5f);
        Assert.AreEqual(4.2f * 0.4f, WorkerSkin.GaitFrequency(0.05f), 1e-5f);
        Assert.AreEqual(4.2f * 1.8f, WorkerSkin.GaitFrequency(3.0f), 1e-5f);
    }

    // ---- WorkerSkin on a capsule (needs the engine) ----

    private static GameObject Capsule()
    {
        GameObject go = GameObject.CreatePrimitive(PrimitiveType.Capsule);
        go.transform.position = new Vector3(0f, 1f, 0f);
        go.transform.localScale = new Vector3(1.2f, 2.0f, 1.2f);   // a scenario worker: 0.15 m radius at scale 4
        return go;
    }

    [Test]
    public void The_body_adds_no_collider()
    {
        GameObject go = Capsule();
        try
        {
            WorkerSkin.Attach(go, Color.green, 4f, 1f);
            Transform skin = go.transform.Find(WorkerSkin.RootName);
            Assert.IsNotNull(skin);
            Assert.AreEqual(0, skin.GetComponentsInChildren<Collider>(true).Length);
            Assert.AreEqual(1, go.GetComponentsInChildren<Collider>(true).Length);
            Assert.Greater(skin.GetComponentsInChildren<MeshRenderer>(true).Length, 10);
            Assert.IsFalse(go.GetComponent<Renderer>().enabled, "the capsule itself is hidden");
        }
        finally { Object.DestroyImmediate(go); }
    }

    [Test]
    public void The_body_stands_on_the_floor_and_reaches_the_capsule_top()
    {
        GameObject go = Capsule();
        try
        {
            WorkerSkin.Attach(go, Color.green, 4f, 1f);
            Transform skin = go.transform.Find(WorkerSkin.RootName);
            Assert.AreEqual(0f, skin.position.y, 1e-4f, "root at the floor");
            Assert.AreEqual(3.0f / 2.05f, skin.lossyScale.x, 1e-4f);
            Assert.AreEqual(3.0f / 2.05f, skin.lossyScale.y, 1e-4f);
            Assert.AreEqual(3.0f / 2.05f, skin.lossyScale.z, 1e-4f);
        }
        finally { Object.DestroyImmediate(go); }
    }
}
