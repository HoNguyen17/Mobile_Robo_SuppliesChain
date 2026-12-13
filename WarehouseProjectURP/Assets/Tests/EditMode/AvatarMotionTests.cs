using NUnit.Framework;
using UnityEngine;

/// <summary>ADR-071: the pure maths of the human-driven worker (speed ramp and cap, slide along a wall, keys, frames).</summary>
public class AvatarMotionTests
{
    private const float Cap = AvatarMotion.MaxSpeedMps;
    private const float Accel = 1.5f;
    private const float Decel = 3.0f;
    private const float Dt = 0.02f;

    private static Vector2 Run(Vector2 v, Vector2 dir, int steps)
    {
        for (int i = 0; i < steps; i++) v = AvatarMotion.Step(v, dir, Cap, Accel, Decel, Dt);
        return v;
    }

    [Test]
    public void The_cap_is_a_brisk_walk_of_1_3_mps_which_is_5_2_unity_units_at_scale_4()
    {
        Assert.AreEqual(1.3f, Cap, 1e-6f);
        Assert.AreEqual(5.2f, Cap * 4f, 1e-5f);
    }

    [Test]
    public void A_diagonal_is_no_faster_than_straight_ahead()
    {
        Vector2 diag = AvatarMotion.WorldDirection(new Vector2(1f, 1f), 30f);
        Assert.AreEqual(1f, diag.magnitude, 1e-5f);
        Vector2 v = Run(Vector2.zero, diag, 500);
        Assert.LessOrEqual(v.magnitude, Cap + 1e-5f);
        Assert.AreEqual(Cap, v.magnitude, 1e-4f);
    }

    [Test]
    public void Forward_and_right_follow_the_unity_yaw()
    {
        AssertClose(new Vector2(0f, 1f), AvatarMotion.WorldDirection(new Vector2(0f, 1f), 0f));    // W at yaw 0: +Z
        AssertClose(new Vector2(1f, 0f), AvatarMotion.WorldDirection(new Vector2(1f, 0f), 0f));    // D at yaw 0: +X
        AssertClose(new Vector2(1f, 0f), AvatarMotion.WorldDirection(new Vector2(0f, 1f), 90f));   // W at yaw 90: +X
        AssertClose(new Vector2(0f, -1f), AvatarMotion.WorldDirection(new Vector2(0f, -1f), 0f));  // S: backwards
    }

    [Test]
    public void The_ramp_reaches_the_cap_in_cap_over_accel_seconds_and_not_before()
    {
        int steps = Mathf.CeilToInt(Cap / Accel / Dt);
        Vector2 dir = new Vector2(0f, 1f);
        Assert.Less(Run(Vector2.zero, dir, steps - 1).magnitude, Cap - 1e-4f);
        Assert.AreEqual(Cap, Run(Vector2.zero, dir, steps).magnitude, 1e-4f);
    }

    [Test]
    public void With_no_key_it_stops_within_cap_over_decel_seconds()
    {
        Vector2 v = new Vector2(0f, Cap);
        int steps = Mathf.CeilToInt(Cap / Decel / Dt);
        Assert.Greater(Run(v, Vector2.zero, steps - 1).magnitude, 0f);
        Assert.AreEqual(0f, Run(v, Vector2.zero, steps).magnitude, 1e-5f);
    }

    [Test]
    public void The_speed_never_exceeds_the_cap_even_from_a_faster_start()
    {
        Vector2 v = AvatarMotion.Step(new Vector2(3f, 0f), new Vector2(1f, 0f), Cap, Accel, Decel, Dt);
        Assert.LessOrEqual(v.magnitude, Cap + 1e-5f);
        Assert.LessOrEqual(AvatarMotion.Step(new Vector2(3f, 0f), Vector2.zero, Cap, Accel, Decel, 0f).magnitude, Cap + 1e-5f);
    }

    [Test]
    public void Reversing_uses_the_larger_rate()
    {
        Vector2 v = AvatarMotion.Step(new Vector2(0f, 1f), new Vector2(0f, -1f), Cap, Accel, Decel, Dt);
        Assert.AreEqual(1f - Decel * Dt, v.y, 1e-5f);
    }

    [Test]
    public void A_slide_stops_skin_short_and_keeps_only_the_part_along_the_wall()
    {
        // moving (1, 1) towards a wall whose surface faces -x, met after 0.5 of the 1.414 length
        Vector2 move = new Vector2(1f, 1f);
        Vector2 rest;
        Vector2 done = AvatarMotion.Slide(move, new Vector2(-1f, 0f), 0.5f, 0.1f, out rest);
        Assert.AreEqual(0.4f, done.magnitude, 1e-5f);
        Assert.AreEqual(0f, rest.x, 1e-5f);                               // nothing more into the wall
        Assert.AreEqual(1f - done.y, rest.y, 1e-5f);                      // the rest along it is kept
    }

    [Test]
    public void A_slide_away_from_the_surface_or_beyond_reach_keeps_the_whole_move()
    {
        Vector2 rest;
        Vector2 done = AvatarMotion.Slide(new Vector2(1f, 0f), new Vector2(-1f, 0f), 5f, 0.1f, out rest);
        AssertClose(new Vector2(1f, 0f), done);
        AssertClose(Vector2.zero, rest);
        done = AvatarMotion.Slide(new Vector2(-1f, 0f), new Vector2(-1f, 0f), 0.2f, 0.1f, out rest);
        Assert.AreEqual(0.1f, done.magnitude, 1e-5f);
        AssertClose(new Vector2(-0.9f, 0f), rest);                        // leaving the surface: nothing removed
        done = AvatarMotion.Slide(Vector2.zero, new Vector2(1f, 0f), 0f, 0.1f, out rest);
        AssertClose(Vector2.zero, done);
    }

    [Test]
    public void Keys_already_used_in_play_cannot_be_the_toggle()
    {
        Assert.IsTrue(AvatarMotion.KeyAllowed(KeyCode.F2));
        Assert.IsTrue(AvatarMotion.KeyAllowed(KeyCode.R));
        foreach (KeyCode k in new[] { KeyCode.S, KeyCode.T, KeyCode.H, KeyCode.O, KeyCode.B, KeyCode.W, KeyCode.A,
                                      KeyCode.D, KeyCode.Q, KeyCode.E, KeyCode.Alpha0, KeyCode.Escape, KeyCode.UpArrow })
            Assert.IsFalse(AvatarMotion.KeyAllowed(k), k.ToString());
        Assert.IsFalse(AvatarMotion.KeyAllowed(KeyCode.None));
    }

    [Test]
    public void Map_and_unity_positions_match_the_npc_mover_formula_at_scale_4()
    {
        Vector3 u = AvatarMotion.ToUnity(new Vector2(1f, 2f), 4f, 1f);    // NpcMover: (-y * s, h, x * s)
        Assert.AreEqual(-8f, u.x, 1e-5f);
        Assert.AreEqual(1f, u.y, 1e-5f);
        Assert.AreEqual(4f, u.z, 1e-5f);
        AssertClose(new Vector2(1f, 2f), AvatarMotion.ToRos(u, 4f));
    }

    [Test]
    public void Ros_yaw_is_minus_the_unity_yaw()
    {
        Assert.AreEqual(0f, AvatarMotion.RosYaw(0f), 1e-6f);
        Assert.AreEqual(-Mathf.PI / 2f, AvatarMotion.RosYaw(90f), 1e-5f);   // facing Unity +X = map -y
        Assert.AreEqual(13f * Mathf.Deg2Rad, AvatarMotion.RosYaw(-13f), 1e-5f);
        Assert.AreEqual(Mathf.PI, Mathf.Abs(AvatarMotion.RosYaw(180f)), 1e-5f);
    }

    [Test]
    public void Turning_wraps_into_plus_minus_180()
    {
        Assert.AreEqual(-170f, AvatarMotion.Turn(170f, 1f, 1000f, 0.02f), 1e-3f);
        Assert.AreEqual(10f + 120f * 0.02f, AvatarMotion.Turn(10f, 1f, 120f, 0.02f), 1e-4f);
        Assert.AreEqual(10f + 120f * 0.02f, AvatarMotion.Turn(10f, 5f, 120f, 0.02f), 1e-4f);   // input clamped
    }

    [Test]
    public void The_camera_sits_behind_and_above_in_robot_metres()
    {
        Vector3 c = AvatarMotion.CameraPosition(new Vector3(0f, 1f, 0f), 0f, 1.6f, 1.2f, 4f);
        Assert.AreEqual(0f, c.x, 1e-5f);
        Assert.AreEqual(1f + 4.8f, c.y, 1e-5f);
        Assert.AreEqual(-6.4f, c.z, 1e-5f);
        c = AvatarMotion.CameraPosition(Vector3.zero, 90f, 1f, 0f, 4f);
        Assert.AreEqual(-4f, c.x, 1e-5f);
        Assert.AreEqual(0f, AvatarMotion.FollowWeight(8f, 0f), 1e-6f);
        Assert.AreEqual(1f - Mathf.Exp(-8f * 0.02f), AvatarMotion.FollowWeight(8f, 0.02f), 1e-6f);
    }

    private static void AssertClose(Vector2 expected, Vector2 actual)
    {
        Assert.AreEqual(expected.x, actual.x, 1e-5f, "x");
        Assert.AreEqual(expected.y, actual.y, 1e-5f, "y");
    }
}
