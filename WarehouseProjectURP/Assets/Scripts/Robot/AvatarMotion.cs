using System;
using UnityEngine;

/// <summary>
/// ADR-071: the pure maths of the human-driven worker (no MonoBehaviour, no physics call), so it is EditMode-tested and
/// runs on plain Mono. Velocities are in robot metres per second on the floor plane, as a Unity (x, z) pair; only
/// <see cref="ToUnity"/> and <see cref="CameraPosition"/> multiply by the robot scale (4 in this project).
///
///   Unity yaw: degrees clockwise from +Z, seen from above. ROS yaw (map frame): radians counter-clockwise from +x.
///   ROS x = Unity Z / scale, ROS y = -Unity X / scale (RosConversions.ToMapPose), so ROS yaw = -Unity yaw.
/// </summary>
public static class AvatarMotion
{
    /// <summary>The speed cap of the driven worker: 1.3 m/s, a brisk walk (ADR-071).</summary>
    public const float MaxSpeedMps = 1.3f;

    /// <summary>
    /// Keys already used in Play (ScenarioLoader O, B, 0; navigator T, H, S; camera W, A, S, D, Q, E, Shift, Escape;
    /// drive arrows). The avatar's own keys may not be any of these, except that WASD and Q/E belong to the avatar
    /// while it is active (the camera and navigator keys are muted then).
    /// </summary>
    private static readonly KeyCode[] Reserved =
    {
        KeyCode.W, KeyCode.A, KeyCode.S, KeyCode.D, KeyCode.Q, KeyCode.E, KeyCode.T, KeyCode.H, KeyCode.O, KeyCode.B,
        KeyCode.Alpha0, KeyCode.Keypad0, KeyCode.LeftShift, KeyCode.Escape,
        KeyCode.UpArrow, KeyCode.DownArrow, KeyCode.LeftArrow, KeyCode.RightArrow,
    };

    /// <summary>True when <paramref name="key"/> is free to be the avatar's toggle or respawn key.</summary>
    public static bool KeyAllowed(KeyCode key)
    {
        if (key == KeyCode.None) return false;
        return Array.IndexOf(Reserved, key) < 0;
    }

    /// <summary>
    /// Unity yaw (degrees) and body-frame input (x = right, y = forward, each -1..1) to a world direction on the floor
    /// plane (Unity x, z), of length at most 1: a diagonal is no faster than straight ahead.
    /// </summary>
    public static Vector2 WorldDirection(Vector2 input, float yawDeg)
    {
        if (input.sqrMagnitude > 1f) input = input.normalized;
        float a = yawDeg * Mathf.Deg2Rad;
        float s = Mathf.Sin(a), c = Mathf.Cos(a);
        // forward = (sin, cos), right = (cos, -sin) in Unity (x, z)
        return new Vector2(input.y * s + input.x * c, input.y * c - input.x * s);
    }

    /// <summary>
    /// One control step of the walking speed: towards the commanded velocity (direction × cap) at most
    /// <paramref name="accel"/> × dt, or towards a stop at most <paramref name="decel"/> × dt when nothing is pressed.
    /// The result never exceeds <paramref name="maxSpeed"/>.
    /// </summary>
    public static Vector2 Step(Vector2 velocity, Vector2 worldDirection, float maxSpeed, float accel, float decel, float dt)
    {
        if (dt <= 0f) return ClampLength(velocity, maxSpeed);
        if (worldDirection.sqrMagnitude > 1f) worldDirection = worldDirection.normalized;
        Vector2 target = worldDirection * maxSpeed;
        float rate = worldDirection.sqrMagnitude < 1e-6f ? decel : accel;
        // turning or slowing with a key still held: the larger rate, so a change of direction is not sluggish
        if (worldDirection.sqrMagnitude >= 1e-6f && Vector2.Dot(target, velocity) < 0f) rate = Mathf.Max(accel, decel);
        Vector2 next = Vector2.MoveTowards(velocity, target, rate * dt);
        return ClampLength(next, maxSpeed);
    }

    /// <summary>
    /// Collide and slide on the floor plane. <paramref name="move"/> is the wanted displacement; a cast found a surface
    /// with horizontal normal <paramref name="normal"/> at <paramref name="hitDistance"/> along it. The body goes up to
    /// <paramref name="skin"/> short of the surface, and what is left of the move loses its component into the surface
    /// (it slides along a rack instead of stopping dead). Returns the allowed displacement; <paramref name="remaining"/>
    /// is the slide still to be cast.
    /// </summary>
    public static Vector2 Slide(Vector2 move, Vector2 normal, float hitDistance, float skin, out Vector2 remaining)
    {
        float length = move.magnitude;
        remaining = Vector2.zero;
        if (length < 1e-6f) return Vector2.zero;
        Vector2 dir = move / length;
        float allowed = Mathf.Clamp(hitDistance - skin, 0f, length);
        Vector2 done = dir * allowed;
        if (normal.sqrMagnitude < 1e-8f) return done;
        Vector2 n = normal.normalized;
        Vector2 rest = move - done;
        float into = Vector2.Dot(rest, n);
        remaining = into < 0f ? rest - into * n : rest;
        return done;
    }

    /// <summary>A heading in Unity degrees plus a turn at <paramref name="rateDegS"/> × input (-1..1, right positive) for dt.</summary>
    public static float Turn(float yawDeg, float input, float rateDegS, float dt)
    {
        return Mathf.Repeat(yawDeg + Mathf.Clamp(input, -1f, 1f) * rateDegS * dt + 180f, 360f) - 180f;
    }

    /// <summary>ROS map position (robot metres) to a Unity position at <paramref name="unityHeight"/> (as NpcMover).</summary>
    public static Vector3 ToUnity(Vector2 ros, float scale, float unityHeight)
    {
        return new Vector3(-ros.y * scale, unityHeight, ros.x * scale);
    }

    /// <summary>Unity position to the ROS map position in robot metres (RosConversions.ToMapPose without the yaw).</summary>
    public static Vector2 ToRos(Vector3 unity, float scale)
    {
        return new Vector2(unity.z / scale, -unity.x / scale);
    }

    /// <summary>Unity yaw (degrees clockwise from +Z) to ROS yaw (radians counter-clockwise from +x), wrapped to (-pi, pi].</summary>
    public static float RosYaw(float unityYawDeg)
    {
        float a = -unityYawDeg * Mathf.Deg2Rad;
        a = Mathf.Repeat(a + Mathf.PI, 2f * Mathf.PI) - Mathf.PI;
        return a <= -Mathf.PI ? a + 2f * Mathf.PI : a;
    }

    /// <summary>
    /// The third-person camera position: <paramref name="backM"/> behind and <paramref name="upM"/> above the target,
    /// in robot metres, along the target's Unity yaw.
    /// </summary>
    public static Vector3 CameraPosition(Vector3 target, float yawDeg, float backM, float upM, float scale)
    {
        float a = yawDeg * Mathf.Deg2Rad;
        Vector3 forward = new Vector3(Mathf.Sin(a), 0f, Mathf.Cos(a));
        return target - forward * (backM * scale) + Vector3.up * (upM * scale);
    }

    /// <summary>The smoothing weight of an exponential follow for one frame: 1 - exp(-rate × dt), in [0, 1].</summary>
    public static float FollowWeight(float rate, float dt)
    {
        if (rate <= 0f || dt <= 0f) return 0f;
        return 1f - Mathf.Exp(-rate * dt);
    }

    private static Vector2 ClampLength(Vector2 v, float max)
    {
        return v.sqrMagnitude > max * max ? v.normalized * max : v;
    }
}
