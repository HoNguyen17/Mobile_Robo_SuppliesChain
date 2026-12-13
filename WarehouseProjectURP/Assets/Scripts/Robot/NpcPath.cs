using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Where a scripted worker is, as a function of the time since it started (ADR-019). Pure: no GameObject, no clock, so it
/// is unit-tested. Positions are ROS metres. The same maths is in scenario_spec.py (position_at, seeded_unit) and the test
/// vectors are the same.
///
/// A worker waits dwell_s at each waypoint, then walks to the next at speed_mps. "once" stops at the last waypoint for
/// good; "pingpong" walks back along the waypoints and repeats.
/// </summary>
public sealed class NpcPath
{
    private readonly List<NpcWaypoint> sequence;
    private readonly float speed;
    private readonly bool closed;

    public NpcPath(NpcWorkerSpec spec)
    {
        if (spec == null || spec.waypoints == null || spec.waypoints.Count < 2)
            throw new ArgumentException("a worker needs at least 2 waypoints");
        if (!(spec.speed_mps > 0f)) throw new ArgumentException("speed_mps must be > 0");
        if (spec.mode != "once" && spec.mode != "pingpong") throw new ArgumentException("mode must be once or pingpong");

        speed = spec.speed_mps;
        closed = spec.mode == "pingpong";
        sequence = new List<NpcWaypoint>(spec.waypoints);
        if (closed)
        {
            for (int i = spec.waypoints.Count - 2; i >= 1; i--) sequence.Add(spec.waypoints[i]);
        }
    }

    /// <summary>Seconds for one pass ("once") or one cycle ("pingpong"); infinity when the worker waits for ever.</summary>
    public float Duration()
    {
        float total = 0f;
        for (int i = 0; i < sequence.Count; i++)
        {
            if (!closed && i == sequence.Count - 1) break;
            if (sequence[i].dwell_s < 0f) return float.PositiveInfinity;
            total += sequence[i].dwell_s + LegSeconds(i);
        }
        return total;
    }

    /// <summary>Position in ROS metres <paramref name="t"/> seconds after the worker started.</summary>
    public Vector2 PositionAt(float t)
    {
        t = Mathf.Max(0f, t);
        if (closed)
        {
            float period = Duration();
            if (period > 0f && !float.IsInfinity(period)) t = t % period;
        }
        for (int i = 0; i < sequence.Count; i++)
        {
            NpcWaypoint wp = sequence[i];
            if (!closed && i == sequence.Count - 1) return Point(wp);
            if (wp.dwell_s < 0f || t < wp.dwell_s) return Point(wp);
            t -= wp.dwell_s;

            float leg = LegSeconds(i);
            if (t < leg)
            {
                NpcWaypoint next = sequence[(i + 1) % sequence.Count];
                float k = leg > 0f ? t / leg : 1f;
                return Vector2.Lerp(Point(wp), Point(next), k);
            }
            t -= leg;
        }
        return Point(sequence[0]);
    }

    /// <summary>Unit direction of travel at time <paramref name="t"/>, or zero while the worker stands still.</summary>
    public Vector2 HeadingAt(float t)
    {
        Vector2 delta = PositionAt(t + 0.05f) - PositionAt(t);
        return delta.sqrMagnitude > 1e-8f ? delta.normalized : Vector2.zero;
    }

    private float LegSeconds(int i)
    {
        Vector2 a = Point(sequence[i]);
        Vector2 b = Point(sequence[(i + 1) % sequence.Count]);
        return (b - a).magnitude / speed;
    }

    private static Vector2 Point(NpcWaypoint wp)
    {
        return new Vector2(wp.x, wp.y);
    }

    /// <summary>Deterministic value in [0, 1) from (seed, salt): a 32-bit integer hash, identical to scenario_spec.seeded_unit.</summary>
    public static double SeededUnit(int seed, int salt)
    {
        unchecked
        {
            uint x = (uint)seed * 0x9E3779B1u + (uint)salt * 0x85EBCA6Bu + 0x165667B1u;
            x ^= x >> 15;
            x *= 0x2C1B3C6Du;
            x ^= x >> 12;
            x *= 0x297A2D39u;
            x ^= x >> 15;
            return x / 4294967296.0;
        }
    }

    /// <summary>Seconds from the trigger (reset, or the robot leaving its start pose) until the worker appears.</summary>
    public static double StartDelay(NpcWorkerSpec worker, int seed, int workerIndex)
    {
        return worker.start_delay_s + worker.start_jitter_s * SeededUnit(seed, workerIndex);
    }

    /// <summary>The salt of a robot_within trigger's seeded spread (ADR-066); the start delays use salt = index.</summary>
    public const int TriggerSalt = 2000;

    /// <summary>
    /// ADR-066, start_trigger robot_within: the distance (ROS metres, straight line) from the robot's centre to the
    /// worker's first waypoint at which it starts its walk; scenario_spec.trigger_distance_m in Python.
    /// </summary>
    public static double TriggerDistance(NpcWorkerSpec worker, int seed, int workerIndex)
    {
        return (double)worker.trigger_m + (double)worker.trigger_jitter_m * (2.0 * SeededUnit(seed, TriggerSalt + workerIndex) - 1.0);
    }

    /// <summary>True for a worker that stands at its first waypoint until the robot sets it off (ADR-066).</summary>
    public static bool StandsUntilTriggered(NpcWorkerSpec worker)
    {
        return worker.start_trigger == "robot_within" || worker.start_trigger == "robot_passes";
    }

    /// <summary>
    /// Has the robot (centre, ROS metres) set this standing worker off? robot_within: within TriggerDistance of the first
    /// waypoint. robot_passes: across the line normal to the route at (trigger_x, trigger_y), moved along the route
    /// direction by ± trigger_jitter_m with the seed. scenario_spec.triggered in Python.
    /// </summary>
    public static bool Triggered(NpcWorkerSpec worker, int seed, int workerIndex, double robotX, double robotY)
    {
        if (worker.start_trigger == "robot_within")
        {
            NpcWaypoint wp0 = worker.waypoints[0];
            double dx = robotX - wp0.x, dy = robotY - wp0.y;
            return Math.Sqrt(dx * dx + dy * dy) <= TriggerDistance(worker, seed, workerIndex);
        }
        if (worker.start_trigger == "robot_passes")
        {
            double shift = (double)worker.trigger_jitter_m * (2.0 * SeededUnit(seed, TriggerSalt + workerIndex) - 1.0);
            double ux = worker.trigger_dx, uy = worker.trigger_dy;
            double px = worker.trigger_x + shift * ux, py = worker.trigger_y + shift * uy;
            return (robotX - px) * ux + (robotY - py) * uy >= 0.0;
        }
        return false;
    }
}
