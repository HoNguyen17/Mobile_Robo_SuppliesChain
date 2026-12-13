using System;

/// <summary>
/// ADR-088: the zone a worker keeps out of while the robot's arm works (operations scene only). Pure: no GameObject,
/// no clock, so the EditMode tests run it without the engine.
///
/// A worker outside the zone waits at its edge while its walk a moment ahead (ProbeS of undisturbed walking) would
/// take it inside: its centre stays at least zone radius + its own radius from the zone's centre. A worker already
/// inside when the zone comes on is not held (it walks on and out). Who obeys at all (class, line of sight) is the
/// caller's question (NpcMover).
/// </summary>
public static class KeepOutZone
{
    /// <summary>How far ahead on its walk a worker looks for the zone (s of undisturbed walking; ReactiveWorker's
    /// heading also looks 0.2 s ahead).</summary>
    public const double ProbeS = 0.2;

    /// <summary>
    /// True when the worker at (wx, wy), whose walk would take it to (px, py), must wait outside the zone of radius
    /// <paramref name="zoneRadiusM"/> centred at (cx, cy). A zone radius of 0 or less (or NaN) means no zone.
    /// </summary>
    public static bool WaitsAtEdge(double wx, double wy, double px, double py, double cx, double cy,
                                   double zoneRadiusM, double workerRadiusM)
    {
        if (!(zoneRadiusM > 0.0)) return false;
        double edge = zoneRadiusM + Math.Max(0.0, workerRadiusM);
        double now = Hypot(wx - cx, wy - cy);
        double next = Hypot(px - cx, py - cy);
        return now >= edge && next < edge;
    }

    private static double Hypot(double x, double y)
    {
        return Math.Sqrt(x * x + y * y);
    }
}
