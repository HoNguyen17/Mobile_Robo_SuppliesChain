using System;
using System.Collections.Generic;

/// <summary>The reaction of one worker who sees the robot (ADR-065): its class and four numbers.</summary>
public sealed class WorkerReaction
{
    /// <summary>"reactive" or "distracted" (a non-reactive worker has no reaction at all).</summary>
    public string Class;
    /// <summary>Notices the robot this far ahead (m).</summary>
    public double LookM;
    /// <summary>Reacts this late (s).</summary>
    public double DelayS;
    /// <summary>Stops with this gap to the robot (m).</summary>
    public double GapM;
    /// <summary>Steps at most this far aside (m).</summary>
    public double SideM;
}

/// <summary>
/// A worker who sees the robot (ADR-065): a line-by-line port of warehouse_eval/worker_model.py (`seeded_reaction`,
/// `WorkerSim.step`). Pure: no GameObject, no clock, no physics, so the EditMode tests can hold it to the Python golden
/// trajectories within 5 mm (rule R1). Positions are ROS metres.
///
/// The walk runs on the worker's own clock, which slows near the robot, plus a sideways offset. With no robot near it
/// walks exactly as the scripted worker. All arithmetic is in double and the path is evaluated here in double, as in
/// Python: NpcPath works in float, and a one-step flip at a threshold (stuck for 2 s, the gap to walk round) would move
/// a worker by centimetres. NpcPath itself is unchanged (rule R2) and still drives every worker without a reaction.
/// </summary>
public sealed class ReactiveWorker
{
    /// <summary>Is the ROS point free for a worker to step to (the harness: 0.2 m clear of racks and walls)?</summary>
    public delegate bool FreeAt(double x, double y);

    /// <summary>False when racks or walls block the straight line from the worker to the robot.</summary>
    public delegate bool LineOfSight(double workerX, double workerY, double robotX, double robotY);

    // ---- worker_model.py constants, same names and values ----
    public const double RobotRadiusM = 0.257;
    public const double SideSpeedMps = 0.4;     // how fast a worker steps aside
    public const double CorridorHalfM = 0.8;    // the robot counts as "in my way" within this of the worker's line
    public const double EaseM = 0.5;            // the worker slows down over this much gap before the gap it keeps
    public const double SlowFactor = 0.3;       // below this share of the walking speed the worker counts as held up
    public const double StuckS = 2.0;           // held up this long behind a robot, the worker walks round it
    public const double RoundFactor = 0.6;      // ... at this share of the walking speed, with up to RoundSideM aside
    public const double RoundSideM = 0.7;
    public const double RoundGapM = 0.08;       // ... and only while this gap to the robot is left
    public const double PastM = 0.5;            // the sideways offset is held until the robot is this far behind
    public const double SideGapM = 0.15;        // a sideways step never brings the worker within this gap of the robot
    public const double LostS = 2.0;            // out of sight this long after the reaction delay: the robot is forgotten
    public const double SightM = 3.5;           // with a line of sight, a robot farther than this is not looked at
    public const double DefaultRadiusM = 0.15;

    // ---- the seeded draw (worker_model.seeded_class / seeded_reaction) ----
    public static readonly string[] Classes = { "reactive", "distracted", "non-reactive" };
    public static readonly string[] Mixes = { "realistic", "stress", "blind" };
    /// <summary>Salts SaltBase + 8 * index + j; the start delays use salt = index (below 1000).</summary>
    public const int SaltBase = 1000;

    /// <summary>Shares of reactive / distracted / non-reactive in a mix; throws for an unknown mix.</summary>
    public static double[] MixShares(string mix)
    {
        switch (mix)
        {
            case "realistic": return new[] { 0.85, 0.10, 0.05 };
            case "stress": return new[] { 0.70, 0.0, 0.30 };
            case "blind": return new[] { 0.0, 0.0, 1.0 };
            default: throw new ArgumentException("mix must be realistic, stress or blind, not " + (mix ?? "null"));
        }
    }

    public static bool IsMix(string mix)
    {
        return Array.IndexOf(Mixes, mix) >= 0;
    }

    /// <summary>The class of worker <paramref name="index"/> in a run with this seed and mix.</summary>
    public static string SeededClass(int seed, int index, string mix)
    {
        double[] shares = MixShares(mix);
        double u = NpcPath.SeededUnit(seed, SaltBase + 8 * index);
        double acc = 0.0;
        for (int k = 0; k < Classes.Length; k++)
        {
            acc += shares[k];
            if (u < acc) return Classes[k];
        }
        return Classes[Classes.Length - 1];
    }

    /// <summary>The reaction of worker <paramref name="index"/>, or null for a non-reactive one.</summary>
    public static WorkerReaction SeededReaction(int seed, int index, string mix)
    {
        string cls = SeededClass(seed, index, mix);
        if (cls == "non-reactive") return null;
        bool distracted = cls == "distracted";
        // REACTION_KEYS order: look_m, delay_s, gap_m, side_m; salts SaltBase + 8 * index + 1 + j
        return new WorkerReaction
        {
            Class = cls,
            LookM = Draw(seed, index, 0, distracted ? 1.0 : 1.8, distracted ? 1.8 : 3.0),
            DelayS = Draw(seed, index, 1, distracted ? 1.0 : 0.3, distracted ? 2.0 : 1.0),
            GapM = Draw(seed, index, 2, 0.25, 0.6),
            SideM = Draw(seed, index, 3, 0.0, 0.4),
        };
    }

    private static double Draw(int seed, int index, int j, double lo, double hi)
    {
        return lo + (hi - lo) * NpcPath.SeededUnit(seed, SaltBase + 8 * index + 1 + j);
    }

    // ---- the walk, in double (scenario_spec.position_at) ----
    private readonly double[] wx, wy, dwell;
    private readonly double speed;
    private readonly bool closed;
    private readonly double radius;

    private struct Sighting
    {
        public double T, X, Y;
        public Sighting(double t, double x, double y) { T = t; X = x; Y = y; }
    }

    private readonly List<Sighting> seen = new List<Sighting>();
    private bool started;
    private bool looked;      // Look() was called: Started() must move the sightings onto the walk's clock
    private bool hasHeading;
    private double hx, hy;
    private double offX, offY;   // ADR-065 amendment 1: the sideways offset in the world frame

    public WorkerReaction Reaction { get; }
    /// <summary>How far along its walk the worker is (s of undisturbed walking).</summary>
    public double Clock { get; private set; }
    /// <summary>Current sideways offset, left of the walking direction positive: the projection of the world-frame
    /// offset on the current left normal (ADR-065 amendment 1).</summary>
    public double Side { get { return hasHeading ? -offX * hy + offY * hx : 0.0; } }
    /// <summary>Seconds the worker has been held up (below SlowFactor of its speed).</summary>
    public double StoppedS { get; private set; }
    /// <summary>Walking round a robot that did not move out of the way.</summary>
    public bool Rounding { get; private set; }
    /// <summary>"reactive", "distracted" or "non-reactive".</summary>
    public string Class { get { return Reaction == null ? "non-reactive" : Reaction.Class; } }
    /// <summary>The worker's radius in robot metres (ADR-088, read only).</summary>
    public double RadiusM { get { return radius; } }
    /// <summary>Step has been called at least once (ADR-088, read only).</summary>
    public bool HasStarted { get { return started; } }

    /// <summary>
    /// ADR-088, read only (changes nothing, so Step and the golden trajectories of rule R1 are untouched): where the
    /// walk takes the worker <paramref name="aheadS"/> s of undisturbed walking from its current clock, with its
    /// current sideways offset kept.
    /// </summary>
    public void PointAhead(double aheadS, out double x, out double y)
    {
        PositionAt(Clock + aheadS, out x, out y);
        x += offX;
        y += offY;
    }

    public ReactiveWorker(NpcWorkerSpec spec, WorkerReaction reaction)
    {
        if (spec == null || spec.waypoints == null || spec.waypoints.Count < 2)
            throw new ArgumentException("a worker needs at least 2 waypoints");
        if (!(spec.speed_mps > 0f)) throw new ArgumentException("speed_mps must be > 0");
        if (spec.mode != "once" && spec.mode != "pingpong") throw new ArgumentException("mode must be once or pingpong");

        var seq = new List<NpcWaypoint>(spec.waypoints);
        closed = spec.mode == "pingpong";
        if (closed)
        {
            for (int i = spec.waypoints.Count - 2; i >= 1; i--) seq.Add(spec.waypoints[i]);
        }
        wx = new double[seq.Count];
        wy = new double[seq.Count];
        dwell = new double[seq.Count];
        for (int i = 0; i < seq.Count; i++)
        {
            wx[i] = seq[i].x;
            wy[i] = seq[i].y;
            dwell[i] = seq[i].dwell_s;
        }
        speed = spec.speed_mps;
        // worker.get("radius_m", 0.15): JsonUtility leaves a missing field at 0
        radius = spec.radius_m > 0f ? spec.radius_m : DefaultRadiusM;
        Reaction = reaction;
    }

    private static double Hypot(double x, double y)
    {
        return Math.Sqrt(x * x + y * y);
    }

    private double LegSeconds(int i)
    {
        int n = (i + 1) % wx.Length;
        return Hypot(wx[n] - wx[i], wy[n] - wy[i]) / speed;
    }

    /// <summary>Seconds for one pass ("once") or one cycle ("pingpong"); infinity when the worker waits for ever.</summary>
    public double CycleDuration()
    {
        double total = 0.0;
        for (int i = 0; i < wx.Length; i++)
        {
            if (!closed && i == wx.Length - 1) break;
            if (dwell[i] < 0.0) return double.PositiveInfinity;
            total += dwell[i] + LegSeconds(i);
        }
        return total;
    }

    /// <summary>The scripted position t seconds after the worker started (scenario_spec.position_at, in double).</summary>
    public void PositionAt(double t, out double x, out double y)
    {
        t = Math.Max(0.0, t);
        if (closed)
        {
            double period = CycleDuration();
            // math.fmod: the remainder with the sign of the dividend, which C# % on doubles also is
            if (!double.IsInfinity(period) && period > 0.0) t = t % period;
        }
        for (int i = 0; i < wx.Length; i++)
        {
            bool last = i == wx.Length - 1;
            double d = dwell[i];
            if ((last && !closed) || d < 0.0 || t < d)
            {
                x = wx[i];
                y = wy[i];
                return;
            }
            t -= d;
            int n = (i + 1) % wx.Length;
            double leg = Hypot(wx[n] - wx[i], wy[n] - wy[i]) / speed;
            if (t < leg)
            {
                double k = leg > 0.0 ? t / leg : 1.0;
                x = wx[i] + (wx[n] - wx[i]) * k;
                y = wy[i] + (wy[n] - wy[i]) * k;
                return;
            }
            t -= leg;
        }
        x = wx[0];
        y = wy[0];
    }

    /// <summary>
    /// The position <paramref name="t"/> seconds after the worker started (WorkerSim.step). <paramref name="free"/>:
    /// where the worker may step aside (null: anywhere). <paramref name="sees"/>: the line of sight (ADR-065); null means
    /// the worker sees through everything and notices the robot at once, the behaviour before ADR-065.
    /// </summary>
    public void Step(double t, double dt, double robotX, double robotY, FreeAt free, LineOfSight sees,
                     out double x, out double y)
    {
        if (Reaction == null)
        {
            PositionAt(t, out x, out y);
            return;
        }
        if (looked) throw new InvalidOperationException("Look() was called: call Started(t) before the first Step");
        if (!started) Clock = Math.Max(0.0, t);
        started = true;

        double bx, by, nxtX, nxtY;
        PositionAt(Clock, out bx, out by);
        PositionAt(Clock + 0.2, out nxtX, out nxtY);
        double d = Hypot(nxtX - bx, nxtY - by);
        bool walking = d > 1e-6;
        if (walking)
        {
            hasHeading = true;
            hx = (nxtX - bx) / d;
            hy = (nxtY - by) / d;
        }

        double delay = Reaction.DelayS;
        Observe(t, bx + offX, by + offY, robotX, robotY, sees);
        bool noticed = seen.Count > 0 && (sees == null || seen[0].T <= t - delay);   // with sight: only after the delay

        double factor = 1.0, wantSide = 0.0;
        if (walking && hasHeading)
        {
            double nx = -hy, ny = hx;
            double side = Side;
            double ahead, lineLeft, rx = 0.0, ry = 0.0;
            if (noticed)
            {
                Sighting s = seen[0];                               // where the worker last noticed the robot
                rx = s.X;
                ry = s.Y;
                ahead = (s.X - bx) * hx + (s.Y - by) * hy;
                lineLeft = (s.X - bx) * nx + (s.Y - by) * ny;      // the robot's offset from the worker's line
            }
            else
            {
                ahead = 0.0;                                        // nothing noticed: the robot is not in the way
                lineLeft = double.PositiveInfinity;
            }
            double left = lineLeft - side;                          // ... and from the worker, who may have stepped aside
            bool inWay = Math.Abs(lineLeft) < CorridorHalfM;        // judged from the line, so stepping aside keeps it
            if (inWay && 0.0 < ahead && ahead < Reaction.LookM)
            {
                double gap = Hypot(ahead, left) - RobotRadiusM - radius;
                factor = Math.Max(0.0, Math.Min(1.0, (gap - Reaction.GapM) / EaseM));   // eases down, then stands
                double away = lineLeft >= 0.0 ? -1.0 : 1.0;
                wantSide = away * Reaction.SideM;
                if (Rounding || StoppedS >= StuckS)                 // the robot does not move out of the way: walk round
                {
                    Rounding = true;
                    wantSide = away * Math.Max(Reaction.SideM, RoundSideM);
                    if (gap > RoundGapM) factor = Math.Max(factor, RoundFactor);   // forward only while a gap is left
                }
            }
            else if (inWay && -PastM < ahead && ahead <= 0.0)
            {
                wantSide = side;                                    // just past the robot: keep the offset a moment longer
            }
            else
            {
                Rounding = false;
            }
            StoppedS = factor < SlowFactor ? StoppedS + dt : 0.0;
            double step = SideSpeedMps * dt;
            double ox = offX, oy = offY;
            double tx = wantSide * nx - ox, ty = wantSide * ny - oy;   // towards the wanted offset, at most `step`
            double dist = Hypot(tx, ty);
            double k = dist > 0.0 ? Math.Min(1.0, step / dist) : 0.0;
            double newX = ox + k * tx, newY = oy + k * ty;
            if (noticed)
            {
                double dNew = Hypot(bx + newX - rx, by + newY - ry);
                double dOld = Hypot(bx + ox - rx, by + oy - ry);
                if (dNew < dOld && dNew < RobotRadiusM + radius + SideGapM)
                {
                    newX = ox;                                      // nobody steps sideways into a robot
                    newY = oy;
                }
            }
            if (free == null || free(bx + newX, by + newY))
            {
                offX = newX;
                offY = newY;
            }
            else
            {
                double size = Hypot(ox, oy);
                if (size > 1e-9 && !free(bx + ox, by + oy))
                {
                    double shrink = Math.Max(0.0, size - step) / size;   // the walk turned: back to its line
                    offX = ox * shrink;
                    offY = oy * shrink;
                }
            }
        }
        Clock += dt * factor;
        if (!hasHeading)
        {
            x = bx;
            y = by;
            return;
        }
        x = bx + offX;
        y = by + offY;
    }

    /// <summary>Remember where the robot was seen at t (WorkerSim._observe: the range and line of sight of ADR-065).</summary>
    private void Observe(double t, double hereX, double hereY, double robotX, double robotY, LineOfSight sees)
    {
        double delay = Reaction.DelayS;
        if (sees == null)
            seen.Add(new Sighting(t, robotX, robotY));
        else if (Hypot(robotX - hereX, robotY - hereY) <= SightM && sees(hereX, hereY, robotX, robotY))
            seen.Add(new Sighting(t, robotX, robotY));
        else if (seen.Count > 0 && seen[seen.Count - 1].T < t - delay - LostS)
            seen.Clear();                                           // out of sight this long: the robot is forgotten
        while (seen.Count > 1 && seen[1].T <= t - delay) seen.RemoveAt(0);
    }

    /// <summary>
    /// ADR-065 amendment 1 (WorkerSim.look): the worker stands at its first waypoint before its trigger and looks.
    /// <paramref name="t"/> is any clock; call <see cref="Started"/> with the same clock when the walk begins. Without a
    /// line of sight the worker notices at once anyway, so looking adds nothing.
    /// </summary>
    public void Look(double t, double robotX, double robotY, LineOfSight sees)
    {
        if (Reaction == null || sees == null || started) return;
        double x0, y0;
        PositionAt(0.0, out x0, out y0);
        Observe(t, x0, y0, robotX, robotY, sees);
        looked = true;
    }

    /// <summary>The walk begins at <paramref name="t"/> on the clock given to Look(): earlier sightings move onto the
    /// walk's clock (WorkerSim.started).</summary>
    public void Started(double t)
    {
        for (int i = 0; i < seen.Count; i++) seen[i] = new Sighting(seen[i].T - t, seen[i].X, seen[i].Y);
        looked = false;
    }
}
