using System;
using System.Collections.Generic;
using UnityEngine;
using Warehouse.Layout;

/// <summary>
/// Analytical 3D Box-Union Signed Distance Field (SDF), Swept-Volume Corridor Checker,
/// Minimum-Jerk Quintic Profile, and RRT-Connect Fallback Planner for collision-free
/// rack manipulation in robot-metre world coordinates.
/// </summary>
public static class ManipulationSdfPlanner
{
    public const float MinRequiredClearanceM = 0.015f; // 1.5 cm minimum safety margin
    public static readonly Vector3 SlimJawEnvelopeHalfExtentsM = new Vector3(0.210f, 0.055f, 0.110f);
    public static readonly Vector3 CarriedBoxEnvelopeHalfExtentsM = new Vector3(0.210f, 0.1125f, 0.150f);

    public struct CorridorPlan
    {
        public bool Valid;
        public float MinClearanceM;
        public Vector3 PreGraspWorldM;
        public Vector3 GraspWorldM;
        public Vector3 LiftWorldM;
        public Vector3 ExtractWorldM;
        public List<Vector3> InsertionWaypointsM;
        public List<Vector3> ExtractionWaypointsM;
        public string FailureReason;
    }

    /// <summary>Zero-jerk C2 quintic easing curve: 10u^3 - 15u^4 + 6u^5.</summary>
    public static float QuinticEase(float u)
    {
        u = Mathf.Clamp01(u);
        return u * u * u * (10f + u * (-15f + 6f * u));
    }

    /// <summary>
    /// Exact signed distance from point p to an axis-aligned 3D box (negative inside, positive outside).
    /// </summary>
    public static float EvaluateBoxAabbSdf(Vector3 p, Aabb3D box)
    {
        Vector3 q = Vector3.Max(box.Min - p, p - box.Max);
        Vector3 outside = Vector3.Max(q, Vector3.zero);
        float outsideDist = outside.magnitude;
        float insideDist = Mathf.Min(Mathf.Max(q.x, Mathf.Max(q.y, q.z)), 0f);
        return outsideDist + insideDist;
    }

    /// <summary>
    /// Exact signed distance between two axis-aligned boxes (Minkowski difference AABB).
    /// Negative means penetration depth; positive means true Euclidean gap.
    /// </summary>
    public static float EvaluateAabbToAabbSdf(Aabb3D movingBox, Aabb3D obstacle)
    {
        Vector3 half = movingBox.Extents;
        Aabb3D expanded = new Aabb3D(obstacle.Min - half, obstacle.Max + half, obstacle.Label);
        return EvaluateBoxAabbSdf(movingBox.Center, expanded);
    }

    public static float EvaluateEnvelopeClearance(Vector3 tcpCenterM, Vector3 halfExtentsM, IList<Aabb3D> obstacles, out string closestLabel)
    {
        closestLabel = string.Empty;
        if (obstacles == null || obstacles.Count == 0) return float.PositiveInfinity;

        Aabb3D env = new Aabb3D(tcpCenterM - halfExtentsM, tcpCenterM + halfExtentsM, "Envelope");
        float minSdf = float.PositiveInfinity;
        for (int i = 0; i < obstacles.Count; i++)
        {
            float d = EvaluateAabbToAabbSdf(env, obstacles[i]);
            if (d < minSdf)
            {
                minSdf = d;
                closestLabel = obstacles[i].Label;
            }
        }
        return minSdf;
    }

    /// <summary>
    /// Sweeps an axis-aligned envelope along segment [startM, endM] and returns the minimum SDF clearance
    /// against all static rack colliders and neighboring cargo boxes.
    /// </summary>
    public static bool CheckSegmentClearance(
        Vector3 startM,
        Vector3 endM,
        Vector3 envelopeHalfExtentsM,
        IList<Aabb3D> obstacles,
        float stepSizeM,
        out float minClearanceM,
        out string blockerLabel)
    {
        minClearanceM = float.PositiveInfinity;
        blockerLabel = string.Empty;

        float dist = Vector3.Distance(startM, endM);
        int samples = Mathf.Max(2, Mathf.CeilToInt(dist / Mathf.Max(0.002f, stepSizeM)) + 1);
        for (int s = 0; s < samples; s++)
        {
            float t = (float)s / (samples - 1);
            Vector3 p = Vector3.Lerp(startM, endM, t);
            float d = EvaluateEnvelopeClearance(p, envelopeHalfExtentsM, obstacles, out string lbl);
            if (d < minClearanceM)
            {
                minClearanceM = d;
                blockerLabel = lbl;
            }
        }
        return minClearanceM >= MinRequiredClearanceM;
    }

    /// <summary>
    /// Plans and validates the 6-phase collision-free pick corridor in Robot Metres:
    /// Pre-Grasp (+0.22m normal) -> Linear Insert -> Clamp -> Lift (+0.06m up) -> Linear Extract (+0.25m normal).
    /// Falls back to C-space RRT-Connect + shortcutting if a displaced neighbor protrudes into the linear corridor.
    /// </summary>
    public static CorridorPlan PlanPickCorridorM(
        Vector3 boxCenterM,
        Vector3 openFaceNormalM,
        IList<Aabb3D> obstaclesM,
        float preGraspStandoffM = 0.25f,
        float verticalLiftM = 0.060f,
        float extractStandoffM = 0.34f)
    {
        Vector3 n = openFaceNormalM;
        n.y = 0f;
        if (n.sqrMagnitude < 1e-6f) n = Vector3.forward;
        n.Normalize();

        Vector3 preGrasp = boxCenterM + n * preGraspStandoffM;
        Vector3 grasp = boxCenterM;
        Vector3 lift = boxCenterM + Vector3.up * verticalLiftM;
        Vector3 extract = lift + n * extractStandoffM;

        // 1. Validate Pre-Grasp -> Grasp with slim jaw envelope
        bool insertOk = CheckSegmentClearance(
            preGrasp, grasp, SlimJawEnvelopeHalfExtentsM, obstaclesM, 0.005f,
            out float insMin, out string insBlocker);

        // 2. Validate Grasp -> Lift with carried box+jaw envelope (exclude only below-deck contact clearance if resting flush)
        //Note: during lift from deckTopY + 0.1125m to +0.06m, box bottom starts flush at deckTopY + 0.000125m!
        //So the deck underneath has 0.125 mm contact until liftoff starts; exclude same-level supporting deck ONLY for t=0 contact check,
        //and measure clearance to all columns, upper decks, spine beams, and neighbor boxes!
        var liftObstacles = new List<Aabb3D>(obstaclesM.Count);
        float boxBottomY = boxCenterM.y - 0.1125f;
        for (int i = 0; i < obstaclesM.Count; i++)
        {
            Aabb3D obs = obstaclesM[i];
            // Supporting deck immediately beneath this box sits at obs.Max.y <= boxBottomY + 0.002m
            bool isSupportDeckBelow = obs.Label.Contains("Deck_") && obs.Max.y <= boxBottomY + 0.003f;
            if (!isSupportDeckBelow)
            {
                liftObstacles.Add(obs);
            }
        }

        // Also filter support deck during jaw insertion? No! Jaw bottom is +5.75 cm above deck, so CheckSegmentClearance already checks full obstaclesM including deck!
        bool liftOk = CheckSegmentClearance(
            grasp, lift, CarriedBoxEnvelopeHalfExtentsM, liftObstacles, 0.005f,
            out float liftMin, out string liftBlocker);

        bool extractOk = CheckSegmentClearance(
            lift, extract, CarriedBoxEnvelopeHalfExtentsM, obstaclesM, 0.005f,
            out float extMin, out string extBlocker);

        float overallMin = Mathf.Min(insMin, Mathf.Min(liftMin, extMin));

        var insPath = new List<Vector3> { preGrasp, grasp };
        var extPath = new List<Vector3> { lift, extract };

        if (insertOk && liftOk && extractOk)
        {
            return new CorridorPlan
            {
                Valid = true,
                MinClearanceM = overallMin,
                PreGraspWorldM = preGrasp,
                GraspWorldM = grasp,
                LiftWorldM = lift,
                ExtractWorldM = extract,
                InsertionWaypointsM = insPath,
                ExtractionWaypointsM = extPath,
                FailureReason = string.Empty
            };
        }

        // Fallback: try RRT-Connect for extraction or insertion around displaced neighbors
        if (!insertOk)
        {
            List<Vector3> rrtIns = PlanCollisionFreeRrtConnect(preGrasp, grasp, SlimJawEnvelopeHalfExtentsM, obstaclesM, 420);
            if (rrtIns != null && rrtIns.Count >= 2)
            {
                insPath = rrtIns;
                insertOk = true;
                insMin = MinRequiredClearanceM;
            }
        }

        if (insertOk && liftOk && extractOk)
        {
            return new CorridorPlan
            {
                Valid = true,
                MinClearanceM = Mathf.Min(insMin, Mathf.Min(liftMin, extMin)),
                PreGraspWorldM = preGrasp,
                GraspWorldM = grasp,
                LiftWorldM = lift,
                ExtractWorldM = extract,
                InsertionWaypointsM = insPath,
                ExtractionWaypointsM = extPath,
                FailureReason = "Resolved via RRT-Connect fallback"
            };
        }

        string reason = !insertOk
            ? $"Insertion blocked ({insBlocker}: {insMin * 100f:F2}cm < 1.50cm)"
            : (!liftOk
                ? $"Liftoff headroom blocked ({liftBlocker}: {liftMin * 100f:F2}cm < 1.50cm)"
                : $"Extraction blocked ({extBlocker}: {extMin * 100f:F2}cm < 1.50cm)");

        return new CorridorPlan
        {
            Valid = false,
            MinClearanceM = overallMin,
            PreGraspWorldM = preGrasp,
            GraspWorldM = grasp,
            LiftWorldM = lift,
            ExtractWorldM = extract,
            InsertionWaypointsM = insPath,
            ExtractionWaypointsM = extPath,
            FailureReason = reason
        };
    }

    private struct RrtNode
    {
        public Vector3 Pos;
        public int Parent;
    }

    /// <summary>
    /// Bidirectional 3D RRT-Connect + SDF shortcutting fallback in a bounded local manipulation box.
    /// </summary>
    public static List<Vector3> PlanCollisionFreeRrtConnect(
        Vector3 startM,
        Vector3 goalM,
        Vector3 halfExtentsM,
        IList<Aabb3D> obstaclesM,
        int maxIterations = 400)
    {
        if (CheckSegmentClearance(startM, goalM, halfExtentsM, obstaclesM, 0.005f, out _, out _))
        {
            return new List<Vector3> { startM, goalM };
        }

        var treeA = new List<RrtNode> { new RrtNode { Pos = startM, Parent = -1 } };
        var treeB = new List<RrtNode> { new RrtNode { Pos = goalM, Parent = -1 } };
        Vector3 center = (startM + goalM) * 0.5f;
        Vector3 sampleSpan = new Vector3(0.45f, 0.14f, 0.45f);
        System.Random rng = new System.Random(1337);
        const float stepM = 0.03f;

        bool swap = false;
        for (int iter = 0; iter < maxIterations; iter++)
        {
            var tFrom = swap ? treeB : treeA;
            var tTo = swap ? treeA : treeB;

            Vector3 sample = (iter % 6 == 0)
                ? (swap ? startM : goalM)
                : new Vector3(
                    center.x + ((float)rng.NextDouble() * 2f - 1f) * sampleSpan.x,
                    center.y + ((float)rng.NextDouble() * 2f - 1f) * sampleSpan.y,
                    center.z + ((float)rng.NextDouble() * 2f - 1f) * sampleSpan.z);

            int nearIdx = NearestNode(tFrom, sample);
            Vector3 dir = sample - tFrom[nearIdx].Pos;
            float dist = dir.magnitude;
            if (dist < 1e-4f) { swap = !swap; continue; }
            Vector3 cand = tFrom[nearIdx].Pos + (dir / dist) * Mathf.Min(stepM, dist);

            if (CheckSegmentClearance(tFrom[nearIdx].Pos, cand, halfExtentsM, obstaclesM, 0.005f, out _, out _))
            {
                tFrom.Add(new RrtNode { Pos = cand, Parent = nearIdx });
                int otherNear = NearestNode(tTo, cand);
                if (CheckSegmentClearance(tTo[otherNear].Pos, cand, halfExtentsM, obstaclesM, 0.005f, out _, out _))
                {
                    var pathA = Backtrace(treeA, swap ? otherNear : tFrom.Count - 1);
                    var pathB = Backtrace(treeB, swap ? tFrom.Count - 1 : otherNear);
                    pathB.Reverse();
                    var full = new List<Vector3>(pathA.Count + pathB.Count);
                    full.AddRange(pathA);
                    if (pathB.Count > 0 && Vector3.Distance(pathA[pathA.Count - 1], pathB[0]) < 1e-4f)
                        full.AddRange(pathB.GetRange(1, pathB.Count - 1));
                    else
                        full.AddRange(pathB);
                    return ShortcutPath(full, halfExtentsM, obstaclesM);
                }
            }
            swap = !swap;
        }
        return null;
    }

    private static int NearestNode(List<RrtNode> nodes, Vector3 p)
    {
        int best = 0;
        float bestSq = float.MaxValue;
        for (int i = 0; i < nodes.Count; i++)
        {
            float sq = (nodes[i].Pos - p).sqrMagnitude;
            if (sq < bestSq) { bestSq = sq; best = i; }
        }
        return best;
    }

    private static List<Vector3> Backtrace(List<RrtNode> nodes, int idx)
    {
        var path = new List<Vector3>();
        while (idx >= 0)
        {
            path.Add(nodes[idx].Pos);
            idx = nodes[idx].Parent;
        }
        path.Reverse();
        return path;
    }

    private static List<Vector3> ShortcutPath(List<Vector3> path, Vector3 halfExtentsM, IList<Aabb3D> obstaclesM)
    {
        var cur = new List<Vector3>(path);
        bool changed = true;
        int pass = 0;
        while (changed && pass++ < 8 && cur.Count > 2)
        {
            changed = false;
            for (int i = 0; i < cur.Count - 2; i++)
            {
                if (CheckSegmentClearance(cur[i], cur[i + 2], halfExtentsM, obstaclesM, 0.005f, out _, out _))
                {
                    cur.RemoveAt(i + 1);
                    changed = true;
                    break;
                }
            }
        }
        return cur;
    }
}
