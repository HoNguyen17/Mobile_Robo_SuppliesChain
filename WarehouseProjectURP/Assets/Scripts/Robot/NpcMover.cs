using System;
using UnityEngine;

/// <summary>
/// Moves an NPC worker across the aisle on scripted waypoints for dynamic obstacle avoidance (S-04).
///
/// Conforms to docs/architecture.md §2 and docs/test-plan.md §1 (S-04: NPC walks across path at 0.5 m/s, every 8 s).
///
/// ADR-065: a spec worker given a reaction (InitReactive) sees the robot and reacts as the offline harness's worker does
/// (ReactiveWorker); without one it walks its script exactly as before.
/// </summary>
[DisallowMultipleComponent]
public class NpcMover : MonoBehaviour
{
    [Tooltip("Walking speed in robot m/s (default 0.5 m/s).")]
    public float speedRobotMps = 0.5f;

    [Tooltip("World scale factor (default 4.0).")]
    public float worldScale = 4.0f;

    [Tooltip("Start waypoint in Unity coordinates.")]
    public Vector3 waypointA = new Vector3(-8f, 1f, 0f);

    [Tooltip("End waypoint in Unity coordinates.")]
    public Vector3 waypointB = new Vector3(8f, 1f, 0f);

    [Tooltip("Time period for crossing cycle in seconds.")]
    public float cyclePeriodSeconds = 8.0f;

    private float timer = 0f;
    private bool movingToB = true;

    // Spec-driven mode (ADR-019): the position is NpcPath.PositionAt(elapsed). Null = the old two-waypoint behaviour.
    private NpcPath specPath;
    private float specElapsed;
    private float specUnityHeight = 1f;

    // ADR-065: the reacting worker, where the robot is (ROS metres, null when unknown), and the two questions it asks
    private ReactiveWorker reactive;
    private Func<Vector2?> robotRosPosition;
    private ReactiveWorker.FreeAt stepFree;
    private ReactiveWorker.LineOfSight lineOfSight;
    private double reactiveElapsed;
    private Vector2 reactivePos;

    /// <summary>The worker's position in ROS metres, or null for a legacy worker (which has no spec).</summary>
    public Vector2? RosPosition
    {
        get
        {
            if (specPath == null) return null;
            return reactive != null ? reactivePos : specPath.PositionAt(specElapsed);
        }
    }

    /// <summary>
    /// ADR-066 robot_within: while true the spec worker stands at its first waypoint and its walk does not start (its
    /// clock does not run); the ScenarioLoader clears it when the robot comes within the trigger distance.
    /// ADR-065 amendment 1: a reacting worker looks at the robot while it stands, and what it saw carries over when it
    /// is released.
    /// </summary>
    public bool Holding
    {
        get { return holding; }
        set
        {
            if (holding && !value && reactive != null) reactive.Started(heldElapsed);
            holding = value;
        }
    }

    private bool holding;
    private double heldElapsed;

    /// <summary>"reactive", "distracted" or "non-reactive" (every scripted and legacy worker).</summary>
    public string WorkerClass { get { return reactive == null ? "non-reactive" : reactive.Class; } }

    /// <summary>Heading in ROS radians (0 = +x, counter-clockwise); keeps the last heading while the worker stands still.</summary>
    public float RosYaw { get; private set; }

    /// <summary>
    /// Switches this worker to spec-driven mode. Call it before the object is first activated; the worker then stands at
    /// the first waypoint and moves along the path from the moment it is activated.
    /// </summary>
    public void InitFromSpec(NpcPath path, float scale, float unityHeight)
    {
        specPath = path;
        worldScale = scale;
        specUnityHeight = unityHeight;
        specElapsed = 0f;
        ApplySpecPose();
    }

    /// <summary>
    /// ADR-065: after InitFromSpec, makes this worker react to the robot. <paramref name="worker"/> must have a reaction;
    /// <paramref name="robotPosition"/> gives the robot in ROS metres (null: unknown, the worker sees no robot);
    /// <paramref name="free"/> says where it may step aside and <paramref name="sees"/> whether racks or walls hide the
    /// robot. A worker with no reaction is left on its script.
    /// </summary>
    public void InitReactive(ReactiveWorker worker, Func<Vector2?> robotPosition, ReactiveWorker.FreeAt free,
                             ReactiveWorker.LineOfSight sees)
    {
        if (specPath == null) throw new InvalidOperationException("InitFromSpec first");
        if (worker == null || worker.Reaction == null) return;
        reactive = worker;
        robotRosPosition = robotPosition;
        stepFree = free;
        lineOfSight = sees;
        reactiveElapsed = 0.0;
        double x, y;
        reactive.PositionAt(0.0, out x, out y);
        reactivePos = new Vector2((float)x, (float)y);
        ApplyRosPose(reactivePos, specPath.HeadingAt(0f));
    }

    private void StepReactive(float dt)
    {
        reactiveElapsed += dt;
        Vector2? robot = robotRosPosition != null ? robotRosPosition() : null;
        // ADR-088: outside the working arm's zone, a worker who sees it waits at its edge (its walk clock stops, so it
        // is not held up and does not walk round the robot)
        WaitingAtZone = robot.HasValue && WaitsForZone(robot.Value);
        if (WaitingAtZone) return;
        // with no robot known it is far away: the worker walks its script
        double rx = robot.HasValue ? robot.Value.x : 1e6, ry = robot.HasValue ? robot.Value.y : 1e6;
        double x, y;
        reactive.Step(reactiveElapsed, dt, rx, ry, stepFree, lineOfSight, out x, out y);
        var next = new Vector2((float)x, (float)y);
        Vector2 moved = next - reactivePos;
        reactivePos = next;
        ApplyRosPose(next, moved.sqrMagnitude > 1e-8f ? moved.normalized : Vector2.zero);
    }

    /// <summary>
    /// ADR-088 (operations scene): the radius of the zone the worker keeps out of while the robot's arm works, centred
    /// on the robot; 0 while the arm does not work. Only a reacting worker obeys, and only with the robot in sight.
    /// Never set in the benchmark scene, where every worker walks exactly as before.
    /// </summary>
    public void SetKeepOut(Func<float> zoneRadiusM)
    {
        keepOutRadiusM = zoneRadiusM;
    }

    /// <summary>ADR-088: the worker is standing at the edge of the working arm's zone.</summary>
    public bool WaitingAtZone { get; private set; }

    private Func<float> keepOutRadiusM;

    private bool WaitsForZone(Vector2 robot)
    {
        if (keepOutRadiusM == null || reactive == null || !reactive.HasStarted) return false;
        float zone = keepOutRadiusM();
        if (!(zone > 0f)) return false;
        double px, py;
        reactive.PointAhead(KeepOutZone.ProbeS, out px, out py);
        if (!KeepOutZone.WaitsAtEdge(reactivePos.x, reactivePos.y, px, py, robot.x, robot.y, zone, reactive.RadiusM))
            return false;
        // the worker sees the zone where it would see the robot (ADR-065: within SightM, racks and walls hide it)
        if ((reactivePos - robot).magnitude > ReactiveWorker.SightM) return false;
        return lineOfSight == null || lineOfSight(reactivePos.x, reactivePos.y, robot.x, robot.y);
    }

    private void LookWhileHolding(float dt)
    {
        heldElapsed += dt;
        Vector2? robot = robotRosPosition != null ? robotRosPosition() : null;
        if (!robot.HasValue) return;
        reactive.Look(heldElapsed, robot.Value.x, robot.Value.y, lineOfSight);   // ADR-065 amendment 1
    }

    private void ApplyRosPose(Vector2 p, Vector2 h)
    {
        // ROS x = Z / scale, ROS y = -X / scale (RosConversions.ToMapPose)
        transform.position = new Vector3(-p.y * worldScale, specUnityHeight, p.x * worldScale);
        if (h.sqrMagnitude > 0.001f)
        {
            RosYaw = Mathf.Atan2(h.y, h.x);
            transform.rotation = Quaternion.LookRotation(new Vector3(-h.y, 0f, h.x));
        }
    }

    private void ApplySpecPose()
    {
        Vector2 p = specPath.PositionAt(specElapsed);
        // ROS x = Z / scale, ROS y = -X / scale (RosConversions.ToMapPose)
        transform.position = new Vector3(-p.y * worldScale, specUnityHeight, p.x * worldScale);
        Vector2 h = specPath.HeadingAt(specElapsed);
        if (h.sqrMagnitude > 0.001f)
        {
            RosYaw = Mathf.Atan2(h.y, h.x);
            transform.rotation = Quaternion.LookRotation(new Vector3(-h.y, 0f, h.x));
        }
    }

    void Start()
    {
        if (specPath != null) return;
        transform.position = waypointA;
    }

    void Update()
    {
        if (specPath != null)
        {
            if (Holding)           // ADR-066: stands at its first waypoint until triggered
            {
                if (reactive != null) LookWhileHolding(Time.deltaTime);
                return;
            }
            specElapsed += Time.deltaTime;
            if (reactive != null) StepReactive(Time.deltaTime);
            else ApplySpecPose();
            return;
        }

        timer += Time.deltaTime;
        float actualSpeed = speedRobotMps * worldScale; // 2.0 Unity units/s

        Vector3 target = movingToB ? waypointB : waypointA;
        transform.position = Vector3.MoveTowards(transform.position, target, actualSpeed * Time.deltaTime);

        // Turn towards direction
        Vector3 dir = (target - transform.position).normalized;
        if (dir.sqrMagnitude > 0.001f)
        {
            transform.rotation = Quaternion.LookRotation(dir);
        }

        // Switch direction every cyclePeriodSeconds or when arrived
        if (Vector3.Distance(transform.position, target) < 0.05f || timer >= cyclePeriodSeconds)
        {
            movingToB = !movingToB;
            timer = 0f;
        }
    }
}
