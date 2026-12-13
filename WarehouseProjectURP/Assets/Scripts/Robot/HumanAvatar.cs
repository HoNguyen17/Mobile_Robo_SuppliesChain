using UnityEngine;

/// <summary>
/// ADR-071: a worker driven by a person at the keyboard. It is built exactly like a scripted worker (ScenarioLoader's
/// spec workers): a capsule primitive with a non-trigger collider and a kinematic Rigidbody, tagged "NPC", on the
/// Default layer, 2 × radius wide in robot metres. So the lidar sees it (LaserScanner casts against every non-trigger
/// collider), the robot's contacts with it reach /sim/collision (a dynamic body touching a kinematic one sends collision
/// messages), and the map leaves it out (WarehouseMapPublisher keeps only static PhysicalBody colliders).
///
/// While <see cref="Active"/>: W/S walk forward and back, A/D step sideways, Q/E (or the mouse with the right button
/// held) turn. The speed ramps up at <see cref="accelMps2"/> to at most 1.3 m/s. The capsule is cast ahead every
/// physics step and slides along racks and walls instead of entering them; it does not stop for the robot or other
/// workers (it pushes the robot like a scripted worker does). While not active the GameObject is switched off, so it
/// is in no scan and no run.
/// </summary>
[DisallowMultipleComponent]
public class HumanAvatar : MonoBehaviour
{
    [Tooltip("Robot scale: Unity units per robot metre.")]
    public float worldScale = 4f;
    [Tooltip("Body radius in robot metres (the scripted workers use 0.15).")]
    public float radiusM = 0.15f;
    [Tooltip("Speed cap in robot m/s.")]
    public float maxSpeedMps = AvatarMotion.MaxSpeedMps;
    [Tooltip("Speed-up rate in robot m/s per s.")]
    public float accelMps2 = 1.5f;
    [Tooltip("Slow-down rate with no key pressed, robot m/s per s.")]
    public float decelMps2 = 3.0f;
    [Tooltip("Turn rate with Q/E, degrees per s.")]
    public float turnRateDegS = 120f;
    [Tooltip("Degrees of turn per unit of mouse X while the right mouse button is held.")]
    public float mouseTurnDeg = 4f;
    [Tooltip("Gap kept to a rack or wall, robot metres.")]
    public float skinM = 0.02f;
    [Tooltip("Centre height in Unity units (the scripted workers stand at 1).")]
    public float unityHeight = 1f;

    /// <summary>The class on /sim/collision and /sim/workers.</summary>
    public string WorkerClass { get { return "human"; } }

    /// <summary>True while the person drives this worker (and it is in the scene).</summary>
    public bool Active { get; private set; }

    /// <summary>Position in the ROS map frame, robot metres; null while the avatar is not in the scene.</summary>
    public Vector2? RosPosition
    {
        get { return gameObject.activeInHierarchy ? AvatarMotion.ToRos(transform.position, worldScale) : (Vector2?)null; }
    }

    /// <summary>Heading in ROS radians (0 = +x, counter-clockwise).</summary>
    public float RosYaw { get { return AvatarMotion.RosYaw(yawDeg); } }

    /// <summary>Walking speed in robot m/s (what it actually moved, after sliding).</summary>
    public float SpeedMps { get; private set; }

    private Rigidbody body;
    private Vector2 velocity;          // robot m/s, Unity (x, z)
    private float yawDeg;              // Unity yaw
    private Vector2 keys;              // x = right, y = forward
    private float turnKeys;
    private float mouseTurn;           // degrees gathered since the last physics step
    private Vector3 spawnPosition;
    private float spawnYawDeg;
    private bool placed;
    private readonly RaycastHit[] hits = new RaycastHit[24];

    /// <summary>
    /// Builds the avatar (switched off) at <paramref name="rosPosition"/> (robot metres, map frame) facing
    /// <paramref name="rosYawDeg"/> (degrees counter-clockwise from +x). Its pose survives every scenario reset because it
    /// is not under the scenario container.
    /// </summary>
    public static HumanAvatar Spawn(Vector2 rosPosition, float rosYawDeg, float radiusM, float worldScale)
    {
        GameObject go = GameObject.CreatePrimitive(PrimitiveType.Capsule);
        go.name = "HumanAvatar";
        try { go.tag = "NPC"; } catch (UnityException) { }
        go.isStatic = false;
        float width = 2f * radiusM * worldScale;   // as ScenarioLoader's spec workers
        go.transform.localScale = new Vector3(width, 2.0f, width);

        Rigidbody rb = go.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;
        rb.interpolation = RigidbodyInterpolation.Interpolate;

        HumanAvatar avatar = go.AddComponent<HumanAvatar>();
        avatar.worldScale = worldScale;
        avatar.radiusM = radiusM;
        avatar.body = rb;
        avatar.spawnPosition = AvatarMotion.ToUnity(rosPosition, worldScale, avatar.unityHeight);
        avatar.spawnYawDeg = -rosYawDeg;           // ROS yaw = -Unity yaw
        WorkerLook.Apply(go, avatar.WorkerClass);
        go.SetActive(false);
        return avatar;
    }

    /// <summary>Puts the avatar in the scene and hands it the keys, or takes it out of the scene.</summary>
    public void SetDriven(bool on)
    {
        if (on)
        {
            gameObject.SetActive(true);
            if (!placed) Respawn();
            Active = true;
        }
        else
        {
            Active = false;
            velocity = Vector2.zero;
            SpeedMps = 0f;
            keys = Vector2.zero;
            turnKeys = 0f;
            mouseTurn = 0f;
            gameObject.SetActive(false);
        }
    }

    /// <summary>Back to the spawn pose, standing still.</summary>
    public void Respawn()
    {
        velocity = Vector2.zero;
        SpeedMps = 0f;
        yawDeg = spawnYawDeg;
        Quaternion rot = Quaternion.Euler(0f, yawDeg, 0f);
        transform.SetPositionAndRotation(spawnPosition, rot);
        if (Body != null)
        {
            Body.position = spawnPosition;
            Body.rotation = rot;
        }
        placed = true;
    }

    private Rigidbody Body
    {
        get
        {
            if (body == null) body = GetComponent<Rigidbody>();
            return body;
        }
    }

    void Update()
    {
        if (!Active) return;
        float x = (Input.GetKey(KeyCode.D) ? 1f : 0f) - (Input.GetKey(KeyCode.A) ? 1f : 0f);
        float y = (Input.GetKey(KeyCode.W) ? 1f : 0f) - (Input.GetKey(KeyCode.S) ? 1f : 0f);
        keys = new Vector2(x, y);
        turnKeys = (Input.GetKey(KeyCode.E) ? 1f : 0f) - (Input.GetKey(KeyCode.Q) ? 1f : 0f);
        if (Input.GetMouseButton(1)) mouseTurn += Input.GetAxis("Mouse X") * mouseTurnDeg;
    }

    void FixedUpdate()
    {
        if (!Active || Body == null) return;
        float dt = Time.fixedDeltaTime;
        yawDeg = AvatarMotion.Turn(yawDeg + mouseTurn, turnKeys, turnRateDegS, dt);
        mouseTurn = 0f;

        Vector2 dir = AvatarMotion.WorldDirection(keys, yawDeg);
        velocity = AvatarMotion.Step(velocity, dir, maxSpeedMps, accelMps2, decelMps2, dt);

        Vector3 from = Body.position;
        Vector2 wanted = velocity * (dt * worldScale);   // Unity units this step
        Vector2 moved = MoveWithSlide(from, wanted);
        // speed is what it really moved: pressing into a rack does not store up speed
        if (dt > 0f) velocity = moved / (dt * worldScale);
        SpeedMps = velocity.magnitude;

        Vector3 to = new Vector3(from.x + moved.x, unityHeight, from.z + moved.y);
        Body.MovePosition(to);
        Body.MoveRotation(Quaternion.Euler(0f, yawDeg, 0f));
    }

    /// <summary>Up to three cast-and-slide passes; returns the displacement (Unity units, x and z) that stays clear.</summary>
    private Vector2 MoveWithSlide(Vector3 from, Vector2 move)
    {
        float skin = skinM * worldScale;
        Vector2 total = Vector2.zero;
        Vector2 rest = move;
        for (int pass = 0; pass < 3 && rest.sqrMagnitude > 1e-8f; pass++)
        {
            Vector3 origin = from + new Vector3(total.x, 0f, total.y);
            float distance = rest.magnitude;
            Vector3 dir = new Vector3(rest.x, 0f, rest.y) / distance;
            RaycastHit hit;
            if (!NearestBlocker(origin, dir, distance + skin, out hit))
            {
                total += rest;
                break;
            }
            Vector2 remaining;
            total += AvatarMotion.Slide(rest, new Vector2(hit.normal.x, hit.normal.z), hit.distance, skin, out remaining);
            rest = remaining;
        }
        return total;
    }

    /// <summary>
    /// The nearest rack, wall or box ahead of the capsule. Ignored: itself, the robot (an ArticulationBody: the avatar
    /// pushes it as scripted workers do), other workers (tag NPC), triggers, the floor, and anything the capsule already
    /// overlaps at the start (so it can always walk out of an overlap).
    /// </summary>
    private bool NearestBlocker(Vector3 origin, Vector3 dir, float maxDistance, out RaycastHit nearest)
    {
        nearest = default(RaycastHit);
        float r = radiusM * worldScale;
        float bottom = 0.15f + r;                         // keep the cast off the floor (top at Unity y 0)
        float top = Mathf.Max(bottom, unityHeight + 2f - r);
        Vector3 p1 = new Vector3(origin.x, bottom, origin.z);
        Vector3 p2 = new Vector3(origin.x, top, origin.z);
        int count = Physics.CapsuleCastNonAlloc(p1, p2, r, dir, hits, maxDistance, Physics.DefaultRaycastLayers,
                                                QueryTriggerInteraction.Ignore);
        bool found = false;
        for (int i = 0; i < count; i++)
        {
            RaycastHit h = hits[i];
            Collider c = h.collider;
            if (c == null || c.transform.IsChildOf(transform)) continue;
            if (h.distance <= 0f) continue;                                   // overlapping at the start
            if (h.normal.y > 0.7f) continue;                                  // floor
            if (c.GetComponentInParent<ArticulationBody>() != null) continue; // the robot
            if (IsWorker(c.transform)) continue;
            if (found && h.distance >= nearest.distance) continue;
            nearest = h;
            found = true;
        }
        return found;
    }

    private static bool IsWorker(Transform t)
    {
        for (; t != null; t = t.parent)
        {
            if (t.CompareTag("NPC")) return true;
        }
        return false;
    }
}
