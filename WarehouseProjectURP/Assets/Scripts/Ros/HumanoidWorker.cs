using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Procedural High-Visibility Humanoid Warehouse Worker NPC.
/// Acts as a dynamic obstacle patrolling back and forth across the main warehouse aisle.
/// Used to demonstrate real-time dynamic obstacle avoidance and benchmark A* vs D* Lite replan latency.
/// 
/// Features:
/// 1. Realistic industrial worker model: High-vis orange vest (#FF6B00), reflective stripes, yellow hard hat, boots.
/// 2. Natural walking gait: Synchronized arm and leg swinging with subtle torso bobbing.
/// 3. Raycast LiDAR detectable: CapsuleCollider on Default layer tagged "NPC", detected on /scan.
/// 4. Interactive toggles: Hotkey 'H' in Unity Game View, or ROS /sim/spawn_npc topic, or Inspector checkbox.
/// </summary>
[DisallowMultipleComponent]
public class HumanoidWorker : MonoBehaviour
{
    [Header("Patrol Waypoints (Unity Coordinates)")]
    public Vector3 waypointA = new Vector3(-7.5f, 0f, 2.0f);
    public Vector3 waypointB = new Vector3(7.5f, 0f, 2.0f);

    [Tooltip("Multi-waypoint route (overrides waypointA/waypointB when length >= 2).")]
    public Vector3[] patrolRoute = new Vector3[0];
    public bool loopRoute = true;

    [Header("Movement & Traffic Settings")]
    [Tooltip("Calm walking speed in real m/s (default 0.32 m/s -> 1.28 Unity units/s).")]
    public float speedMps = 0.32f;
    public float worldScale = 4.0f;
    public bool isPatrolling = true;
    [Tooltip("Dwell pause duration at each waypoint in seconds (simulates picking/sorting stops).")]
    public float waypointPauseSec = 1.8f;
    [Tooltip("Safety yield radius around moving AMRs (real m) within which worker slows/stops politely.")]
    public float yieldDistanceM = 2.40f;
    [Tooltip("Full-stop hold radius around an AMR actively picking/placing cargo (real m).")]
    public float manipHoldDistanceM = 3.00f;
    public Color vestColor = new Color(1.0f, 0.38f, 0.0f);

    // Procedural hierarchy transforms for walking animation
    private Transform torso;
    private Transform head;
    private Transform armLeft;
    private Transform armRight;
    private Transform legLeft;
    private Transform legRight;
    private Material vestMatInstance;

    private bool movingToB = true;
    private int routeIndex = 1;
    private int routeDirection = 1;
    private float pauseTimer = 0f;
    private float gaitPhase = 0f;
    private float currentSpeedMps = 0f;
    private ROSConnection ros;
    private DiffDriveController cachedRobotDrive;
    private ManipulatorCarrier cachedItemCarrier; // ADR-085: the arm carrier is ManipulatorCarrier on this branch

    void Awake()
    {
        AssembleHumanoidModel();
    }

    void Start()
    {
        if (patrolRoute != null && patrolRoute.Length >= 2)
        {
            transform.position = patrolRoute[0];
            routeIndex = 1;
        }
        else
        {
            transform.position = waypointA;
        }
        gaitPhase = UnityEngine.Random.Range(0f, Mathf.PI * 2f);
        ros = ROSConnection.GetOrCreateInstance();
        try
        {
            ros.Subscribe<BoolMsg>(toggleTopic, OnToggleNpcMsg);
        }
        catch (Exception ex)
        {
            Debug.LogWarning($"[HumanoidWorker] ROS subscribe error: {ex.Message}");
        }
    }

    public void SetVestColor(Color col)
    {
        vestColor = col;
        if (vestMatInstance != null) vestMatInstance.color = col;
    }

    [Header("ROS Integration")]
    public string toggleTopic = "/sim/spawn_npc";

    private float EvaluateTrafficYieldFactor(Vector3 moveDir)
    {
        if (yieldDistanceM <= 0.05f || moveDir.sqrMagnitude < 1e-4f) return 1.0f;
        Vector3 fwd = moveDir.normalized;
        float minFactor = 1.0f;

        // 1. Explicit right-of-way yield to the mobile manipulator AMR
        if (cachedRobotDrive == null) cachedRobotDrive = UnityEngine.Object.FindObjectOfType<DiffDriveController>();
        if (cachedItemCarrier == null && cachedRobotDrive != null)
            cachedItemCarrier = cachedRobotDrive.GetComponent<ManipulatorCarrier>();

        if (cachedRobotDrive != null)
        {
            Transform robotTf = cachedRobotDrive.BaseBody != null ? cachedRobotDrive.BaseBody : cachedRobotDrive.transform;
            Vector3 toRobot = robotTf.position - transform.position;
            toRobot.y = 0f;
            float distM = toRobot.magnitude / Mathf.Max(0.01f, worldScale);
            float align = distM > 0.05f ? Vector3.Dot(fwd, toRobot.normalized) : 1f;

            // Full stop if robot is actively docking/picking nearby so worker never disturbs picking!
            if (cachedItemCarrier != null && cachedItemCarrier.IsManipulating && distM <= manipHoldDistanceM)
            {
                return 0.0f;
            }
            // Yield smoothly & come to a full stop before entering AMR's path
            if (distM <= 1.25f || (align > 0.25f && distM <= yieldDistanceM))
            {
                float ratio = Mathf.Clamp01((distM - 1.15f) / Mathf.Max(0.30f, yieldDistanceM - 1.15f));
                minFactor = Mathf.Min(minFactor, ratio * 0.85f);
            }
        }

        // 2. Yield to fellow NPC workers to prevent crowding in walkways
        float npcCheckUnity = 1.10f * worldScale;
        Collider[] hits = Physics.OverlapSphere(transform.position + Vector3.up * 1.0f, npcCheckUnity);
        foreach (Collider c in hits)
        {
            if (c == null || c.transform.IsChildOf(transform) || c.isTrigger) continue;
            if (!c.CompareTag("NPC")) continue;
            Vector3 toOther = c.transform.position - transform.position;
            toOther.y = 0f;
            float distM = toOther.magnitude / Mathf.Max(0.01f, worldScale);
            if (distM < 0.05f) continue;
            float align = Vector3.Dot(fwd, toOther.normalized);
            if (align > 0.45f)
            {
                float ratio = Mathf.Clamp01((distM - 0.55f) / 0.55f);
                minFactor = Mathf.Min(minFactor, Mathf.Lerp(0.10f, 1.0f, ratio));
            }
        }
        return minFactor;
    }

    void Update()
    {
        // Hotkey 'H' to toggle NPC patrol in Unity Game View
        if (Input.GetKeyDown(KeyCode.H))
        {
            isPatrolling = !isPatrolling;
            Debug.Log($"[HumanoidWorker] Patrol dynamic obstacle toggled: {(isPatrolling ? "ACTIVE (Orderly Walkway Patrol)" : "PAUSED")}");
        }

        if (!isPatrolling)
        {
            currentSpeedMps = Mathf.MoveTowards(currentSpeedMps, 0f, 1.5f * Time.deltaTime);
            AnimateWalkCycle(currentSpeedMps * worldScale);
            return;
        }

        if (pauseTimer > 0f)
        {
            pauseTimer -= Time.deltaTime;
            currentSpeedMps = Mathf.MoveTowards(currentSpeedMps, 0f, 1.5f * Time.deltaTime);
            AnimateWalkCycle(currentSpeedMps * worldScale);
            return;
        }

        bool useMultiRoute = (patrolRoute != null && patrolRoute.Length >= 2);
        Vector3 target = useMultiRoute
            ? patrolRoute[Mathf.Clamp(routeIndex, 0, patrolRoute.Length - 1)]
            : (movingToB ? waypointB : waypointA);

        Vector3 moveDir = target - transform.position;
        moveDir.y = 0f;

        float trafficFactor = EvaluateTrafficYieldFactor(moveDir);
        float targetSpeedMps = speedMps * trafficFactor;
        currentSpeedMps = Mathf.MoveTowards(currentSpeedMps, targetSpeedMps, 1.2f * Time.deltaTime);
        float actualSpeed = currentSpeedMps * worldScale;
        if (actualSpeed > 0.005f)
        {
            transform.position = Vector3.MoveTowards(transform.position, target, actualSpeed * Time.deltaTime);
        }

        // Rotate smoothly towards walking direction
        if (moveDir.sqrMagnitude > 0.01f)
        {
            Quaternion targetRot = Quaternion.LookRotation(moveDir.normalized);
            transform.rotation = Quaternion.Slerp(transform.rotation, targetRot, 8f * Time.deltaTime);
        }

        // Check waypoint arrival
        if (Vector3.Distance(new Vector3(transform.position.x, 0f, transform.position.z),
                             new Vector3(target.x, 0f, target.z)) < 0.25f)
        {
            if (useMultiRoute)
            {
                if (loopRoute)
                {
                    routeIndex = (routeIndex + 1) % patrolRoute.Length;
                }
                else
                {
                    routeIndex += routeDirection;
                    if (routeIndex >= patrolRoute.Length || routeIndex < 0)
                    {
                        routeDirection = -routeDirection;
                        routeIndex = Mathf.Clamp(routeIndex + routeDirection * 2, 0, patrolRoute.Length - 1);
                    }
                }
            }
            else
            {
                movingToB = !movingToB;
            }
            if (waypointPauseSec > 0.01f) pauseTimer = waypointPauseSec;
        }

        // Animate natural walking gait scaled by current walking speed
        AnimateWalkCycle(actualSpeed);
    }

    private void AnimateWalkCycle(float speed)
    {
        if (speed < 0.05f)
        {
            if (armLeft != null) armLeft.localRotation = Quaternion.Slerp(armLeft.localRotation, Quaternion.identity, 8f * Time.deltaTime);
            if (armRight != null) armRight.localRotation = Quaternion.Slerp(armRight.localRotation, Quaternion.identity, 8f * Time.deltaTime);
            if (legLeft != null) legLeft.localRotation = Quaternion.Slerp(legLeft.localRotation, Quaternion.identity, 8f * Time.deltaTime);
            if (legRight != null) legRight.localRotation = Quaternion.Slerp(legRight.localRotation, Quaternion.identity, 8f * Time.deltaTime);
            return;
        }

        float frequency = 4.2f * Mathf.Clamp(speed / (0.6f * worldScale), 0.4f, 1.8f);
        gaitPhase += Time.deltaTime * frequency;
        float armSwingAngle = Mathf.Sin(gaitPhase) * 26f;
        float legSwingAngle = Mathf.Sin(gaitPhase) * 22f;

        if (armLeft != null) armLeft.localRotation = Quaternion.Euler(armSwingAngle, 0f, 0f);
        if (armRight != null) armRight.localRotation = Quaternion.Euler(-armSwingAngle, 0f, 0f);
        if (legLeft != null) legLeft.localRotation = Quaternion.Euler(-legSwingAngle, 0f, 0f);
        if (legRight != null) legRight.localRotation = Quaternion.Euler(legSwingAngle, 0f, 0f);

        // Subtle torso vertical bounce (step compression)
        if (torso != null)
        {
            float bounce = Mathf.Abs(Mathf.Sin(gaitPhase)) * 0.03f;
            torso.localPosition = new Vector3(0f, 0.95f + bounce, 0f);
        }
    }

    private void OnToggleNpcMsg(BoolMsg msg)
    {
        isPatrolling = msg.data;
        Debug.Log($"[HumanoidWorker] ROS toggle received: isPatrolling={isPatrolling}");
    }

    /// <summary>
    /// Procedurally constructs a complete, visually rich 3D warehouse worker model
    /// with safety hard hat, high-vis vest, work pants, and articulated limbs.
    /// </summary>
    private void AssembleHumanoidModel()
    {
        // 1. Collider & Rigidbody for LiDAR detection and collision reporting
        gameObject.tag = "NPC";
        gameObject.layer = 0; // Default layer (hit by LiDAR raycasts)

        var col = GetComponent<CapsuleCollider>();
        if (col == null) col = gameObject.AddComponent<CapsuleCollider>();
        col.center = new Vector3(0f, 1.0f, 0f);
        col.radius = 0.45f;
        col.height = 2.05f;
        col.sharedMaterial = PhysicsStandard.MaterialOf(SurfaceMaterial.Plastic);

        var rb = GetComponent<Rigidbody>();
        if (rb == null) rb = gameObject.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;
        rb.mass = PhysicsStandard.UnityMassKg(70f, Vector3.one); // Calibrated 70 kg real human mass

        // Clean up any previous procedural visuals
        Transform oldVisual = transform.Find("VisualRoot");
        if (oldVisual != null) DestroyImmediate(oldVisual.gameObject);

        GameObject rootVisual = new GameObject("VisualRoot");
        rootVisual.transform.SetParent(transform, false);

        // Materials
        vestMatInstance = CreateMaterial(vestColor); // Hi-Vis Safety Vest
        Material matVest = vestMatInstance;
        Material matStripe = CreateMaterial(new Color(0.92f, 0.94f, 0.96f)); // Reflective Silver
        Material matHelmet = CreateMaterial(new Color(1.0f, 0.82f, 0.05f)); // Yellow Hard Hat
        Material matSkin = CreateMaterial(new Color(0.94f, 0.78f, 0.65f)); // Skin tone
        Material matPants = CreateMaterial(new Color(0.12f, 0.18f, 0.28f)); // Navy Blue Trousers
        Material matBoots = CreateMaterial(new Color(0.12f, 0.12f, 0.14f)); // Steel-toe Boots
        Material matGloves = CreateMaterial(new Color(0.25f, 0.25f, 0.25f)); // Gray Gloves

        // 2. Torso with High-Vis Safety Vest
        GameObject torsoObj = new GameObject("Torso");
        torsoObj.transform.SetParent(rootVisual.transform, false);
        torsoObj.transform.localPosition = new Vector3(0f, 0.95f, 0f);
        torso = torsoObj.transform;

        // Main upper body
        CreatePrimitiveMesh(torsoObj, PrimitiveType.Cube, new Vector3(0.52f, 0.58f, 0.30f), new Vector3(0f, 0.30f, 0f), matVest);

        // Reflective horizontal safety bands
        CreatePrimitiveMesh(torsoObj, PrimitiveType.Cube, new Vector3(0.53f, 0.06f, 0.31f), new Vector3(0f, 0.36f, 0f), matStripe);
        CreatePrimitiveMesh(torsoObj, PrimitiveType.Cube, new Vector3(0.53f, 0.06f, 0.31f), new Vector3(0f, 0.18f, 0f), matStripe);

        // 3. Head & Yellow Safety Helmet
        GameObject headObj = new GameObject("Head");
        headObj.transform.SetParent(torsoObj.transform, false);
        headObj.transform.localPosition = new Vector3(0f, 0.68f, 0f);
        head = headObj.transform;

        CreatePrimitiveMesh(headObj, PrimitiveType.Sphere, new Vector3(0.24f, 0.26f, 0.24f), Vector3.zero, matSkin);
        // Hard hat dome
        CreatePrimitiveMesh(headObj, PrimitiveType.Sphere, new Vector3(0.28f, 0.18f, 0.30f), new Vector3(0f, 0.10f, 0f), matHelmet);
        // Hard hat brim
        CreatePrimitiveMesh(headObj, PrimitiveType.Cube, new Vector3(0.32f, 0.03f, 0.34f), new Vector3(0f, 0.04f, 0.03f), matHelmet);

        // 4. Articulated Shoulders & Arms
        // Left Arm
        GameObject armLObj = new GameObject("Arm_Left");
        armLObj.transform.SetParent(torsoObj.transform, false);
        armLObj.transform.localPosition = new Vector3(-0.32f, 0.54f, 0f);
        armLeft = armLObj.transform;
        CreatePrimitiveMesh(armLObj, PrimitiveType.Cylinder, new Vector3(0.12f, 0.28f, 0.12f), new Vector3(0f, -0.28f, 0f), matVest);
        CreatePrimitiveMesh(armLObj, PrimitiveType.Sphere, new Vector3(0.12f, 0.12f, 0.12f), new Vector3(0f, -0.58f, 0f), matGloves);

        // Right Arm
        GameObject armRObj = new GameObject("Arm_Right");
        armRObj.transform.SetParent(torsoObj.transform, false);
        armRObj.transform.localPosition = new Vector3(0.32f, 0.54f, 0f);
        armRight = armRObj.transform;
        CreatePrimitiveMesh(armRObj, PrimitiveType.Cylinder, new Vector3(0.12f, 0.28f, 0.12f), new Vector3(0f, -0.28f, 0f), matVest);
        CreatePrimitiveMesh(armRObj, PrimitiveType.Sphere, new Vector3(0.12f, 0.12f, 0.12f), new Vector3(0f, -0.58f, 0f), matGloves);

        // 5. Articulated Legs & Steel-Toe Boots
        // Left Leg
        GameObject legLObj = new GameObject("Leg_Left");
        legLObj.transform.SetParent(rootVisual.transform, false);
        legLObj.transform.localPosition = new Vector3(-0.15f, 0.90f, 0f);
        legLeft = legLObj.transform;
        CreatePrimitiveMesh(legLObj, PrimitiveType.Cylinder, new Vector3(0.16f, 0.42f, 0.16f), new Vector3(0f, -0.42f, 0f), matPants);
        CreatePrimitiveMesh(legLObj, PrimitiveType.Cube, new Vector3(0.16f, 0.14f, 0.26f), new Vector3(0f, -0.84f, 0.05f), matBoots);

        // Right Leg
        GameObject legRObj = new GameObject("Leg_Right");
        legRObj.transform.SetParent(rootVisual.transform, false);
        legRObj.transform.localPosition = new Vector3(0.15f, 0.90f, 0f);
        legRight = legRObj.transform;
        CreatePrimitiveMesh(legRObj, PrimitiveType.Cylinder, new Vector3(0.16f, 0.42f, 0.16f), new Vector3(0f, -0.42f, 0f), matPants);
        CreatePrimitiveMesh(legRObj, PrimitiveType.Cube, new Vector3(0.16f, 0.14f, 0.26f), new Vector3(0f, -0.84f, 0.05f), matBoots);
    }

    private GameObject CreatePrimitiveMesh(GameObject parent, PrimitiveType type, Vector3 scale, Vector3 localPos, Material mat)
    {
        GameObject part = GameObject.CreatePrimitive(type);
        part.name = $"{parent.name}_{type}";
        part.transform.SetParent(parent.transform, false);
        part.transform.localPosition = localPos;
        part.transform.localScale = scale;

        // Visual only: remove collider from sub-parts so the root CapsuleCollider handles PhysX & raycasts cleanly
        var subCol = part.GetComponent<Collider>();
        if (subCol != null) DestroyImmediate(subCol);

        var rend = part.GetComponent<Renderer>();
        if (rend != null && mat != null) rend.material = mat;

        return part;
    }

    private Material CreateMaterial(Color color)
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        Material mat = new Material(shader);
        mat.color = color;
        return mat;
    }
}
