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

    [Header("Movement Settings")]
    [Tooltip("Walking speed in real m/s (default 0.6 m/s -> 2.4 Unity units/s).")]
    public float speedMps = 0.6f;
    public float worldScale = 4.0f;
    public bool isPatrolling = true;

    [Header("ROS Integration")]
    public string toggleTopic = "/sim/spawn_npc";

    // Procedural hierarchy transforms for walking animation
    private Transform torso;
    private Transform head;
    private Transform armLeft;
    private Transform armRight;
    private Transform legLeft;
    private Transform legRight;

    private bool movingToB = true;
    private ROSConnection ros;

    void Awake()
    {
        AssembleHumanoidModel();
    }

    void Start()
    {
        transform.position = waypointA;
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

    void Update()
    {
        // Hotkey 'H' to toggle NPC patrol in Unity Game View
        if (Input.GetKeyDown(KeyCode.H))
        {
            isPatrolling = !isPatrolling;
            Debug.Log($"[HumanoidWorker] Patrol dynamic obstacle toggled: {(isPatrolling ? "ACTIVE (Walking across aisle)" : "PAUSED")}");
        }

        if (!isPatrolling) return;

        // Move towards target waypoint
        Vector3 target = movingToB ? waypointB : waypointA;
        float actualSpeed = speedMps * worldScale; // 2.4 Unity units/s
        Vector3 step = Vector3.MoveTowards(transform.position, target, actualSpeed * Time.deltaTime);
        transform.position = step;

        // Rotate smoothly towards walking direction
        Vector3 moveDir = target - transform.position;
        moveDir.y = 0f;
        if (moveDir.sqrMagnitude > 0.01f)
        {
            Quaternion targetRot = Quaternion.LookRotation(moveDir.normalized);
            transform.rotation = Quaternion.Slerp(transform.rotation, targetRot, 8f * Time.deltaTime);
        }

        // Check waypoint arrival
        if (Vector3.Distance(new Vector3(transform.position.x, 0f, transform.position.z),
                             new Vector3(target.x, 0f, target.z)) < 0.25f)
        {
            movingToB = !movingToB;
        }

        // Animate natural walking gait
        AnimateWalkCycle(actualSpeed);
    }

    private void AnimateWalkCycle(float speed)
    {
        float frequency = 4.2f;
        float walkTime = Time.time * frequency;
        float armSwingAngle = Mathf.Sin(walkTime) * 26f;
        float legSwingAngle = Mathf.Sin(walkTime) * 22f;

        if (armLeft != null) armLeft.localRotation = Quaternion.Euler(armSwingAngle, 0f, 0f);
        if (armRight != null) armRight.localRotation = Quaternion.Euler(-armSwingAngle, 0f, 0f);
        if (legLeft != null) legLeft.localRotation = Quaternion.Euler(-legSwingAngle, 0f, 0f);
        if (legRight != null) legRight.localRotation = Quaternion.Euler(legSwingAngle, 0f, 0f);

        // Subtle torso vertical bounce (step compression)
        if (torso != null)
        {
            float bounce = Mathf.Abs(Mathf.Sin(walkTime)) * 0.03f;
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

        var rb = GetComponent<Rigidbody>();
        if (rb == null) rb = gameObject.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;

        // Clean up any previous procedural visuals
        Transform oldVisual = transform.Find("VisualRoot");
        if (oldVisual != null) DestroyImmediate(oldVisual.gameObject);

        GameObject rootVisual = new GameObject("VisualRoot");
        rootVisual.transform.SetParent(transform, false);

        // Materials
        Material matVest = CreateMaterial(new Color(1.0f, 0.38f, 0.0f)); // Hi-Vis Safety Orange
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
