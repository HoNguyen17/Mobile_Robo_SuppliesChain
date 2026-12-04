using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Resets the robot pose and scenario obstacles in response to ROS /sim/reset_scenario,
/// and allows interactive manual testing:
/// - Press 'O' or '0' (or 'B') in Unity Game view to drop/toggle an obstacle directly in front of the robot!
/// - Pre-places a non-static, bright red draggable obstacle in the main aisle that the user can freely move with mouse.
/// </summary>
[DisallowMultipleComponent]
public class ScenarioLoader : MonoBehaviour
{
    public string resetTopic = "/sim/reset_scenario";
    public string obstacleToggleTopic = "/sim/spawn_obstacle";
    public string ackTopic = "/sim/ack";

    [Tooltip("Default start position in Unity coordinates. Converts from ROS (5.01, -0.05, 0).")]
    public Vector3 defaultStartUnityPos = new Vector3(0.20f, 0.08f, 20.04f);
    public Vector3 defaultStartUnityEuler = Vector3.zero;

    [Tooltip("Spawns an animated humanoid worker patrolling across the main aisle by default to test dynamic avoidance.")]
    public bool spawnHumanoidPatrol = true;

    private ROSConnection ros;
    private DiffDriveController drive;
    private GameObject scenarioObstacleContainer;
    private GameObject manualDynamicObstacle;
    private GameObject prePlacedDraggableObstacle;
    private GameObject humanoidWorkerObj;

    void Start()
    {
        drive = GetComponent<DiffDriveController>();
        if (transform.position.sqrMagnitude > 0.01f)
        {
            defaultStartUnityPos = transform.position;
            defaultStartUnityEuler = transform.eulerAngles;
        }
        ros = ROSConnection.GetOrCreateInstance();
        try { ros.RegisterPublisher<StringMsg>(ackTopic); } catch {}
        ros.Subscribe<StringMsg>(resetTopic, OnResetScenario);
        ros.Subscribe<EmptyMsg>(obstacleToggleTopic, (msg) => ToggleObstacleInFrontOfRobot());

        // Pre-place a non-static, draggable obstacle in the main warehouse aisle for easy mouse-dragging
        SpawnDraggableAisleObstacle();

        // Spawn a procedural high-vis humanoid worker patrolling the central aisle by default
        SpawnDefaultPatrollingHumanoid();
    }

    private void SpawnDefaultPatrollingHumanoid()
    {
        Color vestOrange = new Color(1.0f, 0.38f, 0.0f);
        Color vestLime = new Color(0.68f, 0.92f, 0.08f);
        Color vestAmber = new Color(1.0f, 0.72f, 0.0f);
        Color vestCyan = new Color(0.10f, 0.78f, 0.95f);

        // Clean up any stale legacy extra workers (5..8)
        for (int oldIdx = 5; oldIdx <= 8; oldIdx++)
        {
            GameObject stale = GameObject.Find($"Warehouse_Humanoid_Worker_{oldIdx}");
            if (stale != null) Destroy(stale);
        }

        // Orderly, verified rack-free & dock-free pedestrian walkways at calm speeds (0.28-0.34 m/s) with dwell pauses
        // Lane 1: East Main Corridor (X = +6.25, safely midway between X=0 and X=+12.5 rack columns)
        SpawnMultiWaypointWorker("Warehouse_Humanoid_Worker",
            new[] { new Vector3(6.25f, 0f, -9.5f), new Vector3(6.25f, 0f, +9.5f) },
            0.34f, 1.8f, false, vestOrange);

        // Lane 2: West Main Corridor (X = -6.25, safely midway between X=-12.5 and X=0 rack columns)
        SpawnMultiWaypointWorker("Warehouse_Humanoid_Worker_2",
            new[] { new Vector3(-6.25f, 0f, +9.5f), new Vector3(-6.25f, 0f, -9.5f) },
            0.32f, 1.8f, false, vestLime);

        // Lane 3: Central Crosswalk Spine (Z = 0.0, 4.3 u clear of R02/R06/R10 & R11/R07/R04)
        SpawnMultiWaypointWorker("Warehouse_Humanoid_Worker_3",
            new[] { new Vector3(-16.0f, 0f, 0.0f), new Vector3(+16.0f, 0f, 0.0f) },
            0.30f, 2.2f, false, vestAmber);

        // Lane 4: North Staging Walkway (Z = +19.5, well clear of north racks at Z=+15.0)
        SpawnMultiWaypointWorker("Warehouse_Humanoid_Worker_4",
            new[] { new Vector3(-14.0f, 0f, +19.5f), new Vector3(+14.0f, 0f, +19.5f) },
            0.28f, 2.0f, false, vestCyan);

        CreatePedestrianWalkwayGuides();
        humanoidWorkerObj = GameObject.Find("Warehouse_Humanoid_Worker");
        Debug.Log("[ScenarioLoader] Spawned 4 orderly Humanoid Workers on verified rack-free walkways (0.28-0.34 m/s, full AMR yield).");
    }

    private void CreatePedestrianWalkwayGuides()
    {
        GameObject guides = GameObject.Find("Pedestrian_Walkway_Guides");
        if (guides != null) return;
        guides = new GameObject("Pedestrian_Walkway_Guides");
        Shader sh = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        Material mat = new Material(sh);
        mat.color = new Color(0.95f, 0.78f, 0.12f);

        (Vector3 center, Vector3 scale)[] lanes =
        {
            (new Vector3(+6.25f, 0.008f, 0f), new Vector3(0.08f, 0.006f, 19.0f)),
            (new Vector3(-6.25f, 0.008f, 0f), new Vector3(0.08f, 0.006f, 19.0f)),
            (new Vector3(0f, 0.008f, 0f),     new Vector3(32.0f, 0.006f, 0.08f)),
            (new Vector3(0f, 0.008f, +19.5f), new Vector3(28.0f, 0.006f, 0.08f)),
        };
        for (int i = 0; i < lanes.Length; i++)
        {
            GameObject strip = GameObject.CreatePrimitive(PrimitiveType.Cube);
            strip.name = $"WalkwayLine_{i}";
            strip.transform.SetParent(guides.transform, false);
            strip.transform.position = lanes[i].center;
            strip.transform.localScale = lanes[i].scale;
            var col = strip.GetComponent<Collider>();
            if (col != null) Destroy(col);
            var rend = strip.GetComponent<Renderer>();
            if (rend != null) rend.sharedMaterial = mat;
        }
    }

    private HumanoidWorker SpawnMultiWaypointWorker(string name, Vector3[] route, float speedMps, float pauseSec, bool loop, Color vestTint)
    {
        GameObject obj = GameObject.Find(name);
        if (obj == null)
        {
            obj = new GameObject(name);
        }
        obj.transform.position = route != null && route.Length > 0 ? route[0] : Vector3.zero;
        var worker = obj.GetComponent<HumanoidWorker>() ?? obj.AddComponent<HumanoidWorker>();
        worker.patrolRoute = route;
        worker.loopRoute = loop;
        worker.waypointPauseSec = pauseSec;
        if (route != null && route.Length >= 2)
        {
            worker.waypointA = route[0];
            worker.waypointB = route[route.Length - 1];
        }
        worker.speedMps = speedMps;
        worker.worldScale = 4.0f;
        worker.isPatrolling = spawnHumanoidPatrol;
        worker.SetVestColor(vestTint);
        return worker;
    }

    void Update()
    {
        // Support both letter 'O' and number '0', as well as 'B' (Box)
        if (Input.GetKeyDown(KeyCode.O) || Input.GetKeyDown(KeyCode.Alpha0) || 
            Input.GetKeyDown(KeyCode.Keypad0) || Input.GetKeyDown(KeyCode.B))
        {
            ToggleObstacleInFrontOfRobot();
        }

        // Keep draggable obstacle firmly on the floor so dragging in Scene view never lifts it above the LiDAR plane
        if (prePlacedDraggableObstacle != null)
        {
            Vector3 pos = prePlacedDraggableObstacle.transform.position;
            if (Mathf.Abs(pos.y - 1.5f) > 0.1f)
            {
                pos.y = 1.5f;
                prePlacedDraggableObstacle.transform.position = pos;
            }
        }
    }

    void OnDestroy()
    {
        if (ros != null)
        {
            ros.Unsubscribe(resetTopic);
            ros.Unsubscribe(obstacleToggleTopic);
        }
    }

    private static void SetTagSafely(GameObject go, string tagName)
    {
        try 
        { 
            go.tag = tagName; 
        } 
        catch 
        { 
            try { go.tag = "FloorBoxes"; } catch {} 
        }
    }

    /// <summary>
    /// Spawns a dedicated non-static, bright red box in the warehouse corridor that the user
    /// can select and move around with Unity's Move tool (W) without it being locked by static batching!
    /// </summary>
    private void SpawnDraggableAisleObstacle()
    {
        prePlacedDraggableObstacle = GameObject.Find("Dynamic_Draggable_Obstacle");
        if (prePlacedDraggableObstacle == null)
        {
            prePlacedDraggableObstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
            prePlacedDraggableObstacle.name = "Dynamic_Draggable_Obstacle";
        }

        SetTagSafely(prePlacedDraggableObstacle, "Obstacle");
        prePlacedDraggableObstacle.isStatic = false; // NON-STATIC! Can be freely dragged by mouse!

        // Position in an open side staging bay away from central rack corners (user can drag freely into aisle)
        prePlacedDraggableObstacle.transform.position = new Vector3(17.5f, 1.5f, 18.0f);
        prePlacedDraggableObstacle.transform.localScale = new Vector3(1.3f, 3.0f, 1.3f);

        var rb = prePlacedDraggableObstacle.GetComponent<Rigidbody>();
        if (rb == null) rb = prePlacedDraggableObstacle.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;

        // Apply distinct hazard striped / bright red material
        Renderer rend = prePlacedDraggableObstacle.GetComponent<Renderer>();
        if (rend != null)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            if (shader != null)
            {
                Material mat = new Material(shader);
                mat.color = new Color(0.95f, 0.15f, 0.15f); // Bright Red Hazard
                rend.material = mat;
            }
        }

        Debug.Log("ScenarioLoader: 'Dynamic_Draggable_Obstacle' ready in aisle. Press 'O' or '0' to drop an obstacle, or drag this red cube in Scene view!");
    }

    /// <summary>
    /// Hotkey 'O' or '0': Toggles an obstacle 2.5m directly ahead of the robot.
    /// </summary>
    public void ToggleObstacleInFrontOfRobot()
    {
        if (manualDynamicObstacle != null)
        {
            Destroy(manualDynamicObstacle);
            manualDynamicObstacle = null;
            Debug.Log("[OBSTACLE CLEARED] Dynamic obstacle removed from path. Robot path will clear!");
            return;
        }

        Transform body = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
        // 7.0m in Unity world space = 1.75m in robot space (optimal LiDAR lookahead window)
        Vector3 spawnPos = body.position + body.forward * 7.0f;
        spawnPos.y = 1.5f; // Grounded: extends from 0 to 3m height

        manualDynamicObstacle = CreateObstacleBox(spawnPos, new Vector3(1.3f, 3.0f, 1.3f), "Dynamic_Obstacle_Box");
        manualDynamicObstacle.isStatic = false;

        Renderer rend = manualDynamicObstacle.GetComponent<Renderer>();
        if (rend != null)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            if (shader != null)
            {
                Material mat = new Material(shader);
                mat.color = new Color(1.0f, 0.1f, 0.1f); // Bright Red Hazard
                rend.material = mat;
            }
        }

        Debug.Log($"[OBSTACLE SPAWNED] Dynamic obstacle placed 2.5m ahead of robot at {spawnPos}! Robot LiDAR will detect and replan. (Press 'O' or '0' again to remove)");
    }

    private void OnResetScenario(StringMsg msg)
    {
        string scenarioId = msg.data.Trim().ToUpper();
        try
        {
            ResetRobotPose();
            SetupScenarioObstacles(scenarioId);
            SendAck("reset_scenario", true, "");
            Debug.Log($"ScenarioLoader: Reset scenario {scenarioId} successfully.");
        }
        catch (Exception ex)
        {
            SendAck("reset_scenario", false, ex.Message);
            Debug.LogError($"ScenarioLoader reset error: {ex}");
        }
    }

    private void ResetRobotPose()
    {
        if (drive == null)
        {
            drive = GetComponent<DiffDriveController>();
        }

        if (drive != null)
        {
            drive.Stop();
        }

        transform.position = defaultStartUnityPos;
        transform.rotation = Quaternion.Euler(defaultStartUnityEuler);

        ArticulationBody rootAb = null;
        if (drive != null && drive.BaseBody != null)
        {
            rootAb = drive.BaseBody.GetComponent<ArticulationBody>();
        }

        if (rootAb == null)
        {
            Transform link = transform.Find("base_footprint/base_link") ?? transform.Find("base_link");
            if (link != null)
            {
                rootAb = link.GetComponent<ArticulationBody>();
            }
        }

        if (rootAb == null)
        {
            foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>())
            {
                Transform parent = body.transform.parent;
                if (parent == null || parent.GetComponentInParent<ArticulationBody>() == null)
                {
                    rootAb = body;
                    break;
                }
            }
        }

        if (rootAb != null)
        {
            rootAb.velocity = Vector3.zero;
            rootAb.angularVelocity = Vector3.zero;
            rootAb.TeleportRoot(defaultStartUnityPos, Quaternion.Euler(defaultStartUnityEuler));

            foreach (ArticulationBody body in GetComponentsInChildren<ArticulationBody>())
            {
                body.velocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
            }
        }
        else
        {
            var rb = GetComponent<Rigidbody>();
            if (rb != null)
            {
                rb.velocity = Vector3.zero;
                rb.angularVelocity = Vector3.zero;
            }
        }
    }

    private void SetupScenarioObstacles(string scenarioId)
    {
        if (scenarioObstacleContainer != null)
        {
            Destroy(scenarioObstacleContainer);
        }

        scenarioObstacleContainer = new GameObject($"ScenarioObstacles_{scenarioId}");

        if (scenarioId == "S-01")
        {
            // S-01: Single 0.5m box on path (ROS: x=0.0, y=0.0 -> Unity: X=0, Z=0)
            CreateObstacleBox(new Vector3(0f, 1f, 0f), new Vector3(2f, 2f, 2f), "S01_Box");
        }
        else if (scenarioId == "S-02")
        {
            // S-02: 1.0m corridor (Unity: 4m wide) with boxes along sides
            for (int i = -3; i <= 3; i++)
            {
                float z = i * 4f;
                CreateObstacleBox(new Vector3(-2.5f, 1f, z), new Vector3(1.5f, 2f, 3f), $"S02_Left_{i}");
                CreateObstacleBox(new Vector3(2.5f, 1f, z), new Vector3(1.5f, 2f, 3f), $"S02_Right_{i}");
            }
        }
        else if (scenarioId == "S-03")
        {
            // S-03: Dead end - row of boxes closing the primary route
            for (int i = -2; i <= 2; i++)
            {
                CreateObstacleBox(new Vector3(i * 2f, 1f, 4f), new Vector3(2f, 2f, 2f), $"S03_Wall_{i}");
            }
        }
        else if (scenarioId == "S-04")
        {
            // S-04: Crossing NPC worker moving across path at 0.5 m/s
            CreateCrossingNpc(new Vector3(-6f, 1f, 0f), new Vector3(6f, 1f, 0f), 0.5f, "S04_Worker");
        }
        else if (scenarioId == "S-05")
        {
            // S-05: Structured multi-worker aisle traffic + staged pallets
            Color cOrange = new Color(1.0f, 0.38f, 0.0f);
            Color cLime = new Color(0.68f, 0.92f, 0.08f);
            Color cCyan = new Color(0.10f, 0.78f, 0.95f);
            CreateRouteNpc("S05_Worker_Cross1", new[] { new Vector3(-8f, 0f, 0f), new Vector3(8f, 0f, 0f) }, 0.34f, 1.4f, false, cOrange);
            CreateRouteNpc("S05_Worker_Cross2", new[] { new Vector3(8f, 0f, +10f), new Vector3(-8f, 0f, +10f) }, 0.32f, 1.4f, false, cLime);
            CreateRouteNpc("S05_Worker_Aisle", new[] { new Vector3(6.25f, 0f, -10f), new Vector3(6.25f, 0f, +10f) }, 0.36f, 1.5f, false, cCyan);
            CreateRouteNpc("S05_Worker_Loop", new[] { new Vector3(-6.25f, 0f, +10f), new Vector3(-6.25f, 0f, -10f) }, 0.34f, 1.5f, false, cOrange);
            CreateObstacleBox(new Vector3(-3.8f, 1f, 0f), new Vector3(1.6f, 2f, 2.2f), "S05_StagedPallet_W");
            CreateObstacleBox(new Vector3(4.2f, 1f, 6f), new Vector3(1.8f, 2f, 1.8f), "S05_StagedPallet_E");
        }
        else if (scenarioId == "S-06")
        {
            // S-06: Busy shift on valid rack-free pedestrian lanes with controlled speeds & AMR yielding
            Color cOrange = new Color(1.0f, 0.38f, 0.0f);
            Color cLime = new Color(0.68f, 0.92f, 0.08f);
            Color cAmber = new Color(1.0f, 0.72f, 0.0f);
            Color cCyan = new Color(0.10f, 0.78f, 0.95f);

            for (int k = -1; k <= 1; k++)
            {
                CreateObstacleBox(new Vector3(k * 1.8f, 1f, 3.2f), new Vector3(1.8f, 2f, 1.6f), $"S06_GateBlock_{k}");
            }
            CreateObstacleBox(new Vector3(-6.2f, 1f, -5.0f), new Vector3(1.5f, 2f, 2.0f), "S06_Cart_SW");
            CreateObstacleBox(new Vector3(6.5f, 1f, -4.0f), new Vector3(1.5f, 2f, 2.0f), "S06_Cart_SE");

            CreateRouteNpc("S06_W1", new[] { new Vector3(-16f, 0f, 0f), new Vector3(16f, 0f, 0f) }, 0.36f, 1.5f, false, cOrange);
            CreateRouteNpc("S06_W2", new[] { new Vector3(16f, 0f, +10f), new Vector3(-16f, 0f, +10f) }, 0.38f, 1.4f, false, cLime);
            CreateRouteNpc("S06_W3", new[] { new Vector3(6.25f, 0f, -14f), new Vector3(6.25f, 0f, 14f) }, 0.40f, 1.5f, false, cCyan);
            CreateRouteNpc("S06_W4", new[] { new Vector3(-6.25f, 0f, 14f), new Vector3(-6.25f, 0f, -14f) }, 0.36f, 1.6f, false, cAmber);
            CreateRouteNpc("S06_W5", new[] { new Vector3(-6.25f, 0f, -9f), new Vector3(6.25f, 0f, -9f), new Vector3(6.25f, 0f, 9.5f), new Vector3(-6.25f, 0f, 9.5f) }, 0.40f, 1.2f, true, cOrange);
            CreateRouteNpc("S06_W6", new[] { new Vector3(6.25f, 0f, 9.5f), new Vector3(-6.25f, 0f, 9.5f), new Vector3(-6.25f, 0f, -9.5f), new Vector3(6.25f, 0f, -9.5f) }, 0.38f, 1.2f, true, cLime);
            CreateRouteNpc("S06_W7", new[] { new Vector3(-18.5f, 0f, -12f), new Vector3(-18.5f, 0f, 12f) }, 0.34f, 1.8f, false, cAmber);
            CreateRouteNpc("S06_W8", new[] { new Vector3(+18.5f, 0f, 12f), new Vector3(+18.5f, 0f, -12f) }, 0.34f, 1.8f, false, cCyan);
        }
    }

    private GameObject CreateRouteNpc(string name, Vector3[] route, float speed, float pauseSec, bool loop, Color vestTint)
    {
        GameObject npc = GameObject.Find(name) ?? new GameObject(name);
        SetTagSafely(npc, "NPC");
        npc.isStatic = false;
        if (scenarioObstacleContainer != null) npc.transform.SetParent(scenarioObstacleContainer.transform);
        var worker = npc.GetComponent<HumanoidWorker>() ?? npc.AddComponent<HumanoidWorker>();
        worker.patrolRoute = route;
        worker.loopRoute = loop;
        worker.waypointPauseSec = pauseSec;
        if (route != null && route.Length >= 2)
        {
            worker.waypointA = route[0];
            worker.waypointB = route[route.Length - 1];
        }
        worker.speedMps = speed;
        worker.worldScale = 4.0f;
        worker.isPatrolling = true;
        worker.SetVestColor(vestTint);
        return npc;
    }

    private GameObject CreateCrossingNpc(Vector3 waypointA, Vector3 waypointB, float speed, string name)
    {
        GameObject npc = GameObject.Find(name);
        if (npc == null) npc = new GameObject(name);
        SetTagSafely(npc, "NPC");
        npc.isStatic = false;
        if (scenarioObstacleContainer != null) npc.transform.SetParent(scenarioObstacleContainer.transform);

        var worker = npc.GetComponent<HumanoidWorker>() ?? npc.AddComponent<HumanoidWorker>();
        worker.waypointA = waypointA;
        worker.waypointB = waypointB;
        worker.speedMps = speed;
        worker.worldScale = 4.0f;
        worker.isPatrolling = true;

        return npc;
    }

    private GameObject CreateObstacleBox(Vector3 localPos, Vector3 size, string name)
    {
        GameObject box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = name;
        SetTagSafely(box, "Obstacle");
        box.isStatic = false;
        if (scenarioObstacleContainer != null)
        {
            box.transform.SetParent(scenarioObstacleContainer.transform);
        }
        box.transform.position = localPos;
        box.transform.localScale = size;

        var rb = box.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;

        return box;
    }

    private void SendAck(string cmd, bool ok, string error)
    {
        string json = $"{{\"cmd\":\"{cmd}\",\"ok\":{(ok ? "true" : "false")},\"error\":\"{error}\"}}";
        try
        {
            if (ros == null) ros = ROSConnection.GetOrCreateInstance();
            ros.Publish(ackTopic, new StringMsg(json));
        }
        catch
        {
            try
            {
                ros.RegisterPublisher<StringMsg>(ackTopic);
                ros.Publish(ackTopic, new StringMsg(json));
            }
            catch (Exception ex)
            {
                Debug.LogWarning($"SendAck error: {ex.Message}");
            }
        }
    }
}
