using System;
using System.Collections.Generic;
using System.IO;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Resets the robot pose and scenario obstacles in response to ROS /sim/reset_scenario,
/// and allows interactive manual testing:
/// - Press 'O' or '0' (or 'B') in Unity Game view to drop/toggle an obstacle directly in front of the robot!
/// - Pre-places a non-static, bright red draggable obstacle in the main aisle that the user can freely move with mouse.
///
/// Two reset protocols (ADR-019). "S-04": the scenarios built in this file, as always. "S-06?seed=7": a scenario from
/// StreamingAssets/scenarios.json, with the draggable and manual boxes switched off and the workers started by the
/// robot leaving its start pose plus a seeded offset. "S-04?seed=7&box=on" (ADR-023) is the same with the draggable box
/// kept in the scene, put back at its start position, so a run with and without the box can be compared. The poses of
/// the active workers go out on /sim/npc_poses (ground truth for the metrics only, never for navigation).
/// "S-13?seed=4&amp;mix=realistic" (ADR-065) draws each worker's class from the seed (reactive, distracted or
/// non-reactive, as the offline harness does); a reactive or distracted worker sees the robot (not through racks) and
/// reacts. Without a mix every worker walks its script, as before.
/// ADR-070: each worker is coloured and marked by class (WorkerLook), and /sim/workers (std_msgs/String JSON, 10 Hz)
/// names every worker in the scene with its class, pose and speed (ground truth for tools only, like /sim/npc_poses).
/// ADR-071: F2 hands the keyboard to a human-driven worker (HumanAvatar), built here at Start outside the scenario
/// container, so no reset destroys it; while driven it is on /sim/npc_poses and /sim/workers with class "human".
/// </summary>
[DisallowMultipleComponent]
public class ScenarioLoader : MonoBehaviour
{
    public string resetTopic = "/sim/reset_scenario";
    public string ackTopic = "/sim/ack";

    [Tooltip("Default start position in Unity coordinates. Converts from ROS (5.01, -0.05, 0).")]
    public Vector3 defaultStartUnityPos = new Vector3(0.20f, 0.08f, 20.04f);
    public Vector3 defaultStartUnityEuler = Vector3.zero;

    [Header("Seeded scenarios (ADR-019)")]
    [Tooltip("File name in Assets/StreamingAssets, written by python3 -m warehouse_eval.scenario_spec --write.")]
    public string specFileName = "scenarios.json";
    [Tooltip("On a seeded reset, switch off the draggable box and the manual 'O' box so the scenario is the only dynamic object.")]
    public bool isolateSeededScenarios = true;
    public string npcPosesTopic = "/sim/npc_poses";
    public float npcPosesRateHz = 20f;
    [Tooltip("The workers of a robot_departs scenario start once the robot is this far (robot metres) from its start pose.")]
    public float departureDistanceM = 0.3f;
    [Tooltip("The robot is teleported on a reset; ignore its position for this long so the old position is not read as a departure.")]
    public float departureArmDelayS = 1.0f;

    [Header("Reactive workers (ADR-065)")]
    [Tooltip("A reacting worker steps aside only where it keeps this clearance (robot metres) to the static map, as the offline harness.")]
    public float workerStepClearanceM = 0.2f;

    [Header("Workers shown by class (ADR-070)")]
    [Tooltip("Colour each spec worker by class and put the class marker (circle, triangle, square) above it.")]
    public bool showWorkerClass = true;
    public string workersTopic = "/sim/workers";
    public float workersRateHz = 10f;

    [Header("Human-driven worker (ADR-071)")]
    [Tooltip("Build the human-driven worker at Start (switched off until F2).")]
    public bool enableHumanAvatar = true;
    [Tooltip("Spawn and R-respawn position, robot metres in the map frame: on the route, 4.7 m ahead of the robot's start, " +
             "at least 1.0 m from any rack on the offline map.")]
    public Vector2 avatarSpawnRos = new Vector2(0.50f, -1.50f);
    [Tooltip("Spawn heading, degrees counter-clockwise from map +x (13: facing the robot along the route).")]
    public float avatarSpawnYawDeg = 13f;
    public float avatarRadiusM = 0.15f;
    [Tooltip("Put a driven avatar back at its spawn pose on every scenario reset (off: it stays where the driver left it).")]
    public bool respawnAvatarOnReset = false;

    [Header("Worker look, walkways and the arm zone (ADR-088)")]
    [Tooltip("Dress every scenario worker and the human-driven worker in the teammate's worker body (no collider: the lidar sees the capsule as before).")]
    public bool humanoidWorkers = true;
    [Tooltip("Operations scene only (the robot carries a ManipulatorCarrier): workers started at Play from this file in StreamingAssets. Empty: none.")]
    public string ambientWorkersFile = "ops_workers.json";
    [Tooltip("Seed of the walkway workers' class draw (ADR-065).")]
    public int ambientSeed = 1;
    [Tooltip("Mix of the walkway workers' class draw: realistic, stress or blind (anything else: scripted, non-reactive).")]
    public string ambientMix = "realistic";
    [Tooltip("Operations scene only: more scenario files in StreamingAssets that a seeded reset may name when its ID is not in specFileName (the 2026-12-15 demo: ops_demo.json).")]
    public string[] opsSpecFiles = { "ops_demo.json" };
    [Tooltip("Operations scene only: radius (robot metres) of the zone round the robot that reacting workers keep out of while the arm works.")]
    public float armZoneRadiusM = 1.0f;

    [Header("Rack boxes (ADR-036)")]
    [Tooltip("Freeze the boxes on the racks where the generator placed them (kinematic), before the first physics step: " +
             "none falls to the floor and no run can push one for the next run. A contact is still a collision.")]
    public bool freezeRackBoxes = true;
    [Tooltip("Where the generated racks live (GameObject.Find path).")]
    public string rackBoxesPath = "GeneratedWarehouse/Shelves";
    [Tooltip("A rack box further than this (Unity units) from its slot was not placed on a rack: it is switched off.")]
    public float straySlotDistance = 1.0f;

    private bool rackBoxesFrozen;
    private ROSConnection ros;
    private DiffDriveController drive;
    private GameObject scenarioObstacleContainer;
    private GameObject manualDynamicObstacle;
    private GameObject prePlacedDraggableObstacle;

    /// <summary>Where the draggable box is created and where "box=on" puts it back: Unity (2.5, 1.5, 10), i.e. ROS (2.5, -0.63).</summary>
    public static readonly Vector3 DraggableStartUnityPos = new Vector3(2.5f, 1.5f, 10.0f);

    private class SpecWorker
    {
        public NpcWorkerSpec Spec;
        public NpcMover Mover;
        public bool Started;
        public double StartAtS = -1.0;   // set when the trigger fires
        public double DelayS;
        public bool StandsUntilTriggered;   // ADR-066 robot_within / robot_passes
        public int Seed;
        public int Index;
        public string Id;   // ADR-070: the name on /sim/workers
    }

    private readonly List<SpecWorker> specWorkers = new List<SpecWorker>();
    private bool seededActive;
    private bool draggableHiddenBySeeded;
    private bool departed;
    private double resetAtS;
    private PublishTimer npcPoseTimer;
    private uint npcPoseSeq;
    private WarehouseMapPublisher staticMap;
    private PublishTimer workersTimer;                                                   // ADR-070
    private readonly Dictionary<string, double[]> lastWorkerSample = new Dictionary<string, double[]>();   // id -> {x, y, t}
    private readonly List<WorkerState> workerStates = new List<WorkerState>();
    private HumanAvatar avatar;                                                          // ADR-071
    private bool ambientActive;                                                          // ADR-088: walkway workers
    private ArmZone armZone;                                                             // ADR-088: operations scene only

    /// <summary>Scenario workers are in the scene: a seeded run, or the operations scene's walkway workers (ADR-088).</summary>
    private bool WorkersRunning { get { return seededActive || ambientActive; } }

    void Start()
    {
        drive = GetComponent<DiffDriveController>();
        ros = ROSConnection.GetOrCreateInstance();
        try { ros.RegisterPublisher<StringMsg>(ackTopic); } catch {}
        try { ros.RegisterPublisher<PoseArrayMsg>(npcPosesTopic); } catch {}
        try { ros.RegisterPublisher<StringMsg>(workersTopic); } catch {}
        npcPoseTimer = new PublishTimer(npcPosesRateHz);
        workersTimer = new PublishTimer(workersRateHz);
        ros.Subscribe<StringMsg>(resetTopic, OnResetScenario);

        // Pre-place a non-static, draggable obstacle in the main warehouse aisle for easy mouse-dragging
        SpawnDraggableAisleObstacle();
        if (enableHumanAvatar) SpawnHumanAvatar();
        SetupOperationsScene();
    }

    /// <summary>
    /// ADR-088: only on a robot that carries a ManipulatorCarrier (the operations scene, ADR-085 decision 2): the zone
    /// round the working arm, and the walkway workers started at Play. The benchmark scene gets neither.
    /// </summary>
    private void SetupOperationsScene()
    {
        if (GetComponent<ManipulatorCarrier>() == null) return;
        armZone = GetComponent<ArmZone>();
        if (armZone == null) armZone = gameObject.AddComponent<ArmZone>();
        armZone.radiusM = armZoneRadiusM;
        if (!string.IsNullOrEmpty(ambientWorkersFile)) StartAmbientWorkers();
    }

    /// <summary>ADR-088: the operations scene's walkway workers, a scenario of their own started at Play (no robot
    /// reset, no ack, the draggable box left as it is). Any later scenario reset replaces them.</summary>
    private void StartAmbientWorkers()
    {
        try
        {
            string path = Path.Combine(Application.streamingAssetsPath, ambientWorkersFile);
            if (!File.Exists(path))
            {
                Debug.LogWarning("ScenarioLoader: no walkway workers: missing " + ambientWorkersFile + " in StreamingAssets.");
                return;
            }
            ScenarioFile file = ScenarioFile.FromJson(File.ReadAllText(path));
            ScenarioEntry entry = file.scenarios[0];
            var paths = new List<NpcPath>();
            foreach (NpcWorkerSpec w in entry.workers) paths.Add(new NpcPath(w));
            string mix = ReactiveWorker.IsMix(ambientMix) ? ambientMix : null;
            string classes = SetupSpecScenario(entry, paths, ambientSeed, mix);
            ambientActive = true;
            Debug.Log($"ScenarioLoader: walkway workers {entry.id} seed {ambientSeed} mix {mix ?? "none (scripted)"} " +
                      $"started (ADR-088; {entry.workers.Count} workers: {classes}); arm zone {armZoneRadiusM:F2} m.");
        }
        catch (Exception ex)
        {
            Debug.LogError($"ScenarioLoader: walkway workers not started: {ex.Message}");
        }
    }

    /// <summary>ADR-088: what a walkway or scenario worker asks in the operations scene.</summary>
    private float ArmZoneRadius()
    {
        return armZone != null ? armZone.ActiveRadiusM : 0f;
    }

    /// <summary>
    /// ADR-071: the human-driven worker and its F2 switch, each a root GameObject (not under scenarioObstacleContainer,
    /// which every reset destroys). The worker stays switched off, and so out of every scan and run, until F2.
    /// </summary>
    private void SpawnHumanAvatar()
    {
        avatar = HumanAvatar.Spawn(avatarSpawnRos, avatarSpawnYawDeg, avatarRadiusM, WorldScale);
        if (humanoidWorkers)   // ADR-088
            WorkerSkin.Attach(avatar.gameObject, WorkerLook.ColorOf(avatar.WorkerClass), WorldScale, avatar.unityHeight);
        var rig = new GameObject("HumanAvatarSwitch");
        rig.AddComponent<AvatarModeSwitch>().avatar = avatar;
        Debug.Log("ScenarioLoader: human-driven worker ready (ADR-071); press F2 in the Game view to drive it.");
    }

    private bool AvatarDriven { get { return avatar != null && avatar.Active; } }

    void FixedUpdate()
    {
        // FixedUpdate runs before each physics step: the boxes are frozen the moment the generator has made them,
        // before gravity moves any of them
        if (freezeRackBoxes && !rackBoxesFrozen) FreezeRackBoxes();
    }

    /// <summary>
    /// ADR-036: the rack boxes are dynamic PhysicalBody objects. One fell off its rack onto the floor next to the
    /// robot's start at every Play (the lidar hits at the start pose of ADR-021), and a pushed box stayed pushed for every
    /// later run. Making them kinematic where they were placed keeps the environment the same for every run.
    /// </summary>
    private void FreezeRackBoxes()
    {
        GameObject shelves = GameObject.Find(rackBoxesPath);
        if (shelves == null || shelves.transform.childCount == 0) return;   // not generated yet: try at the next step
        int frozen = 0;
        var stray = new List<string>();
        foreach (Rigidbody rb in shelves.GetComponentsInChildren<Rigidbody>(true))
        {
            if (rb.isKinematic) continue;
            rb.velocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
            rb.isKinematic = true;
            frozen++;
            // A box placed away from its rack slot (the generator put one pallet in mid-air, 2.5 m from its shelf; it used
            // to fall next to the robot's start) is not part of any rack: switch it off.
            if (rb.transform.localPosition.magnitude > straySlotDistance)
            {
                stray.Add(rb.name + " at " + rb.transform.position.ToString("F2"));
                rb.gameObject.SetActive(false);
            }
        }
        rackBoxesFrozen = true;
        Debug.Log($"ScenarioLoader: froze {frozen} rack boxes where they were placed (ADR-036); " +
                  $"hid {stray.Count} placed away from their slot: {string.Join(", ", stray)}");
    }

    void Update()
    {
        // Support both letter 'O' and number '0', as well as 'B' (Box)
        if (Input.GetKeyDown(KeyCode.O) || Input.GetKeyDown(KeyCode.Alpha0) ||
            Input.GetKeyDown(KeyCode.Keypad0) || Input.GetKeyDown(KeyCode.B))
        {
            ToggleObstacleInFrontOfRobot();
        }

        if (WorkersRunning)
        {
            StartDueWorkers();
        }
        if (WorkersRunning || AvatarDriven)   // ADR-071: a driven avatar is on /sim/npc_poses also outside a seeded run
        {
            PublishNpcPoses();
        }
        PublishWorkers();                   // ADR-070: always, an empty list when no worker is in the scene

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

        // Position: height Y=1.5 with scale Y=3.0 so it reaches from floor (Y=0) up to 3m height!
        // LiDAR at Y=0.49m will NEVER miss it!
        prePlacedDraggableObstacle.transform.position = DraggableStartUnityPos;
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
        if (seededActive && isolateSeededScenarios)
        {
            Debug.Log("[OBSTACLE] Ignored: a seeded scenario is running and isolateSeededScenarios is on.");
            return;
        }

        if (manualDynamicObstacle != null)
        {
            Destroy(manualDynamicObstacle);
            manualDynamicObstacle = null;
            Debug.Log("[OBSTACLE CLEARED] Dynamic obstacle removed from path. Robot path will clear!");
            return;
        }

        Transform body = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
        Vector3 spawnPos = body.position + body.forward * 2.5f;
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
        if (msg.data != null && msg.data.IndexOf('?') >= 0)
        {
            OnSeededReset(msg.data);
            return;
        }

        // The old protocol, unchanged except that it ends seeded mode (the draggable box comes back).
        string scenarioId = msg.data.Trim().ToUpper();
        try
        {
            EndSeededMode();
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

    // ---- Seeded protocol (ADR-019) ----

    private void OnSeededReset(string text)
    {
        try
        {
            string id;
            bool hasSeed;
            int seed;
            bool boxOn;
            string mix;
            string parseError;
            if (!ResetRequest.TryParse(text, out id, out hasSeed, out seed, out boxOn, out mix, out parseError))
            {
                FailSeededReset(parseError);
                return;
            }

            string path = Path.Combine(Application.streamingAssetsPath, specFileName);
            if (!File.Exists(path))
            {
                FailSeededReset("missing " + specFileName + " in StreamingAssets");
                return;
            }

            ScenarioEntry entry = ScenarioFile.FromJson(File.ReadAllText(path)).Find(id);
            if (entry == null && GetComponent<ManipulatorCarrier>() != null) entry = FindOpsScenario(id);   // ops scene only
            if (entry == null)
            {
                FailSeededReset("unknown scenario " + id);
                return;
            }

            // Build the paths first: a bad worker spec must fail before the robot or the scene is touched.
            List<NpcPath> paths = new List<NpcPath>();
            foreach (NpcWorkerSpec w in entry.workers) paths.Add(new NpcPath(w));

            BeginSeededMode(boxOn);
            ResetRobotPose();
            string classes = SetupSpecScenario(entry, paths, seed, mix);
            SendAck("reset_scenario", true, "");
            string boxText = boxOn ? "on" : "off";
            string mixText = mix ?? "none (scripted)";
            Debug.Log($"ScenarioLoader: Reset scenario {entry.id} seed {seed} box {boxText} mix {mixText} successfully " +
                      $"({entry.workers.Count} workers: {classes}).");
        }
        catch (Exception ex)
        {
            FailSeededReset(ex.Message);
            Debug.LogError($"ScenarioLoader seeded reset error: {ex}");
        }
    }

    /// <summary>The operations scene's own scenarios (opsSpecFiles, e.g. the demo worker of ops_demo.json): the first
    /// file in StreamingAssets that holds this ID, or null. The benchmark scene never reads them.</summary>
    private ScenarioEntry FindOpsScenario(string id)
    {
        if (opsSpecFiles == null) return null;
        foreach (string name in opsSpecFiles)
        {
            if (string.IsNullOrEmpty(name)) continue;
            string path = Path.Combine(Application.streamingAssetsPath, name);
            if (!File.Exists(path)) continue;
            ScenarioEntry entry = ScenarioFile.FromJson(File.ReadAllText(path)).Find(id);
            if (entry != null)
            {
                Debug.Log($"ScenarioLoader: scenario {id} from {name} (operations scene).");
                return entry;
            }
        }
        return null;
    }

    private void FailSeededReset(string reason)
    {
        // The ack is a hand-built JSON string, so keep quotes and line breaks out of the reason.
        string clean = (reason ?? "").Replace("\"", "'").Replace("\r", " ").Replace("\n", " ");
        SendAck("reset_scenario", false, clean);
        Debug.LogWarning("ScenarioLoader: seeded reset refused: " + clean);
    }

    private void BeginSeededMode(bool boxOn)
    {
        seededActive = true;
        ambientActive = false;   // ADR-088: the reset replaces the walkway workers
        if (boxOn) PlaceDraggableObstacle();   // also with isolation off: every box=on run starts with the box in the same place
        if (!isolateSeededScenarios) return;

        if (!boxOn && prePlacedDraggableObstacle != null && prePlacedDraggableObstacle.activeSelf)
        {
            prePlacedDraggableObstacle.SetActive(false);
            draggableHiddenBySeeded = true;
        }
        if (manualDynamicObstacle != null)
        {
            Destroy(manualDynamicObstacle);
            manualDynamicObstacle = null;
        }
    }

    /// <summary>"box=on": the draggable box is in the scene, active, at its start position (it may have been dragged or hidden).</summary>
    private void PlaceDraggableObstacle()
    {
        if (prePlacedDraggableObstacle == null) SpawnDraggableAisleObstacle();
        prePlacedDraggableObstacle.SetActive(true);
        prePlacedDraggableObstacle.transform.SetPositionAndRotation(DraggableStartUnityPos, Quaternion.identity);
        draggableHiddenBySeeded = false;
    }

    private void EndSeededMode()
    {
        seededActive = false;
        ambientActive = false;   // ADR-088: the old protocol's reset replaces the walkway workers too
        specWorkers.Clear();
        if (draggableHiddenBySeeded && prePlacedDraggableObstacle != null)
        {
            prePlacedDraggableObstacle.SetActive(true);
        }
        draggableHiddenBySeeded = false;
    }

    /// <summary>Creates the workers of a seeded scenario; returns their classes for the log ("w1 reactive, ...").</summary>
    private string SetupSpecScenario(ScenarioEntry entry, List<NpcPath> paths, int seed, string mix)
    {
        var classes = new List<string>();
        if (scenarioObstacleContainer != null)
        {
            Destroy(scenarioObstacleContainer);
        }
        scenarioObstacleContainer = new GameObject($"ScenarioObstacles_{entry.id}_seed{seed}");

        specWorkers.Clear();
        departed = false;
        resetAtS = Time.timeAsDouble;
        var ids = new HashSet<string>();
        int minColliders = int.MaxValue, maxColliders = 0;
        for (int i = 0; i < entry.workers.Count; i++)
        {
            NpcWorkerSpec spec = entry.workers[i];
            GameObject npc = GameObject.CreatePrimitive(PrimitiveType.Capsule);
            npc.name = $"{entry.id}_{spec.name}";
            SetTagSafely(npc, "NPC");
            npc.isStatic = false;
            npc.transform.SetParent(scenarioObstacleContainer.transform);
            // Same shape as the S-04 worker: 2 x radius wide in robot metres at scale 4, 2 Unity units of capsule height.
            float width = 2f * spec.radius_m * WorldScale;
            npc.transform.localScale = new Vector3(width, 2.0f, width);

            var rb = npc.AddComponent<Rigidbody>();
            rb.isKinematic = true;
            rb.useGravity = false;

            NpcMover mover = npc.AddComponent<NpcMover>();
            mover.InitFromSpec(paths[i], WorldScale, 1f);
            // ADR-065: the same draw as the harness (worker_model.seeded_reaction with the worker's index)
            WorkerReaction reaction = mix != null ? ReactiveWorker.SeededReaction(seed, i, mix) : null;
            if (reaction != null)
                mover.InitReactive(new ReactiveWorker(spec, reaction), RobotRosPosition, WorkerMayStepTo, WorkerSeesRobot);
            classes.Add(spec.name + " " + mover.WorkerClass);
            if (showWorkerClass) WorkerLook.Apply(npc, mover.WorkerClass);   // ADR-070
            if (humanoidWorkers)                                               // ADR-088: the vest in the class colour
                WorkerSkin.Attach(npc, WorkerLook.ColorOf(mover.WorkerClass), WorldScale, 1f);
            if (armZone != null) mover.SetKeepOut(ArmZoneRadius);              // ADR-088: operations scene only
            int colliders = EnabledColliders(npc);
            minColliders = Math.Min(minColliders, colliders);
            maxColliders = Math.Max(maxColliders, colliders);
            var worker = new SpecWorker
            {
                Spec = spec,
                Mover = mover,
                DelayS = NpcPath.StartDelay(spec, seed, i),
                Id = WorkerFeed.UniqueId(spec.name, i, ids)
            };
            if (NpcPath.StandsUntilTriggered(spec))
            {
                // ADR-066: present at its first waypoint from the reset, standing until the robot sets it off
                worker.StandsUntilTriggered = true;
                worker.Seed = seed;
                worker.Index = i;
                worker.Started = true;   // in the scene (and on /sim/npc_poses) from now on
                mover.Holding = true;
            }
            else
            {
                npc.SetActive(false); // absent until its start time
            }
            specWorkers.Add(worker);
        }
        if (entry.workers.Count > 0)   // ADR-088 check: 1 = the capsule only (the body and the marker add none)
            Debug.Log($"ScenarioLoader: enabled colliders per worker {minColliders}-{maxColliders} (ADR-088: 1 expected).");
        return classes.Count > 0 ? string.Join(", ", classes) : "none";
    }

    /// <summary>ADR-088: the enabled colliders on a worker and its children (inactive ones included), the capsule only
    /// when the body and the class marker add none.</summary>
    private static int EnabledColliders(GameObject worker)
    {
        int n = 0;
        foreach (Collider c in worker.GetComponentsInChildren<Collider>(true))
            if (c != null && c.enabled) n++;
        return n;
    }

    // ---- ADR-065: what a reacting worker asks ----

    /// <summary>The robot's position in ROS metres (the body, as the departure check reads it).</summary>
    private Vector2? RobotRosPosition()
    {
        Transform body = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
        if (body == null) return null;
        Pose2D p = RosConversions.ToMapPose(body.position, 0f, WorldScale);
        return new Vector2((float)p.X, (float)p.Y);
    }

    /// <summary>
    /// Where a worker may step aside: the harness's rule (site.free(x, y, 0.2)) on the same static map Unity sends on
    /// /map. Before the map is built nothing is refused.
    /// </summary>
    private bool WorkerMayStepTo(double x, double y)
    {
        if (staticMap == null) staticMap = FindObjectOfType<WarehouseMapPublisher>();
        if (staticMap == null || !staticMap.IsBuilt || staticMap.Data == null) return true;
        return MapGridMath.IsClear(staticMap.Spec, staticMap.Data, x, y, workerStepClearanceM);
    }

    /// <summary>
    /// The worker's line of sight to the robot (ADR-065): the harness's rule on the same static map, so racks and walls
    /// hide the robot exactly as offline. A raycast was used first; it was dropped because a rack is legs and boards,
    /// and a ray at one height can pass between them where the map (and the harness) sees a solid rack. Workers, the
    /// robot and scenario boxes are not on the map and do not hide it. Before the map is built nothing hides the robot.
    /// </summary>
    private bool WorkerSeesRobot(double wx, double wy, double rx, double ry)
    {
        if (staticMap == null) staticMap = FindObjectOfType<WarehouseMapPublisher>();
        if (staticMap == null || !staticMap.IsBuilt || staticMap.Data == null) return true;
        return MapGridMath.LineClear(staticMap.Spec, staticMap.Data, wx, wy, rx, ry);
    }

    private float WorldScale { get { return transform.lossyScale.x; } }

    private void StartDueWorkers()
    {
        double now = Time.timeAsDouble;

        if (!departed && now >= resetAtS + departureArmDelayS)
        {
            Transform body = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
            Pose2D here = RosConversions.ToMapPose(body.position, 0f, WorldScale);
            Pose2D start = RosConversions.ToMapPose(defaultStartUnityPos, 0f, WorldScale);
            if (Math.Sqrt((here.X - start.X) * (here.X - start.X) + (here.Y - start.Y) * (here.Y - start.Y)) > departureDistanceM)
            {
                departed = true;
                foreach (SpecWorker w in specWorkers)
                {
                    if (w.Spec.start_trigger == "robot_departs") w.StartAtS = now + w.DelayS;
                }
            }
        }

        // ADR-066: a standing worker sets off once the robot triggers it (NpcPath.Triggered), not before the arm delay:
        // just after a reset the body may still report its old place
        if (now >= resetAtS + departureArmDelayS)
        {
            Vector2? robot = null;
            foreach (SpecWorker w in specWorkers)
            {
                if (!w.StandsUntilTriggered || w.Mover == null || !w.Mover.Holding) continue;
                if (robot == null) robot = RobotRosPosition();
                if (robot == null) break;
                if (NpcPath.Triggered(w.Spec, w.Seed, w.Index, robot.Value.x, robot.Value.y)) w.Mover.Holding = false;
            }
        }

        foreach (SpecWorker w in specWorkers)
        {
            if (w.Started) continue;
            if (w.Spec.start_trigger == "reset" && w.StartAtS < 0.0) w.StartAtS = resetAtS + w.DelayS;
            if (w.StartAtS >= 0.0 && now >= w.StartAtS && w.Mover != null)
            {
                w.Started = true;
                w.Mover.gameObject.SetActive(true);
            }
        }
    }

    private void PublishNpcPoses()
    {
        double now = Time.timeAsDouble;
        if (!npcPoseTimer.Tick(now)) return;

        List<PoseMsg> poses = new List<PoseMsg>();
        foreach (SpecWorker w in specWorkers)
        {
            if (!w.Started || w.Mover == null) continue;
            Vector2? p = w.Mover.RosPosition;
            if (!p.HasValue) continue;
            poses.Add(new PoseMsg(new PointMsg(p.Value.x, p.Value.y, 0.0), RosConversions.YawToQuaternion(w.Mover.RosYaw)));
        }
        if (AvatarDriven)   // ADR-071: last, so the spec workers keep their order
        {
            Vector2? a = avatar.RosPosition;
            if (a.HasValue)
                poses.Add(new PoseMsg(new PointMsg(a.Value.x, a.Value.y, 0.0), RosConversions.YawToQuaternion(avatar.RosYaw)));
        }

        HeaderMsg header = new HeaderMsg(npcPoseSeq++, RosConversions.ToRosTime(now), "map");
        try { ros.Publish(npcPosesTopic, new PoseArrayMsg(header, poses.ToArray())); }
        catch (Exception ex) { Debug.LogWarning($"npc_poses publish error: {ex.Message}"); }
    }

    /// <summary>
    /// ADR-070: /sim/workers, every worker in the scene by id with class, pose (map frame, robot metres, ROS yaw) and
    /// speed. A spec worker's speed is its displacement since the last message; the avatar's is its own walking speed.
    /// Ground truth for tools (ab_run, the avatar probe, a dashboard bridge), never for the robot (ADR-019 rule test).
    /// </summary>
    private void PublishWorkers()
    {
        double now = Time.timeAsDouble;
        if (workersTimer == null || !workersTimer.Tick(now)) return;

        workerStates.Clear();
        if (WorkersRunning)
        {
            foreach (SpecWorker w in specWorkers)
            {
                if (!w.Started || w.Mover == null || !w.Mover.gameObject.activeInHierarchy) continue;
                Vector2? p = w.Mover.RosPosition;
                if (!p.HasValue) continue;
                double v = 0.0;
                double[] last;
                if (lastWorkerSample.TryGetValue(w.Id, out last))
                    v = WorkerFeed.Speed(last[0], last[1], p.Value.x, p.Value.y, now - last[2]);
                lastWorkerSample[w.Id] = new double[] { p.Value.x, p.Value.y, now };
                workerStates.Add(new WorkerState(w.Id, w.Mover.WorkerClass, p.Value.x, p.Value.y, w.Mover.RosYaw, v));
            }
        }
        if (AvatarDriven)
        {
            Vector2? a = avatar.RosPosition;
            if (a.HasValue)
                workerStates.Add(new WorkerState("human", avatar.WorkerClass, a.Value.x, a.Value.y, avatar.RosYaw, avatar.SpeedMps));
        }

        try { ros.Publish(workersTopic, new StringMsg(WorkerFeed.ToJson(now, workerStates))); }
        catch (Exception ex) { Debug.LogWarning($"workers publish error: {ex.Message}"); }
    }

    private void ResetRobotPose()
    {
        lastWorkerSample.Clear();   // ADR-070: no speed across a reset (the workers are new)
        if (respawnAvatarOnReset && AvatarDriven) avatar.Respawn();   // ADR-071: otherwise the driver keeps their place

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
    }

    private GameObject CreateCrossingNpc(Vector3 waypointA, Vector3 waypointB, float speed, string name)
    {
        GameObject npc = GameObject.CreatePrimitive(PrimitiveType.Capsule);
        npc.name = name;
        SetTagSafely(npc, "NPC");
        npc.isStatic = false;
        npc.transform.SetParent(scenarioObstacleContainer.transform);
        npc.transform.localScale = new Vector3(1.2f, 2.0f, 1.2f);

        var rb = npc.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;

        var mover = npc.AddComponent<NpcMover>();
        mover.waypointA = waypointA;
        mover.waypointB = waypointB;
        mover.speedRobotMps = speed;
        mover.worldScale = 4.0f;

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
            ros.Publish(ackTopic, new StringMsg(json));
        }
        catch (Exception ex)
        {
            Debug.LogWarning($"SendAck error: {ex.Message}");
        }
    }
}
