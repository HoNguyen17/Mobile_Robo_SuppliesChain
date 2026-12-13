using System;
using System.Collections;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using Warehouse.Layout;

/// <summary>
/// The operations scene's cargo handler: the teammate's ItemCarrier (branch Hieunewwarehouse), renamed and ported by
/// ADR-085. It is on the robot only in Scenes/WarehouseOps.unity, where "Robotics > Warehouse > Create Operations
/// Scene" bakes the cantilever racks in and adds it. The benchmark scene keeps the plain ItemCarrier (which
/// RobotPosePublisher adds at Play only when no ManipulatorCarrier is present), so its racks, boxes and /map never
/// change. Both answer /sim/attach_item and /sim/release_item; never both on one robot.
/// 1. Optionally upgrades legacy racks in Awake() (off by default: the operations scene has them baked).
/// 2. Populates StandardCargoBox items flush on monolithic decks via WarehouseSlotRegistry.
/// 3. Handles /sim/attach_item (1..144) & /sim/attach_slot ("R03-L1-P1") using Kanayama SE(2) docking along OpenFaceNormal.
/// 4. Handles /sim/release_item with 4-Corner BoxCast sub-cm placement & real PhysX settling.
/// </summary>
[DisallowMultipleComponent]
public class ManipulatorCarrier : MonoBehaviour
{
    public string attachTopic = "/sim/attach_item";
    public string attachSlotTopic = "/sim/attach_slot";
    public string releaseTopic = "/sim/release_item";
    public string armCmdTopic = "/sim/arm_cmd";
    public string ackTopic = "/sim/ack";
    public string armStateTopic = "/sim/arm_state";
    public string manipulatorTelemetryTopic = "/sim/manipulator_telemetry";

    [Header("Cantilever Rack & 144-Slot Inventory")]
    [Tooltip("Rebuild the racks at Play. Off: the operations scene has them baked, and the benchmark world must never change.")]
    public bool upgradeSceneRacksOnAwake = false;
    public bool populateAll144Slots = false;

    [Tooltip("Target parent transform on the robot. Defaults to drive.BaseBody (base_link).")]
    public Transform attachParent;

    [Tooltip("Local offset when carried on the robot body.")]
    public Vector3 localAttachOffset = new Vector3(0f, 0.22f, -0.05f);

    [Tooltip("Target shelf item location in Unity coordinates (ROS R03-L1-P1).")]
    public Vector3 shelfItemPosition = new Vector3(12.50f, 2.2105f, -15.00f);

    [Tooltip("Drop-off station location in Unity coordinates (ROS HomePoint x=6.32, y=5.87).")]
    public Vector3 dropoffStationPosition = new Vector3(-23.48f, 0.40f, 25.28f);

    [Header("Outbound clearing")]
    [Tooltip("Take a delivered box off the drop-off once the robot has backed away, as an outbound conveyor or a worker " +
             "would. Off: delivered boxes stay, and the next one cannot be placed (the drop point is also the robot's " +
             "next drop-off goal, so its lidar sees the box there).")]
    public bool clearDeliveredBoxes = true;
    [Tooltip("Robot metres between the robot base and the drop point before a delivered box is cleared.")]
    public float dropoffClearDistanceM = 1.0f;
    [Tooltip("Seconds after which a delivered box is cleared even if the robot has not moved away.")]
    public float dropoffClearTimeoutS = 60f;

    private ROSConnection ros;
    private DiffDriveController drive;
    private MobileManipulator manipulator;
    private GameObject currentCarriedItem;
    private GameObject designatedCargoBox;
    private bool isManipulating = false;
    private bool racksUpgraded = false;
    private bool showDiagnosticHud = true;
    private string hudLastResult = "Ready (press G near a shelf to pick, G again to drop)";
    private Texture2D hudBgTex;
    private GUIStyle hudBoxStyle;
    private GUIStyle hudLabelStyle;

    public bool IsManipulating => isManipulating;

    public Transform GetAttachTransform()
    {
        if (attachParent != null) return attachParent;
        if (drive == null) drive = GetComponent<DiffDriveController>();
        if (drive != null && drive.BaseBody != null) return drive.BaseBody;

        Transform baseLink = transform.Find("base_footprint/base_link") ?? transform.Find("base_link");
        if (baseLink != null) return baseLink;

        return transform;
    }

    void Awake()
    {
        if (upgradeSceneRacksOnAwake && !racksUpgraded)
        {
            int upgraded = RobotReadyRackBuilder.UpgradeAllWarehouseRacksInScene();
            racksUpgraded = true;
            Debug.Log($"[ManipulatorCarrier] Upgraded {upgraded} racks to zero-yaw Open-Front Cantilever Racks & purged legacy offset boxes.");
        }
    }

    void Start()
    {
        drive = GetComponent<DiffDriveController>();
        attachParent = GetAttachTransform();
        manipulator = GetComponent<MobileManipulator>() ?? gameObject.AddComponent<MobileManipulator>();

        ros = ROSConnection.GetOrCreateInstance();
        try { ros.RegisterPublisher<StringMsg>(ackTopic); } catch {}
        try { ros.RegisterPublisher<StringMsg>(armStateTopic); } catch {}
        try { ros.RegisterPublisher<StringMsg>(manipulatorTelemetryTopic); } catch {}
        ros.Subscribe<Int32Msg>(attachTopic, OnAttachItem);
        ros.Subscribe<StringMsg>(attachSlotTopic, OnAttachSlot);
        ros.Subscribe<EmptyMsg>(releaseTopic, OnReleaseItem);
        ros.Subscribe<StringMsg>(armCmdTopic, OnArmCmd);

        InitializeShelfCargo();
        PublishArmState("Stowed");
    }

    void Update()
    {
        // F4 and G only: W/A/S/D/Q/E/H/T/O/B are taken by the camera, the human-driven worker (ADR-071), the Unity
        // navigator and the scenario loader.
        if (Input.GetKeyDown(KeyCode.F4))
        {
            showDiagnosticHud = !showDiagnosticHud;
        }

        if (Input.GetKeyDown(KeyCode.G))
        {
            if (currentCarriedItem == null)
            {
                int targetBoxId = FindNearestAvailableBoxId(maxDistUnity: 16.0f);
                hudLastResult = $"Picking Box_{targetBoxId:D3}...";
                OnAttachItem(new Int32Msg(targetBoxId));
            }
            else
            {
                hudLastResult = $"Dropping {currentCarriedItem.name}...";
                OnReleaseItem(new EmptyMsg());
            }
        }
    }

    private int FindNearestAvailableBoxId(float maxDistUnity)
    {
        Transform body = GetAttachTransform();
        Vector3 robotPos = body != null ? body.position : transform.position;
        int bestId = 3;
        float bestDistSqr = maxDistUnity * maxDistUnity;
        foreach (SlotSpec slot in WarehouseSlotRegistry.AllSlots)
        {
            GameObject candidate = GameObject.Find($"WarehouseCargoBox_{slot.BoxId:D3}");
            if (candidate == null) continue;
            if (body != null && candidate.transform.IsChildOf(body)) continue;
            float d2 = (candidate.transform.position - robotPos).sqrMagnitude;
            if (d2 < bestDistSqr)
            {
                bestDistSqr = d2;
                bestId = slot.BoxId;
            }
        }
        return bestId;
    }

    void OnGUI()
    {
        if (!showDiagnosticHud) return;
        if (hudBgTex == null)
        {
            hudBgTex = new Texture2D(1, 1);
            hudBgTex.SetPixel(0, 0, new Color(0.05f, 0.08f, 0.14f, 0.90f));
            hudBgTex.Apply();
        }
        if (hudBoxStyle == null)
        {
            hudBoxStyle = new GUIStyle(GUI.skin.box);
            hudBoxStyle.normal.background = hudBgTex;
        }
        if (hudLabelStyle == null)
        {
            hudLabelStyle = new GUIStyle(GUI.skin.label);
            hudLabelStyle.normal.textColor = new Color(0.94f, 0.97f, 1.0f);
            hudLabelStyle.fontSize = 13;
        }

        float actualV = drive != null ? drive.ActualLinearSpeedMps : 0f;
        float cmdV = drive != null ? drive.CommandedLinear : 0f;
        float maxV = drive != null ? drive.maxLinearSpeed : 0f;
        string armState = manipulator != null ? manipulator.currentState.ToString() : "N/A";
        string carried = currentCarriedItem != null ? currentCarriedItem.name : "None";

        GUI.Box(new Rect(12f, 12f, 455f, 166f), GUIContent.none, hudBoxStyle);
        GUI.Label(new Rect(22f, 18f, 435f, 22f),
            $"AMR Speed: {actualV:F2} m/s (cmd {cmdV:F2} / max {maxV:F2})", hudLabelStyle);
        GUI.Label(new Rect(22f, 40f, 435f, 22f),
            $"Arm: {armState} | Cargo: {carried}", hudLabelStyle);
        if (manipulator != null)
        {
            GUI.Label(new Rect(22f, 62f, 435f, 22f),
                $"IK: {manipulator.lastIkResidualMm:F2}mm | DualPad: {manipulator.lastDualPadContact} | ZMP: {manipulator.lastZmpMarginPct:F0}% | Drop: {manipulator.lastPlacementErrorCm:F2}cm", hudLabelStyle);
        }
        GUI.Label(new Rect(22f, 84f, 435f, 22f), $"Status: {hudLastResult}", hudLabelStyle);
        GUI.Label(new Rect(22f, 106f, 435f, 22f), "[G] Pick nearest / Drop  |  [F4] Hide HUD", hudLabelStyle);

        if (GUI.Button(new Rect(22f, 134f, 200f, 28f), "Pick nearest [G]"))
        {
            if (currentCarriedItem == null)
            {
                int targetBoxId = FindNearestAvailableBoxId(maxDistUnity: 16.0f);
                hudLastResult = $"Picking Box_{targetBoxId:D3}...";
                OnAttachItem(new Int32Msg(targetBoxId));
            }
        }
        if (GUI.Button(new Rect(234f, 134f, 200f, 28f), "Drop [G]"))
        {
            if (currentCarriedItem != null)
            {
                hudLastResult = $"Dropping {currentCarriedItem.name}...";
                OnReleaseItem(new EmptyMsg());
            }
        }
    }

    void OnDestroy()
    {
        if (hudBgTex != null) Destroy(hudBgTex);
        if (ros != null)
        {
            ros.Unsubscribe(attachTopic);
            ros.Unsubscribe(attachSlotTopic);
            ros.Unsubscribe(releaseTopic);
            ros.Unsubscribe(armCmdTopic);
        }
    }

    public static float GetBoxRealMassKg(int boxId)
    {
        if (WarehouseSlotRegistry.TryGetByBoxId(boxId, out SlotSpec slot))
        {
            return slot.RealMassKg;
        }
        return PhysicsStandard.BoxRealMassKg(BoxCategory.Standard);
    }

    private void InitializeShelfCargo()
    {
        int spawned = 0;
        foreach (SlotSpec slot in WarehouseSlotRegistry.AllSlots)
        {
            if (!populateAll144Slots && !slot.PopulatedByDefault) continue;
            GameObject box = WarehouseSlotRegistry.SpawnStandardCargoBox(slot);
            if (slot.BoxId == 3)
            {
                designatedCargoBox = box;
            }
            spawned++;
        }
        Physics.SyncTransforms();
        Debug.Log($"[ManipulatorCarrier] Initialized {spawned} StandardCargoBox items flush on zero-slope cantilever decks (144 slots registered).");
    }

    private GameObject SpawnSingleCargoBox(int id)
    {
        string boxName = $"WarehouseCargoBox_{id:D3}";
        GameObject box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = boxName;
        box.isStatic = false;
        box.transform.localScale = new Vector3(1.2f, 0.9f, 1.2f);

        Transform movingBody = GetAttachTransform();
        if (movingBody != null)
        {
            box.transform.position = movingBody.position + movingBody.forward * 1.0f + Vector3.up * 0.8f;
        }
        else
        {
            box.transform.position = shelfItemPosition;
        }

        Renderer rend = box.GetComponent<Renderer>();
        if (rend != null)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            if (shader != null)
            {
                Material mat = new Material(shader);
                mat.color = new Color(1.0f, 0.55f, 0.05f);
                rend.material = mat;
            }
        }
        return box;
    }

    private void OnAttachSlot(StringMsg msg)
    {
        string raw = msg?.data ?? "";
        if (WarehouseSlotRegistry.TryGetBySlotId(raw, out SlotSpec slot))
        {
            OnAttachItem(new Int32Msg(slot.BoxId));
        }
        else
        {
            SendAck("attach_slot", false, $"Unknown slot_id '{raw}'");
        }
    }

    private void OnAttachItem(Int32Msg msg)
    {
        try
        {
            if (isManipulating)
            {
                Debug.LogWarning("[ManipulatorCarrier] Manipulator is already busy with another action. Ignoring duplicate attach request.");
                return;
            }

            int boxId = (msg.data > 0 && msg.data <= 144) ? msg.data : 3;
            Debug.Log($"[ManipulatorCarrier] Pick request received for Box_{boxId:D3} (raw msg={msg.data}).");
            string boxName = $"WarehouseCargoBox_{boxId:D3}";
            if (currentCarriedItem != null)
            {
                // A repeated request for the box already held is acknowledged again; a request for another box is
                // refused, so the mission never drives off believing it holds a box it does not.
                bool same = currentCarriedItem.name == boxName;
                Debug.LogWarning($"[ManipulatorCarrier] Already carrying [{currentCarriedItem.name}]; request for {boxName} " +
                                 (same ? "acknowledged again." : "refused."));
                SendAckWithItem("attach_item", same, same ? "" : $"Already carrying {currentCarriedItem.name}",
                                boxId, currentCarriedItem.name);
                return;
            }

            GameObject targetBox = GameObject.Find(boxName);

            if (targetBox == null && WarehouseSlotRegistry.TryGetByBoxId(boxId, out SlotSpec slot))
            {
                targetBox = WarehouseSlotRegistry.SpawnStandardCargoBox(slot);
            }
            if (targetBox == null)
            {
                targetBox = SpawnSingleCargoBox(boxId);
            }

            if (targetBox != null)
            {
                StartCoroutine(PickUpItemRoutine(targetBox, boxId));
            }
            else
            {
                SendAck("attach_item", false, $"{boxName} not found");
            }
        }
        catch (Exception ex)
        {
            SendAck("attach_item", false, ex.Message);
        }
    }

    private void OnReleaseItem(EmptyMsg msg)
    {
        try
        {
            if (isManipulating)
            {
                Debug.LogWarning("[ManipulatorCarrier] Manipulator is already busy with another action. Ignoring duplicate release request.");
                return;
            }

            Transform movingBody = GetAttachTransform();
            if (currentCarriedItem != null)
            {
                StartCoroutine(DropOffItemRoutine(currentCarriedItem));
            }
            else if (designatedCargoBox != null && designatedCargoBox.transform.IsChildOf(movingBody))
            {
                StartCoroutine(DropOffItemRoutine(designatedCargoBox));
            }
            else
            {
                // Nothing was delivered, so this is not a success.
                SendAck("release_item", false, "No item was carried");
            }
        }
        catch (Exception ex)
        {
            SendAck("release_item", false, ex.Message);
        }
    }

    private void OnArmCmd(StringMsg msg)
    {
        string cmd = (msg.data ?? "").Trim().ToUpper();
        Debug.Log($"[ManipulatorCarrier] Received arm command: {cmd}");
        if (cmd == "PICK")
        {
            if (currentCarriedItem == null)
            {
                OnAttachItem(new Int32Msg(3));
            }
        }
        else if (cmd == "DROP")
        {
            OnReleaseItem(new EmptyMsg());
        }
        else if (cmd == "STOW")
        {
            if (manipulator != null) manipulator.StowArmImmediate();
            PublishArmState("Stowed");
            SendAck("arm_cmd", true, "Arm stowed");
        }
        else if (cmd == "REACH")
        {
            if (manipulator != null)
            {
                PublishArmState("Reaching");
                StartCoroutine(manipulator.ReachArmRoutine(() => {
                    SendAck("arm_cmd", true, "Arm reached forward");
                }));
            }
        }
    }

    private bool HasSupportingSurfaceBelow(GameObject obj)
    {
        if (obj == null) return false;
        Collider col = obj.GetComponent<Collider>();
        float halfH = col != null ? col.bounds.extents.y : 0.45f;
        Vector3 origin = obj.transform.position;
        RaycastHit[] hits = Physics.RaycastAll(origin, Vector3.down, halfH + 0.35f * PhysicsStandard.WorldScale);
        foreach (RaycastHit h in hits)
        {
            if (h.collider != null && h.collider.gameObject != obj && !h.collider.isTrigger)
                return true;
        }
        return false;
    }

    private IEnumerator WaitUntilRobotBaseStopped(Transform movingBody, float maxWaitSec = 1.2f)
    {
        if (movingBody == null) yield break;
        Vector3 prevPos = movingBody.position;
        float scale = Mathf.Max(0.01f, movingBody.lossyScale.x);
        float elapsed = 0f;
        const float minWaitSec = 0.08f;
        while (elapsed < maxWaitSec)
        {
            yield return new WaitForFixedUpdate();
            float dt = Time.fixedDeltaTime;
            elapsed += dt;
            float speedMps = dt > 1e-5f ? (Vector3.Distance(movingBody.position, prevPos) / scale) / dt : 0f;
            prevPos = movingBody.position;
            if (elapsed >= minWaitSec && speedMps < 0.005f && (drive == null || drive.IsHolding))
            {
                yield break;
            }
        }
    }

    private IEnumerator DriveTurnToHeadingRoutine(Transform movingBody, Vector3 targetFwd, float timeoutSec = 4.0f)
    {
        if (drive == null || movingBody == null) yield break;
        targetFwd.y = 0f;
        if (targetFwd.sqrMagnitude < 1e-6f) yield break;
        targetFwd.Normalize();

        float elapsed = 0f;
        while (elapsed < timeoutSec)
        {
            Vector3 curFwd = movingBody.forward;
            curFwd.y = 0f;
            if (curFwd.sqrMagnitude < 1e-6f) break;
            curFwd.Normalize();

            // Unity left-handed: SignedAngle > 0 when target is clockwise/right; DiffDrive w > 0 is CCW/left.
            float angleErrDeg = -Vector3.SignedAngle(curFwd, targetFwd, Vector3.up);
            if (Mathf.Abs(angleErrDeg) <= 1.2f) break;

            float w = Mathf.Clamp((angleErrDeg * Mathf.Deg2Rad) * 2.8f, -drive.maxAngularSpeed, drive.maxAngularSpeed);
            if (Mathf.Abs(w) < 0.14f) w = Mathf.Sign(w) * 0.14f;
            drive.SetCommand(0f, w);

            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
        }
        drive.Stop();
        yield return new WaitForFixedUpdate();
    }

    /// <summary>
    /// Kanayama / Lyapunov SE(2) nonlinear feedback precision docking controller.
    /// Aligns robot perpendicular to the target faceDir at goalWorldPos within sub-cm tolerance.
    /// </summary>
    private IEnumerator DriveDockRoutine(Transform movingBody, Vector3 goalWorldPos, Vector3 faceDir, float timeoutSec = 12.0f)
    {
        if (drive == null || movingBody == null) yield break;
        float scale = Mathf.Max(0.01f, movingBody.lossyScale.x);
        faceDir.y = 0f;
        if (faceDir.sqrMagnitude < 1e-6f) faceDir = movingBody.forward;
        faceDir.Normalize();

        Vector3 toGoal = goalWorldPos - movingBody.position;
        toGoal.y = 0f;
        float distM = toGoal.magnitude / scale;

        if (distM > 0.03f)
        {
            bool driveReverse = Vector3.Dot(toGoal.normalized, faceDir) < -0.35f;
            Vector3 travelDir = driveReverse ? -toGoal.normalized : toGoal.normalized;
            yield return DriveTurnToHeadingRoutine(movingBody, travelDir, 4.0f);

            const float kx = 1.65f;
            const float ky = 3.80f;
            const float kt = 2.40f;
            float elapsed = 0f;

            while (elapsed < timeoutSec)
            {
                toGoal = goalWorldPos - movingBody.position;
                toGoal.y = 0f;
                distM = toGoal.magnitude / scale;
                if (distM <= 0.020f) break;

                Vector3 curFwd = movingBody.forward;
                curFwd.y = 0f;
                curFwd.Normalize();
                Vector3 curLeft = -Vector3.Cross(Vector3.up, curFwd); // ROS +Y left in Unity left-handed coords

                // Longitudinal (along curFwd) and Lateral (ROS Left) tracking errors in robot metres
                float eLon = Vector3.Dot(toGoal, curFwd) / scale;
                float eLat = Vector3.Dot(toGoal, curLeft) / scale;

                Vector3 segDir = driveReverse ? -toGoal.normalized : toGoal.normalized;
                float eYaw = -Vector3.SignedAngle(curFwd, segDir, Vector3.up) * Mathf.Deg2Rad;

                // Stop forward travel if heading error exceeds 45 deg and turn first
                if (Mathf.Abs(eYaw) > 0.78f)
                {
                    drive.SetCommand(0f, Mathf.Clamp(eYaw * 2.5f, -drive.maxAngularSpeed, drive.maxAngularSpeed));
                }
                else
                {
                    float dockCruise = Mathf.Clamp(drive.maxLinearSpeed * 0.70f, 0.18f, 0.48f);
                    float vRef = Mathf.Clamp(distM * 1.4f, 0.05f, dockCruise);
                    if (driveReverse) vRef = -vRef;
                    float vCmd = vRef * Mathf.Cos(eYaw) + kx * eLon;
                    float wCmd = vRef * (ky * (driveReverse ? -eLat : eLat)) + kt * Mathf.Sin(eYaw);
                    drive.SetCommand(
                        Mathf.Clamp(vCmd, -drive.maxLinearSpeed * 0.75f, drive.maxLinearSpeed * 0.75f),
                        Mathf.Clamp(wCmd, -drive.maxAngularSpeed * 0.85f, drive.maxAngularSpeed * 0.85f)
                    );
                }

                yield return new WaitForFixedUpdate();
                elapsed += Time.fixedDeltaTime;
            }
            drive.Stop();
        }

        // Final heading alignment perpendicular to open rack face & confirm wheels locked at 0 m/s
        yield return DriveTurnToHeadingRoutine(movingBody, faceDir, 4.0f);
        yield return WaitUntilRobotBaseStopped(movingBody, 1.2f);

        // Micro-realignment pass along faceDir (up to 0.28 m if ROS final_tol stopped slightly short)
        Vector3 finalErr = goalWorldPos - movingBody.position;
        finalErr.y = 0f;
        float finalLonM = Vector3.Dot(finalErr, faceDir) / scale;
        if (Mathf.Abs(finalLonM) > 0.012f && Mathf.Abs(finalLonM) < 0.28f)
        {
            float creepElapsed = 0f;
            while (creepElapsed < 2.2f)
            {
                finalErr = goalWorldPos - movingBody.position;
                finalErr.y = 0f;
                finalLonM = Vector3.Dot(finalErr, faceDir) / scale;
                if (Mathf.Abs(finalLonM) <= 0.012f) break;
                drive.SetCommand(Mathf.Clamp(finalLonM * 1.6f, -0.18f, 0.18f), 0f);
                yield return new WaitForFixedUpdate();
                creepElapsed += Time.fixedDeltaTime;
            }
            drive.Stop();
            yield return WaitUntilRobotBaseStopped(movingBody, 0.8f);
        }
    }

    private Vector3 ResolvePalletDropTarget(Transform movingBody)
    {
        GameObject palletObj = GameObject.Find("DropoffPallet") ?? GameObject.Find("DropoffStation");
        if (palletObj != null)
        {
            return palletObj.transform.position;
        }
        if (movingBody != null && Vector3.Distance(movingBody.position, dropoffStationPosition) <= 8.0f)
        {
            return dropoffStationPosition;
        }
        if (movingBody != null)
        {
            Vector3 ahead = movingBody.position + movingBody.forward * (0.50f * PhysicsStandard.WorldScale);
            ahead.y = 0.05f;
            return ahead;
        }
        return dropoffStationPosition;
    }

    private IEnumerator PickUpItemRoutine(GameObject item, int boxId = 3)
    {
        isManipulating = true;
        PublishArmState("Lifting");
        currentCarriedItem = item;
        Transform movingBody = GetAttachTransform();
        Vector3 startAislePos = (movingBody != null) ? movingBody.position : transform.position;

        // Resolve exact canonical open-face normal (Unity +-Z) instead of hardcoded +-X
        Vector3 openFaceNormal = Vector3.forward;
        if (WarehouseSlotRegistry.TryGetByBoxId(boxId, out SlotSpec slot))
        {
            openFaceNormal = slot.OpenFaceNormalUnity;
        }
        else if (item != null)
        {
            RackSpec nearest = RobotReadyRackBuilder.FindNearestCanonicalRack(item.transform.position);
            openFaceNormal = nearest.OpenFaceNormalUnity;
        }
        Vector3 approachDir = -openFaceNormal.normalized;

        if (movingBody != null && item != null)
        {
            float targetGraspDist = RobotReadyRackBuilder.GraspStandoffM * PhysicsStandard.WorldScale; // 0.54m robot -> 2.16u Unity
            Vector3 inchGoalPos = item.transform.position + openFaceNormal.normalized * targetGraspDist;
            inchGoalPos.y = movingBody.position.y;

            // Physically drive using Kanayama SE(2) DiffDriveController velocity commands (ZERO TeleportRoot!)
            yield return DriveDockRoutine(movingBody, inchGoalPos, approachDir, 8.0f);
        }

        if (item != null)
        {
            Collider itemCol = item.GetComponent<Collider>();
            if (itemCol != null) itemCol.enabled = true;

            Rigidbody itemRb = item.GetComponent<Rigidbody>();
            if (itemRb == null) itemRb = item.AddComponent<Rigidbody>();
            itemRb.isKinematic = false;
            itemRb.useGravity = true;
        }

        // Delegate to MobileManipulator for 5-DOF IK, 3D SDF corridor, dual-pad contact & PhysX grasp
        bool pickOk = true;
        if (manipulator != null)
        {
            bool finished = false;
            pickOk = false;
            PublishArmState("Reaching");
            float layerH = item != null ? item.transform.position.y / PhysicsStandard.WorldScale : 0.5526f;
            StartCoroutine(manipulator.PickFromShelfRoutine(item, openFaceNormal, layerH, ok => { pickOk = ok; finished = true; }));
            while (!finished) yield return null;
            PublishManipulatorTelemetry("PICK");
        }

        // Reverse cleanly under wheel drive back to aisle standoff (zero teleportation)
        if (movingBody != null && drive != null && (movingBody.position - startAislePos).sqrMagnitude > 0.04f)
        {
            yield return DriveDockRoutine(movingBody, startAislePos, approachDir, 6.0f);
        }

        PublishArmState("Stowed");
        isManipulating = false;
        if (!pickOk)
        {
            currentCarriedItem = null;
            hudLastResult = $"PICK FAILED ({item?.name})";
            Debug.LogWarning($"[PHYSICAL PICK UP ABORTED] Manipulator aborted grasp of {item?.name} (out of reach or blocked).");
            SendAckWithItem("attach_item", false, "Manipulator grasp aborted (out of reach or blocked)", boxId, item != null ? item.name : "");
            yield break;
        }
        hudLastResult = manipulator != null
            ? $"PICK OK {item?.name} (IK={manipulator.lastIkResidualMm:F2}mm, Pad={manipulator.lastDualPadContact}, SDF={manipulator.lastMinSdfClearanceCm:F1}cm)"
            : $"PICK OK {item?.name}";
        Debug.Log($"[PHYSICAL PICK UP SUCCESS] Mobile Manipulator grasped and securely stowed {item?.name} onto robot cargo bed.");
        SendAckWithItem("attach_item", true, "", boxId, item != null ? item.name : "");
    }

    private IEnumerator DropOffItemRoutine(GameObject item)
    {
        isManipulating = true;
        PublishArmState("Placing");
        Transform movingBody = GetAttachTransform();
        Vector3 palletCenter = ResolvePalletDropTarget(movingBody);

        // If near the destination pallet station, physically drive to 0.50m standoff facing pallet center
        if (movingBody != null && drive != null)
        {
            Vector3 toPallet = palletCenter - movingBody.position;
            toPallet.y = 0f;
            float distUnity = toPallet.magnitude;
            if (distUnity < 8.0f)
            {
                Vector3 faceDir = distUnity > 0.15f ? toPallet.normalized : movingBody.forward;
                faceDir.y = 0f;
                if (faceDir.sqrMagnitude < 1e-6f) faceDir = Vector3.forward;
                faceDir.Normalize();
                Vector3 dockPos = palletCenter - faceDir * (0.50f * PhysicsStandard.WorldScale);
                dockPos.y = movingBody.position.y;
                yield return DriveDockRoutine(movingBody, dockPos, faceDir, 8.0f);
            }
        }

        bool dropOk = true;
        if (manipulator != null)
        {
            bool finished = false;
            dropOk = false;
            StartCoroutine(manipulator.DropOntoPalletRoutine(item, palletCenter, ok => { dropOk = ok; finished = true; }));
            while (!finished) yield return null;
            PublishManipulatorTelemetry("DROP");
        }
        else if (item != null)
        {
            var rb = item.GetComponent<Rigidbody>() ?? item.AddComponent<Rigidbody>();
            var pb = item.GetComponent<PhysicalBody>();
            float realKg = (pb != null) ? pb.realMassKg : 15f;
            rb.isKinematic = false;
            rb.useGravity = true;
            rb.mass = PhysicsStandard.UnityMassKg(realKg, item.transform.lossyScale);
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        }

        PublishArmState("Stowed");
        isManipulating = false;
        if (!dropOk)
        {
            hudLastResult = "DROP FAILED (out of reach or sloped)";
            Debug.LogWarning("[DROP OFF ABORTED] Pallet out of 4-DOF arm reach; cargo remains secured on robot tray.");
            SendAck("release_item", false, "Pallet out of 4-DOF arm reach");
            yield break;
        }

        currentCarriedItem = null;
        hudLastResult = manipulator != null
            ? $"DROP OK err={manipulator.lastPlacementErrorCm:F2}cm tilt={manipulator.lastSettledTiltDeg:F2}deg"
            : "DROP OK";
        string dropSummary = manipulator != null
            ? string.Format(System.Globalization.CultureInfo.InvariantCulture, "err={0:F2}cm,ik={1:F2}mm,sf={2:F2},drift={3:F2}mm",
                manipulator.lastPlacementErrorCm, manipulator.lastIkResidualMm, manipulator.lastGripSafetyFactor, manipulator.lastMaxGraspDriftMm)
            : "";
        Debug.Log($"[DROP OFF SUCCESS] Mobile Manipulator physically delivered cargo item onto pallet ({palletCenter.x:F2}, {palletCenter.z:F2}). {dropSummary}");
        SendAck("release_item", true, dropSummary);
        if (clearDeliveredBoxes && item != null)
        {
            StartCoroutine(ClearDeliveredBoxRoutine(item, palletCenter));
        }
    }

    // The drop point is both where the arm places a box and the robot's next drop-off goal, so a delivered box left
    // there blocks the next delivery (operations session 2026-12-07). Once the robot has backed away, the box goes, as if
    // an outbound conveyor took it. A later request for the same box id respawns it in its slot (OnAttachItem).
    private IEnumerator ClearDeliveredBoxRoutine(GameObject box, Vector3 dropPoint)
    {
        float waited = 0f;
        float clearU = dropoffClearDistanceM * PhysicsStandard.WorldScale;
        while (waited < dropoffClearTimeoutS)
        {
            Transform body = GetAttachTransform();
            if (body == null) break;
            Vector3 d = body.position - dropPoint;
            d.y = 0f;
            if (d.magnitude >= clearU) break;
            yield return new WaitForSeconds(0.5f);
            waited += 0.5f;
        }
        if (box == null || box == currentCarriedItem) yield break;
        Debug.Log($"[DROP-OFF CLEARED] {box.name} taken off the drop-off after {waited:F1} s.");
        Destroy(box);
    }

    private void PublishManipulatorTelemetry(string phase)
    {
        if (manipulator == null) return;
        string json = manipulator.BuildTelemetryJson(phase);
        try
        {
            if (ros == null) ros = ROSConnection.GetOrCreateInstance();
            ros.Publish(manipulatorTelemetryTopic, new StringMsg(json));
        }
        catch
        {
            try
            {
                ros.RegisterPublisher<StringMsg>(manipulatorTelemetryTopic);
                ros.Publish(manipulatorTelemetryTopic, new StringMsg(json));
            }
            catch {}
        }
    }

    private void PublishArmState(string st)
    {
        try
        {
            if (ros == null) ros = ROSConnection.GetOrCreateInstance();
            ros.Publish(armStateTopic, new StringMsg(st));
        }
        catch
        {
            try
            {
                ros.RegisterPublisher<StringMsg>(armStateTopic);
                ros.Publish(armStateTopic, new StringMsg(st));
            }
            catch {}
        }
    }

    private static string JsonEscape(string text)
    {
        return (text ?? "").Replace("\\", "\\\\").Replace("\"", "\\\"").Replace('\n', ' ').Replace('\r', ' ');
    }

    private void SendAck(string cmd, bool ok, string error)
    {
        string json = $"{{\"cmd\":\"{cmd}\",\"ok\":{(ok ? "true" : "false")},\"error\":\"{JsonEscape(error)}\"}}";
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

    private void SendAckWithItem(string cmd, bool ok, string error, int itemId, string itemName)
    {
        string json = $"{{\"cmd\":\"{cmd}\",\"ok\":{(ok ? "true" : "false")},\"item_id\":{itemId},\"item_name\":\"{JsonEscape(itemName)}\",\"error\":\"{JsonEscape(error)}\"}}";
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
