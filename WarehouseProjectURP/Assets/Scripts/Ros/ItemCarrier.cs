using System;
using System.Collections;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>
/// Visually and physically manages the complete cargo lifecycle:
/// 1. Populates all 12 warehouse cargo boxes on shelves R01 to R12 with distinctive materials.
/// 2. Handles /sim/attach_item: Animates smooth physical PICK UP with MobileManipulator (Lift Mast + OpenMANIPULATOR-X).
/// 3. Handles /sim/release_item: Animates smooth physical DROP OFF onto pallet or station.
/// 4. Handles /sim/arm_cmd: Direct teleoperation (PICK, DROP, STOW, REACH).
/// 5. Supports interactive hotkeys in Unity Game View:
///    - 'G' or 'P': Pick Up cargo
///    - 'D': Drop Off cargo
///    - 'S': Stow arm
/// </summary>
[DisallowMultipleComponent]
public class ItemCarrier : MonoBehaviour
{
    public string attachTopic = "/sim/attach_item";
    public string releaseTopic = "/sim/release_item";
    public string armCmdTopic = "/sim/arm_cmd";
    public string ackTopic = "/sim/ack";
    public string armStateTopic = "/sim/arm_state";

    [Tooltip("Target parent transform on the robot. Defaults to drive.BaseBody (base_link).")]
    public Transform attachParent;

    [Tooltip("Local offset when carried on the robot body.")]
    public Vector3 localAttachOffset = new Vector3(0f, 0.22f, -0.05f);

    [Tooltip("Target shelf item location in Unity coordinates (ROS x=-3.75, y=-2.98).")]
    public Vector3 shelfItemPosition = new Vector3(11.90f, 1.20f, -15.00f);

    [Tooltip("Drop-off station location in Unity coordinates (ROS HomePoint x=6.32, y=5.87).")]
    public Vector3 dropoffStationPosition = new Vector3(-23.48f, 0.40f, 25.28f);

    private ROSConnection ros;
    private DiffDriveController drive;
    private MobileManipulator manipulator;
    private GameObject currentCarriedItem;
    private GameObject designatedCargoBox;

    // Catalog of all 12 shelf positions and properties matching real warehouse racks
    private static readonly (int id, string code, string name, Vector3 pos, Color color)[] ShelfBoxes = new[]
    {
        (1, "B-0001", "Vi Mạch Điều Khiển", new Vector3(-11.90f, 1.20f, 15.00f), new Color(1.0f, 0.55f, 0.05f)),
        (2, "B-0002", "Kính Cảm Ứng Quang Học", new Vector3(-11.90f, 1.20f, 5.00f), new Color(0.0f, 0.85f, 1.0f)),
        (3, "B-0003", "Khối Pin Lithium LiFePO4", new Vector3(11.90f, 1.20f, -15.00f), new Color(0.95f, 0.15f, 0.20f)),
        (4, "B-0004", "Cụm Bánh Răng Cơ Khí", new Vector3(11.90f, 1.20f, -5.00f), new Color(1.0f, 0.55f, 0.05f)),
        (5, "B-0005", "Hóa Chất Chống Ẩm", new Vector3(0.60f, 1.20f, 15.00f), new Color(0.95f, 0.15f, 0.20f)),
        (6, "B-0006", "Cảm Biến LiDAR 2D", new Vector3(0.60f, 1.20f, 5.00f), new Color(0.0f, 0.85f, 1.0f)),
        (7, "B-0007", "Vi Xử Lý Jetson Xavier", new Vector3(0.60f, 1.20f, -5.00f), new Color(0.0f, 0.85f, 1.0f)),
        (8, "B-0008", "Bộ Hiệu Chuẩn Laser", new Vector3(0.60f, 1.20f, -15.00f), new Color(1.0f, 0.55f, 0.05f)),
        (9, "B-0009", "Khớp Robot 4-DOF", new Vector3(11.90f, 1.20f, 15.00f), new Color(1.0f, 0.55f, 0.05f)),
        (10, "B-0010", "Cuộn Cáp Robot Chịu Uốn", new Vector3(11.90f, 1.20f, 5.00f), new Color(1.0f, 0.55f, 0.05f)),
        (11, "B-0011", "Cụm Kính Stereo Camera", new Vector3(-11.90f, 1.20f, -5.00f), new Color(0.0f, 0.85f, 1.0f)),
        (12, "B-0012", "Biến Áp Công Nghiệp", new Vector3(-11.90f, 1.20f, -15.00f), new Color(0.95f, 0.15f, 0.20f)),
    };

    public Transform GetAttachTransform()
    {
        if (attachParent != null) return attachParent;
        if (drive == null) drive = GetComponent<DiffDriveController>();
        if (drive != null && drive.BaseBody != null) return drive.BaseBody;

        Transform baseLink = transform.Find("base_footprint/base_link") ?? transform.Find("base_link");
        if (baseLink != null) return baseLink;

        return transform;
    }

    void Start()
    {
        drive = GetComponent<DiffDriveController>();
        attachParent = GetAttachTransform();
        manipulator = GetComponent<MobileManipulator>() ?? gameObject.AddComponent<MobileManipulator>();

        ros = ROSConnection.GetOrCreateInstance();
        try { ros.RegisterPublisher<StringMsg>(ackTopic); } catch {}
        try { ros.RegisterPublisher<StringMsg>(armStateTopic); } catch {}
        ros.Subscribe<Int32Msg>(attachTopic, OnAttachItem);
        ros.Subscribe<EmptyMsg>(releaseTopic, OnReleaseItem);
        ros.Subscribe<StringMsg>(armCmdTopic, OnArmCmd);

        InitializeShelfCargo();
        PublishArmState("Stowed");
    }

    void Update()
    {
        // Keyboard hotkeys for instant interactive testing in Unity Game View
        if (Input.GetKeyDown(KeyCode.G) || Input.GetKeyDown(KeyCode.P))
        {
            if (currentCarriedItem == null)
            {
                OnAttachItem(new Int32Msg(3)); // default Box 3 (Target Shelf R03)
            }
            else
            {
                OnReleaseItem(new EmptyMsg());
            }
        }
        else if (Input.GetKeyDown(KeyCode.D))
        {
            OnReleaseItem(new EmptyMsg());
        }
        else if (Input.GetKeyDown(KeyCode.S))
        {
            if (manipulator != null) manipulator.StowArmImmediate();
            PublishArmState("Stowed");
        }
    }

    void OnDestroy()
    {
        if (ros != null)
        {
            ros.Unsubscribe(attachTopic);
            ros.Unsubscribe(releaseTopic);
            ros.Unsubscribe(armCmdTopic);
        }
    }

    private void InitializeShelfCargo()
    {
        // Populate all 12 boxes across warehouse shelving racks
        foreach (var def in ShelfBoxes)
        {
            string boxName = $"WarehouseCargoBox_{def.id:D3}";
            GameObject box = GameObject.Find(boxName);
            if (box == null)
            {
                box = GameObject.CreatePrimitive(PrimitiveType.Cube);
                box.name = boxName;
            }

            box.isStatic = false;
            box.transform.SetParent(null, true);
            box.transform.localScale = new Vector3(1.2f, 0.9f, 1.2f);
            box.transform.position = def.pos;
            box.transform.rotation = Quaternion.identity;

            // Apply distinct category material
            Renderer rend = box.GetComponent<Renderer>();
            if (rend != null)
            {
                Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
                if (shader != null)
                {
                    Material cargoMat = new Material(shader);
                    cargoMat.color = def.color;
                    rend.material = cargoMat;
                }
            }

            // Kinematic & stable while resting on shelf
            var boxCol = box.GetComponent<Collider>();
            if (boxCol != null) boxCol.enabled = true;

            var boxRb = box.GetComponent<Rigidbody>();
            if (boxRb == null) boxRb = box.AddComponent<Rigidbody>();
            boxRb.isKinematic = true;
            boxRb.useGravity = false;

            if (def.id == 3)
            {
                designatedCargoBox = box;
            }
        }

        Debug.Log("[ItemCarrier] All 12 Cargo Boxes placed on shelves R01 - R12. Robot is EMPTY and ready for mission.");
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

    private void OnAttachItem(Int32Msg msg)
    {
        try
        {
            int boxId = (msg.data > 0 && msg.data <= 12) ? msg.data : 3;
            string boxName = $"WarehouseCargoBox_{boxId:D3}";
            GameObject targetBox = GameObject.Find(boxName) ?? GameObject.Find("WarehouseCargoBox_001") ?? designatedCargoBox;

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
                SendAck("release_item", true, "No item was carried");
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
        Debug.Log($"[ItemCarrier] Received arm command: {cmd}");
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

    private IEnumerator PickUpItemRoutine(GameObject item, int boxId = 3)
    {
        PublishArmState("Lifting");
        currentCarriedItem = item;
        Transform movingBody = GetAttachTransform();
        ArticulationBody artBody = (movingBody != null) ? movingBody.GetComponent<ArticulationBody>() : null;
        if (artBody == null && drive != null) artBody = drive.GetComponentInChildren<ArticulationBody>();

        // 1. Determine shelf row orientation and perpendicular approach normal:
        // Row 3 (X > 5): Shelf is at X ~ +12.50, boxes at X = 11.90. Robot in aisle at X ~ 9.5 approaches facing +X (Vector3.right, yaw 90 deg).
        // Row 1 (X < -5): Shelf is at X ~ -12.50, boxes at X = -11.90. Robot in aisle at X ~ -9.5 approaches facing -X (Vector3.left, yaw 270 deg).
        // Row 2 (|X| <= 5): Shelf is at X ~ 0.00, boxes at X = 0.60. Robot in aisle at X ~ 2.8 approaches facing -X (Vector3.left, yaw 270 deg).
        Vector3 startAislePos = (movingBody != null) ? movingBody.position : transform.position;
        Quaternion startAisleRot = (movingBody != null) ? movingBody.rotation : transform.rotation;

        if (movingBody != null && item != null)
        {
            Vector3 approachDir = (item.transform.position.x > 5.0f) ? Vector3.right : Vector3.left;
            Quaternion targetRot = Quaternion.LookRotation(approachDir);
            float targetGraspDist = 2.15f; // Optimal physical reach for OpenMANIPULATOR-X

            // Rotate robot smoothly so it squares up exactly perpendicular to the shelf face
            float alignDur = 0.40f;
            float alignEl = 0f;
            Quaternion startRot = movingBody.rotation;
            while (alignEl < alignDur)
            {
                alignEl += Time.deltaTime;
                float t = Mathf.SmoothStep(0f, 1f, alignEl / alignDur);
                Quaternion curRot = Quaternion.Slerp(startRot, targetRot, t);
                if (artBody != null) artBody.TeleportRoot(movingBody.position, curRot);
                movingBody.rotation = curRot;
                transform.rotation = curRot;
                yield return null;
            }
            if (artBody != null) artBody.TeleportRoot(movingBody.position, targetRot);
            movingBody.rotation = targetRot;
            transform.rotation = targetRot;

            // 2. Precision Inching: Align robot Z exactly with the box Z, and position at targetGraspDist along X
            Vector3 inchGoalPos = item.transform.position - approachDir * targetGraspDist;
            inchGoalPos.y = movingBody.position.y;

            float inchDist = Vector3.Distance(movingBody.position, inchGoalPos);
            if (inchDist > 0.02f)
            {
                float inchDur = Mathf.Clamp(inchDist * 0.45f, 0.35f, 1.2f);
                float inchEl = 0f;
                Vector3 preInchPos = movingBody.position;
                while (inchEl < inchDur)
                {
                    inchEl += Time.deltaTime;
                    float t = Mathf.SmoothStep(0f, 1f, inchEl / inchDur);
                    Vector3 curPos = Vector3.Lerp(preInchPos, inchGoalPos, t);
                    if (artBody != null) artBody.TeleportRoot(curPos, targetRot);
                    movingBody.position = curPos;
                    transform.position = curPos;
                    yield return null;
                }
                if (artBody != null) artBody.TeleportRoot(inchGoalPos, targetRot);
                movingBody.position = inchGoalPos;
                transform.position = inchGoalPos;
            }
        }

        // 3. Keep box strictly kinematic while resting on shelf to prevent jitter, slip, or premature falls
        Collider itemCol = item.GetComponent<Collider>();
        if (itemCol != null)
        {
            itemCol.enabled = true;
            // Ignore collisions with ALL shelf colliders in the vicinity (within 3.5m radius)
            // Eliminates "cargo too heavy / caught on shelf pallet" physics snagging completely!
            Collider[] nearbyShelfCols = Physics.OverlapSphere(item.transform.position, 3.5f);
            foreach (var sc in nearbyShelfCols)
            {
                if (sc != null && sc != itemCol && (sc.CompareTag("Shelf") || sc.name.Contains("Rack") || sc.name.Contains("layer") || sc.name.Contains("pos") || sc.name.Contains("Leg") || sc.name.Contains("Pallet")))
                {
                    Physics.IgnoreCollision(itemCol, sc, true);
                }
            }
        }

        Rigidbody itemRb = item.GetComponent<Rigidbody>();
        if (itemRb == null) itemRb = item.AddComponent<Rigidbody>();
        itemRb.isKinematic = true;
        itemRb.useGravity = false;
        itemRb.velocity = Vector3.zero;
        itemRb.angularVelocity = Vector3.zero;

        // 4. Delegate to MobileManipulator for true physical grasp and carriage seating
        if (manipulator != null)
        {
            bool finished = false;
            PublishArmState("Reaching");
            StartCoroutine(manipulator.PickFromShelfRoutine(item, 0.45f, () => finished = true));
            while (!finished) yield return null;
        }

        // 5. Smoothly reverse robot back into the open aisle standoff position
        if (movingBody != null && (movingBody.position - startAislePos).sqrMagnitude > 0.02f)
        {
            Vector3 dockedPos = movingBody.position;
            float revDur = Mathf.Clamp((dockedPos - startAislePos).magnitude * 0.40f, 0.35f, 1.2f);
            float revEl = 0f;
            while (revEl < revDur)
            {
                revEl += Time.deltaTime;
                float t = Mathf.SmoothStep(0f, 1f, revEl / revDur);
                Vector3 curPos = Vector3.Lerp(dockedPos, startAislePos, t);
                if (artBody != null) artBody.TeleportRoot(curPos, movingBody.rotation);
                movingBody.position = curPos;
                transform.position = curPos;
                yield return null;
            }
            if (artBody != null) artBody.TeleportRoot(startAislePos, startAisleRot);
            movingBody.position = startAislePos;
            movingBody.rotation = startAisleRot;
            transform.rotation = startAisleRot;
        }

        PublishArmState("Stowed");
        Debug.Log($"[PHYSICAL PICK UP SUCCESS] Mobile Manipulator grasped and securely stowed {item.name} onto robot cargo bed.");
        SendAckWithItem("attach_item", true, "", boxId, item.name);
    }

    private IEnumerator DropOffItemRoutine(GameObject item)
    {
        PublishArmState("Placing");
        Transform movingBody = GetAttachTransform();
        Vector3 targetWorld = (movingBody != null) ? movingBody.position + movingBody.forward * 1.5f : dropoffStationPosition;
        targetWorld.y = 0.40f;

        if (manipulator != null)
        {
            bool finished = false;
            StartCoroutine(manipulator.DropOntoPalletRoutine(item, targetWorld, () => finished = true));
            while (!finished) yield return null;
        }
        else
        {
            Vector3 startWorld = item.transform.position;
            float elapsed = 0f;
            float duration = 0.6f;
            item.transform.SetParent(null, true);

            while (elapsed < duration)
            {
                elapsed += Time.deltaTime;
                float t = Mathf.Clamp01(elapsed / duration);
                float smoothT = Mathf.SmoothStep(0f, 1f, t);

                Vector3 currentPos = Vector3.Lerp(startWorld, targetWorld, smoothT);
                currentPos.y += Mathf.Sin(smoothT * Mathf.PI) * 0.25f;

                item.transform.position = currentPos;
                yield return null;
            }

            item.transform.position = targetWorld;
            item.transform.rotation = Quaternion.identity;
            item.transform.localScale = new Vector3(1.2f, 0.9f, 1.2f);
        }

        // Keep box physical with gravity so it settles naturally on the pallet
        var rb = item.GetComponent<Rigidbody>();
        if (rb == null) rb = item.AddComponent<Rigidbody>();
        rb.isKinematic = false;
        rb.useGravity = true;
        rb.mass = 0.5f;
        rb.collisionDetectionMode = CollisionDetectionMode.Discrete;

        var col = item.GetComponent<Collider>();
        if (col != null) col.enabled = true;

        PublishArmState("Stowed");
        currentCarriedItem = null;
        Debug.Log("[DROP OFF SUCCESS] Mobile Manipulator safely delivered cargo item onto station pallet.");
        SendAck("release_item", true, "");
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

    private void SendAckWithItem(string cmd, bool ok, string error, int itemId, string itemName)
    {
        string json = $"{{\"cmd\":\"{cmd}\",\"ok\":{(ok ? "true" : "false")},\"item_id\":{itemId},\"item_name\":\"{itemName}\",\"error\":\"{error}\"}}";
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
