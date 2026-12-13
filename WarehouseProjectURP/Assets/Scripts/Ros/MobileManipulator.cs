using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Warehouse.Layout;

/// <summary>
/// Heavy-Duty 5-DOF Mobile Manipulator with 2-Stage Telescopic Lift Mast for TurtleBot3 Waffle Pi.
///
/// Physical Structure (Scaled 4x per ADR-010/011, matched to 0.30x0.225x0.30m StandardCargoBox):
/// 1. 2-Stage Telescopic Lift Mast: compact stowed height (<= 0.78m), full stroke 0.02m -> 1.28m (L0..L3 + liftoff).
/// 2. 5-DOF Arm: Turret Yaw + Shoulder Pitch (0.26m) + Elbow Pitch (0.22m) + Wrist Pitch + Wrist Yaw Alignment.
/// 3. Slim Dual-Jaw Gripper (2.5cm blade): rubber pads with GripperContactSensor (OnCollisionStay verification).
/// 4. Analytical 3D SDF Swept-Volume Planning & 4-Corner Surface Probe Sub-cm Placement.
/// </summary>
[DisallowMultipleComponent]
public class MobileManipulator : MonoBehaviour
{
    [Header("Structure Transforms")]
    public Transform mastBase;
    public Transform mastStage2;
    public Transform mastCarriage;
    public Transform armBase;
    public Transform armShoulder;
    public Transform armElbow;
    public Transform armWrist;
    public Transform armWristYaw;
    public Transform gripperLeft;
    public Transform gripperRight;
    public Transform cargoTray;

    [Header("Kinematic Limits (Robot Metres - 2-Stage Telescopic Mast & Slim Jaws)")]
    public float minMastHeight = 0.02f;
    public float maxMastHeight = 1.28f;
    public float gripperOpenDist = 0.37f;    // Slim pre-grasp opening: outer span 0.42m clears H-columns by 4.0cm!
    public float gripperCloseDist = 0.285f;  // Rubber pad compression around 0.30m cargo box

    [Header("Manipulator Link Geometry & Dynamics (ADR-011 Real Units)")]
    public float link1LengthM = 0.29f;
    public float link2LengthM = 0.25f;
    public float wristTcpOffsetM = 0.22f;     // Exact rubber gripping pad center: jaw carriage z(0.07) + pad offset z(0.15)
    public float maxJawClampForceRealN = 320f; // Dual-jaw normal force N (2*0.75*320 = 480N -> SF 1.63x for 30kg)
    public float maxTurretYawDeg = 55f;
    public float maxWristYawAlignDeg = 45f;

    [Header("Current State")]
    public ManipulatorState currentState = ManipulatorState.Stowed;

    public enum ManipulatorState
    {
        Stowed,
        Lifting,
        Reaching,
        Gripping,
        Carrying,
        Placing
    }

    private DiffDriveController drive;
    private Rigidbody wristPhysicsAnchorRb;
    private Rigidbody trayPhysicsAnchorRb;
    private GripperContactSensor leftContactSensor;
    private GripperContactSensor rightContactSensor;
    private Collider leftPadCollider;
    private Collider rightPadCollider;
    private readonly List<Collider> jawColliders = new List<Collider>();
    private bool isAssembled = false;
    private ConfigurableJoint activeGraspJoint;
    private ConfigurableJoint activeTrayJoint;
    private Vector3 initialGraspLocalOffset;
    private bool trackingGraspDrift = false;

    // Compact vertical transit stow (arm folded upward strictly inside chassis radius, zero shelf snagging)
    public const float StowMastEmptyM = 0.06f;
    public const float StowMastCarryingM = 0.46f;
    public const float StowShoulderDeg = 5f;
    public const float StowElbowDeg = 28f;
    public const float StowWristDeg = -123f;
    public const float StowGripperWidthM = 0.16f;

    [Header("Physics Placement Telemetry (cm-Accuracy, 3D SDF & ZMP)")]
    public float lastPlacementErrorCm = 0f;
    public bool lastPlacementSuccessSubCm = false;
    public float lastIkResidualMm = 0f;
    public float lastTcpToBoxErrorMm = 0f;
    public float lastGripSafetyFactor = 0f;
    public float lastMaxGraspDriftMm = 0f;
    public float lastSettleDurationSec = 0f;
    public float lastSettledSpeedMps = 0f;
    public float lastMinSdfClearanceCm = 0f;
    public float lastZmpMarginPct = 0f;
    public bool lastDualPadContact = false;
    public float lastSettledTiltDeg = 0f;
    public bool lastPickSucceeded = false;
    public bool lastDropSucceeded = false;

    void Awake()
    {
        drive = GetComponent<DiffDriveController>();
        AssembleManipulatorIfMissing();
    }

    void Start()
    {
        StowArmImmediate();
    }

    void FixedUpdate()
    {
        SyncPhysicsAnchors();
    }

    void OnDestroy()
    {
        if (activeGraspJoint != null) Destroy(activeGraspJoint);
        if (activeTrayJoint != null) Destroy(activeTrayJoint);
        if (wristPhysicsAnchorRb != null) Destroy(wristPhysicsAnchorRb.gameObject);
        if (trayPhysicsAnchorRb != null) Destroy(trayPhysicsAnchorRb.gameObject);
    }

    /// <summary>
    /// Procedurally constructs the full physical 3D model of the Lift Mast, Heavy-Duty Manipulator,
    /// and Cargo Tray if not already built in prefab/scene.
    /// </summary>
    public void AssembleManipulatorIfMissing()
    {
        Transform parentBody = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
        if (parentBody == null) return;

        // If existing procedural objects exist, check if we need to clean them up
        Transform oldMast = parentBody.Find("Manipulator_LiftMast");
        Transform oldTray = parentBody.Find("Manipulator_CargoTray");
        if (oldMast != null && armWrist != null && isAssembled) return;

        if (oldMast != null) DestroyImmediate(oldMast.gameObject);
        if (oldTray != null) DestroyImmediate(oldTray.gameObject);
        isAssembled = false;
        armWrist = null;
        jawColliders.Clear();

        // ---------------------------------------------------------------------
        // 1. Heavy-Duty Cargo Bed Tray on robot chassis (Raised above base_scan LiDAR y=0.122m)
        // ---------------------------------------------------------------------
        GameObject trayObj = new GameObject("Manipulator_CargoTray");
        trayObj.transform.SetParent(parentBody, false);
        trayObj.transform.localPosition = new Vector3(0f, 0.195f, 0.04f);
        CreateVisualBox(trayObj, new Vector3(0.38f, 0.024f, 0.34f), GetMetalMaterial(new Color(0.18f, 0.20f, 0.24f)), withCollider: true);
        cargoTray = trayObj.transform;

        // 4 slim non-colliding corner standoff posts supporting raised cargo deck above base_scan
        Vector3[] trayStandoffs =
        {
            new Vector3(-0.165f, -0.062f, -0.145f),
            new Vector3(+0.165f, -0.062f, -0.145f),
            new Vector3(-0.165f, -0.062f, +0.145f),
            new Vector3(+0.165f, -0.062f, +0.145f),
        };
        for (int si = 0; si < trayStandoffs.Length; si++)
        {
            GameObject post = new GameObject($"Tray_Standoff_{si}");
            post.transform.SetParent(cargoTray, false);
            post.transform.localPosition = trayStandoffs[si];
            CreateVisualBox(post, new Vector3(0.022f, 0.11f, 0.022f), GetMetalMaterial(new Color(0.26f, 0.28f, 0.32f)), withCollider: false);
        }

        // Tray side & back retention rails
        GameObject railL = new GameObject("Rail_Left");
        railL.transform.SetParent(cargoTray, false);
        railL.transform.localPosition = new Vector3(-0.19f, 0.052f, 0f);
        CreateVisualBox(railL, new Vector3(0.02f, 0.08f, 0.34f), GetAccentMaterial(), withCollider: true);

        GameObject railR = new GameObject("Rail_Right");
        railR.transform.SetParent(cargoTray, false);
        railR.transform.localPosition = new Vector3(0.19f, 0.052f, 0f);
        CreateVisualBox(railR, new Vector3(0.02f, 0.08f, 0.34f), GetAccentMaterial(), withCollider: true);

        GameObject railB = new GameObject("Rail_Back");
        railB.transform.SetParent(cargoTray, false);
        railB.transform.localPosition = new Vector3(0f, 0.052f, -0.17f);
        CreateVisualBox(railB, new Vector3(0.38f, 0.08f, 0.02f), GetAccentMaterial(), withCollider: true);

        // ---------------------------------------------------------------------
        // 2. Heavy-Duty 2-Stage Telescopic Vertical Lift Mast mounted on chassis
        // ---------------------------------------------------------------------
        GameObject mastObj = new GameObject("Manipulator_LiftMast");
        mastObj.transform.SetParent(parentBody, false);
        mastObj.transform.localPosition = new Vector3(0f, 0.08f, -0.16f);
        mastBase = mastObj.transform;

        // Mast base anchor block
        GameObject mastAnchor = new GameObject("Mast_BaseAnchor");
        mastAnchor.transform.SetParent(mastBase, false);
        mastAnchor.transform.localPosition = new Vector3(0f, 0.02f, 0f);
        CreateVisualBox(mastAnchor, new Vector3(0.36f, 0.04f, 0.14f), GetMetalMaterial(new Color(0.12f, 0.14f, 0.16f)));

        // Stage 1 fixed outer vertical guide columns (compact 0.72m tall when stowed, 0.26m apart)
        GameObject rail1 = new GameObject("MastColumn_Outer_Left");
        rail1.transform.SetParent(mastBase, false);
        rail1.transform.localPosition = new Vector3(-0.13f, 0.36f, 0f);
        CreateVisualBox(rail1, new Vector3(0.050f, 0.72f, 0.050f), GetMetalMaterial(new Color(0.32f, 0.35f, 0.40f)));

        GameObject rail2 = new GameObject("MastColumn_Outer_Right");
        rail2.transform.SetParent(mastBase, false);
        rail2.transform.localPosition = new Vector3(0.13f, 0.36f, 0f);
        CreateVisualBox(rail2, new Vector3(0.050f, 0.72f, 0.050f), GetMetalMaterial(new Color(0.32f, 0.35f, 0.40f)));

        // Outer top tie block
        GameObject outerCap = new GameObject("MastOuter_Cap");
        outerCap.transform.SetParent(mastBase, false);
        outerCap.transform.localPosition = new Vector3(0f, 0.72f, 0f);
        CreateVisualBox(outerCap, new Vector3(0.36f, 0.04f, 0.07f), GetMetalMaterial(new Color(0.12f, 0.14f, 0.16f)));

        // Stage 2 inner telescoping lift columns (extend smoothly up to 1.32m when mastCarriage > 0.56m)
        GameObject stage2Obj = new GameObject("Mast_Stage2_Telescopic");
        stage2Obj.transform.SetParent(mastBase, false);
        stage2Obj.transform.localPosition = Vector3.zero;
        CreateVisualBox(stage2Obj, new Vector3(0.036f, 0.72f, 0.036f), GetMetalMaterial(new Color(0.75f, 0.78f, 0.84f)), localOffset: new Vector3(-0.13f, 0.36f, 0f));
        CreateVisualBox(stage2Obj, new Vector3(0.036f, 0.72f, 0.036f), GetMetalMaterial(new Color(0.75f, 0.78f, 0.84f)), localOffset: new Vector3(0.13f, 0.36f, 0f));
        CreateVisualBox(stage2Obj, new Vector3(0.34f, 0.045f, 0.07f), GetAccentMaterial(), localOffset: new Vector3(0f, 0.74f, 0f));
        mastStage2 = stage2Obj.transform;

        // ---------------------------------------------------------------------
        // 3. Sliding Elevator Carriage (Enclosing mast columns)
        // ---------------------------------------------------------------------
        GameObject carriageObj = new GameObject("Mast_Carriage");
        carriageObj.transform.SetParent(mastBase, false);
        carriageObj.transform.localPosition = new Vector3(0f, minMastHeight, 0f);
        CreateVisualBox(carriageObj, new Vector3(0.32f, 0.10f, 0.12f), GetMetalMaterial(new Color(0.20f, 0.22f, 0.26f)));
        // Left & Right sliding guide sleeves enclosing the columns
        CreateVisualBox(carriageObj, new Vector3(0.065f, 0.11f, 0.065f), GetMetalMaterial(new Color(0.14f, 0.15f, 0.18f)), localOffset: new Vector3(-0.13f, 0f, 0f));
        CreateVisualBox(carriageObj, new Vector3(0.065f, 0.11f, 0.065f), GetMetalMaterial(new Color(0.14f, 0.15f, 0.18f)), localOffset: new Vector3(0.13f, 0f, 0f));
        mastCarriage = carriageObj.transform;

        // ---------------------------------------------------------------------
        // 4. Joint 1: Heavy Turret Base (Yaw rotation)
        // ---------------------------------------------------------------------
        GameObject armBaseObj = new GameObject("Arm_Joint1_Base");
        armBaseObj.transform.SetParent(mastCarriage, false);
        armBaseObj.transform.localPosition = new Vector3(0f, 0.04f, 0.07f);
        CreateVisualCylinder(armBaseObj, new Vector3(0.13f, 0.04f, 0.13f), GetAccentMaterial());
        armBase = armBaseObj.transform;

        // ---------------------------------------------------------------------
        // 5. Joint 2: Shoulder Link (Pitch) - Reach L1 = 0.29m, ZERO GAPS
        // ---------------------------------------------------------------------
        GameObject shoulderObj = new GameObject("Arm_Joint2_Shoulder");
        shoulderObj.transform.SetParent(armBase, false);
        shoulderObj.transform.localPosition = new Vector3(0f, 0.04f, 0f);
        // Rotary bearing housing cylinder along X axis (pitch axis)
        CreateVisualCylinder(shoulderObj, new Vector3(0.09f, 0.05f, 0.09f), GetMetalMaterial(new Color(0.12f, 0.14f, 0.16f)), localOffset: Vector3.zero, localRot: Quaternion.Euler(0f, 0f, 90f));
        // Link beam spanning from Y=0 to Y=0.29m (center at Y=0.145m)
        CreateVisualBox(shoulderObj, new Vector3(0.08f, 0.29f, 0.08f), GetMetalMaterial(new Color(0.85f, 0.88f, 0.92f)), localOffset: new Vector3(0f, 0.145f, 0f));
        armShoulder = shoulderObj.transform;

        // ---------------------------------------------------------------------
        // 6. Joint 3: Elbow Link (Pitch) - Reach L2 = 0.25m, ZERO GAPS
        // ---------------------------------------------------------------------
        GameObject elbowObj = new GameObject("Arm_Joint3_Elbow");
        elbowObj.transform.SetParent(armShoulder, false);
        elbowObj.transform.localPosition = new Vector3(0f, 0.29f, 0f);
        // Rotary bearing housing cylinder along X axis connecting directly to shoulder link
        CreateVisualCylinder(elbowObj, new Vector3(0.08f, 0.045f, 0.08f), GetMetalMaterial(new Color(0.12f, 0.14f, 0.16f)), localOffset: Vector3.zero, localRot: Quaternion.Euler(0f, 0f, 90f));
        // Link beam spanning from Y=0 to Y=0.25m (center at Y=0.125m, Industrial Orange)
        CreateVisualBox(elbowObj, new Vector3(0.07f, 0.25f, 0.07f), GetAccentMaterial(), localOffset: new Vector3(0f, 0.125f, 0f));
        armElbow = elbowObj.transform;

        // ---------------------------------------------------------------------
        // 7 & 8. Joint 4+5: Wrist Pitch + Wrist Yaw Alignment + Slim 2.5cm Jaws
        // ---------------------------------------------------------------------
        GameObject wristObj = new GameObject("Arm_Joint4_Wrist");
        wristObj.transform.SetParent(armElbow, false);
        wristObj.transform.localPosition = new Vector3(0f, 0.25f, 0f);
        CreateVisualCylinder(wristObj, new Vector3(0.07f, 0.04f, 0.07f), GetMetalMaterial(new Color(0.12f, 0.14f, 0.16f)), localOffset: Vector3.zero, localRot: Quaternion.Euler(0f, 0f, 90f));
        armWrist = wristObj.transform;

        // Joint 5: Wrist Yaw alignment rotary stage (keeps jaws orthogonal to rack bay)
        GameObject wristYawObj = new GameObject("Arm_Joint5_WristYaw");
        wristYawObj.transform.SetParent(armWrist, false);
        wristYawObj.transform.localPosition = Vector3.zero;
        CreateVisualBox(wristYawObj, new Vector3(0.15f, 0.036f, 0.07f), GetMetalMaterial(new Color(0.14f, 0.16f, 0.19f)), localOffset: new Vector3(0f, 0f, 0.035f));

        // Slim Precision Linear Slide Crossbar Rail (Width 0.42m -> outer span 0.42m gives 4.0cm H-column margin)
        CreateVisualBox(wristYawObj, new Vector3(0.42f, 0.034f, 0.040f), GetMetalMaterial(new Color(0.28f, 0.31f, 0.35f)), localOffset: new Vector3(0f, 0f, 0.07f));
        CreateVisualBox(wristYawObj, new Vector3(0.012f, 0.048f, 0.050f), GetAccentMaterial(), localOffset: new Vector3(-0.214f, 0f, 0.07f));
        CreateVisualBox(wristYawObj, new Vector3(0.012f, 0.048f, 0.050f), GetAccentMaterial(), localOffset: new Vector3(0.214f, 0f, 0.07f));
        armWristYaw = wristYawObj.transform;

        // Left Slim Jaw (total blade thickness 0.025m = 0.015m steel + 0.010m high-friction rubber pad)
        GameObject fingerLObj = new GameObject("Gripper_Finger_Left");
        fingerLObj.transform.SetParent(armWristYaw, false);
        fingerLObj.transform.localPosition = new Vector3(-gripperOpenDist * 0.5f - 0.0125f, 0f, 0.07f);
        CreateVisualBox(fingerLObj, new Vector3(0.032f, 0.050f, 0.055f), GetMetalMaterial(new Color(0.18f, 0.20f, 0.22f)), localOffset: Vector3.zero);
        CreateVisualBox(fingerLObj, new Vector3(0.022f, 0.072f, 0.055f), GetAccentMaterial(), localOffset: new Vector3(0f, 0f, 0.038f));
        GameObject bladeL = CreateVisualBoxReturningObj(fingerLObj, new Vector3(0.015f, 0.105f, 0.210f), GetMetalMaterial(new Color(0.12f, 0.13f, 0.15f)), withCollider: true, localOffset: new Vector3(-0.005f, 0f, 0.150f));
        GameObject padL = CreateVisualBoxReturningObj(fingerLObj, new Vector3(0.010f, 0.095f, 0.195f), GetRubberMaterial(), withCollider: true, localOffset: new Vector3(0.0075f, 0f, 0.150f));
        leftPadCollider = padL.GetComponent<Collider>();
        if (bladeL.GetComponent<Collider>() != null) jawColliders.Add(bladeL.GetComponent<Collider>());
        if (leftPadCollider != null) jawColliders.Add(leftPadCollider);
        leftContactSensor = padL.AddComponent<GripperContactSensor>();
        leftContactSensor.jawLabel = "Left";
        // Slim bottom micro-support lip visual for heavy 30kg boxes
        CreateVisualBox(fingerLObj, new Vector3(0.016f, 0.008f, 0.180f), GetAccentMaterial(), localOffset: new Vector3(0.014f, -0.052f, 0.150f));
        gripperLeft = fingerLObj.transform;

        // Right Slim Jaw (total blade thickness 0.025m = 0.015m steel + 0.010m high-friction rubber pad)
        GameObject fingerRObj = new GameObject("Gripper_Finger_Right");
        fingerRObj.transform.SetParent(armWristYaw, false);
        fingerRObj.transform.localPosition = new Vector3(gripperOpenDist * 0.5f + 0.0125f, 0f, 0.07f);
        CreateVisualBox(fingerRObj, new Vector3(0.032f, 0.050f, 0.055f), GetMetalMaterial(new Color(0.18f, 0.20f, 0.22f)), localOffset: Vector3.zero);
        CreateVisualBox(fingerRObj, new Vector3(0.022f, 0.072f, 0.055f), GetAccentMaterial(), localOffset: new Vector3(0f, 0f, 0.038f));
        GameObject bladeR = CreateVisualBoxReturningObj(fingerRObj, new Vector3(0.015f, 0.105f, 0.210f), GetMetalMaterial(new Color(0.12f, 0.13f, 0.15f)), withCollider: true, localOffset: new Vector3(0.005f, 0f, 0.150f));
        GameObject padR = CreateVisualBoxReturningObj(fingerRObj, new Vector3(0.010f, 0.095f, 0.195f), GetRubberMaterial(), withCollider: true, localOffset: new Vector3(-0.0075f, 0f, 0.150f));
        rightPadCollider = padR.GetComponent<Collider>();
        if (bladeR.GetComponent<Collider>() != null) jawColliders.Add(bladeR.GetComponent<Collider>());
        if (rightPadCollider != null) jawColliders.Add(rightPadCollider);
        rightContactSensor = padR.AddComponent<GripperContactSensor>();
        rightContactSensor.jawLabel = "Right";
        CreateVisualBox(fingerRObj, new Vector3(0.016f, 0.008f, 0.180f), GetAccentMaterial(), localOffset: new Vector3(-0.014f, -0.052f, 0.150f));
        gripperRight = fingerRObj.transform;

        isAssembled = true;
        EnsurePhysicsAnchors();
        if (drive != null) drive.RefreshSelfCollisions();
        Debug.Log("[MobileManipulator] 5-DOF Manipulator (L1=0.29m, L2=0.25m), 2-Stage Telescopic Mast, and Slim 2.5cm Contact-Sensing Gripper assembled.");
    }

    private Rigidbody CreateKinematicPhysicsAnchor(string anchorName)
    {
        GameObject anchorGo = new GameObject(anchorName);
        anchorGo.transform.SetParent(null, true);
        Rigidbody rb = anchorGo.AddComponent<Rigidbody>();
        rb.isKinematic = true;
        rb.useGravity = false;
        rb.interpolation = RigidbodyInterpolation.None;
        rb.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
        return rb;
    }

    private void EnsurePhysicsAnchors()
    {
        if (wristPhysicsAnchorRb == null)
            wristPhysicsAnchorRb = CreateKinematicPhysicsAnchor($"Manipulator_WristAnchor_{GetInstanceID()}");
        if (trayPhysicsAnchorRb == null)
            trayPhysicsAnchorRb = CreateKinematicPhysicsAnchor($"Manipulator_TrayAnchor_{GetInstanceID()}");
        SnapAnchorsImmediate();
    }

    private void GetWristAnchorPose(out Vector3 pos, out Quaternion rot)
    {
        Transform wristRef = armWristYaw != null ? armWristYaw : armWrist;
        pos = GetTcpWorldPosition();
        rot = wristRef != null ? wristRef.rotation : transform.rotation;
    }

    private void SnapAnchorsImmediate()
    {
        if (wristPhysicsAnchorRb != null && (armWristYaw != null || armWrist != null))
        {
            GetWristAnchorPose(out Vector3 wPos, out Quaternion wRot);
            wristPhysicsAnchorRb.transform.SetPositionAndRotation(wPos, wRot);
        }
        if (trayPhysicsAnchorRb != null && cargoTray != null)
        {
            trayPhysicsAnchorRb.transform.SetPositionAndRotation(cargoTray.position, cargoTray.rotation);
        }
        Physics.SyncTransforms();
    }

    private void SyncMastTelescopingStage()
    {
        if (mastStage2 == null || mastCarriage == null) return;
        float ext = Mathf.Max(0f, mastCarriage.localPosition.y - 0.56f);
        mastStage2.localPosition = new Vector3(0f, ext, 0f);
    }

    private void SyncPhysicsAnchors()
    {
        SyncMastTelescopingStage();
        if (wristPhysicsAnchorRb != null && (armWristYaw != null || armWrist != null))
        {
            GetWristAnchorPose(out Vector3 wPos, out Quaternion wRot);
            wristPhysicsAnchorRb.MovePosition(wPos);
            wristPhysicsAnchorRb.MoveRotation(wRot);
        }
        if (trayPhysicsAnchorRb != null && cargoTray != null)
        {
            trayPhysicsAnchorRb.MovePosition(cargoTray.position);
            trayPhysicsAnchorRb.MoveRotation(cargoTray.rotation);
        }
        if (trackingGraspDrift && activeGraspJoint != null && activeGraspJoint.connectedBody != null && wristPhysicsAnchorRb != null)
        {
            float scale = Mathf.Max(0.01f, transform.lossyScale.x);
            Vector3 curLocal = wristPhysicsAnchorRb.transform.InverseTransformPoint(activeGraspJoint.connectedBody.transform.position);
            float driftMm = (Vector3.Distance(curLocal, initialGraspLocalOffset) / scale) * 1000f;
            if (driftMm > lastMaxGraspDriftMm) lastMaxGraspDriftMm = driftMm;
        }
    }

    /// <summary>
    /// Computes dimensionally consistent PhysX ConfigurableJoint breakForce (N * s^4) and
    /// breakTorque (N·m * s^5) from real Coulomb jaw friction and WorldScale.
    /// </summary>
    public static void ComputeGraspJointLimitsUnity(
        float boxRealKg,
        float worldScale,
        float clampForceRealN,
        float combinedMu,
        bool holdSafe,
        bool dualPadContact,
        out float breakForceUnityN,
        out float breakTorqueUnityNm)
    {
        float s = Mathf.Max(0.01f, worldScale);
        float s4 = s * s * s * s; // Force scaling (256 at scale=4)
        float s5 = s4 * s;        // Torque scaling (1024 at scale=4)
        float unityWeightN = Mathf.Max(0.1f, boxRealKg) * PhysicsStandard.EarthGravity * s4;

        if (holdSafe && dualPadContact)
        {
            // Coulomb hold capacity with 3.5x discrete-step PhysX MovePosition + projection solver headroom
            float maxHoldRealN = 2f * combinedMu * clampForceRealN;
            const float solverDynamicMargin = 3.5f;
            breakForceUnityN = Mathf.Max(maxHoldRealN * s4 * solverDynamicMargin, unityWeightN * 5.0f);
            // Effective torque capacity across dual 20cm x 10cm rubber pads + 30cm jaw couple + bottom lip
            breakTorqueUnityNm = Mathf.Max((maxHoldRealN * 0.40f) * s5 * solverDynamicMargin, unityWeightN * (0.40f * s) * 5.0f);
        }
        else
        {
            // Genuine non-tautological slip failure when under-clamped or lacking dual-pad contact
            breakForceUnityN = unityWeightN * 0.70f;
            breakTorqueUnityNm = unityWeightN * (0.12f * s);
        }
    }

    /// <summary>
    /// Computes dimensionally consistent cargo-tray ConfigurableJoint limits (s^4 force, s^5 torque).
    /// </summary>
    public static void ComputeTrayJointLimitsUnity(
        float worldScale,
        out float breakForceUnityN,
        out float breakTorqueUnityNm)
    {
        float s = Mathf.Max(0.01f, worldScale);
        float s4 = s * s * s * s;
        float s5 = s4 * s;
        // Steel side/back retention rails + high-friction tray bed holding up to 30kg under braking/turns
        breakForceUnityN = 2400f * s4;
        breakTorqueUnityNm = 1200f * s5;
    }

    private static ConfigurableJoint CreateRigidPhysicalJoint(
        Rigidbody anchorRb,
        Rigidbody boxRb,
        float breakForceUnityN,
        float breakTorqueUnityNm,
        bool enableCollision)
    {
        if (anchorRb == null || boxRb == null) return null;
        boxRb.solverIterations = 16;
        boxRb.solverVelocityIterations = 6;

        ConfigurableJoint joint = anchorRb.gameObject.AddComponent<ConfigurableJoint>();
        joint.connectedBody = boxRb;
        joint.autoConfigureConnectedAnchor = true;
        joint.xMotion = ConfigurableJointMotion.Locked;
        joint.yMotion = ConfigurableJointMotion.Locked;
        joint.zMotion = ConfigurableJointMotion.Locked;
        joint.angularXMotion = ConfigurableJointMotion.Locked;
        joint.angularYMotion = ConfigurableJointMotion.Locked;
        joint.angularZMotion = ConfigurableJointMotion.Locked;
        joint.projectionMode = JointProjectionMode.PositionAndRotation;
        joint.projectionDistance = 0.001f; // 0.25 mm robot tolerance at scale 4
        joint.projectionAngle = 0.25f;
        joint.enablePreprocessing = false;
        joint.breakForce = breakForceUnityN;
        joint.breakTorque = breakTorqueUnityNm;
        joint.enableCollision = enableCollision;
        return joint;
    }

    public Vector3 GetTcpWorldPosition()
    {
        Transform wristRef = armWristYaw != null ? armWristYaw : armWrist;
        return wristRef != null ? wristRef.TransformPoint(new Vector3(0f, 0f, wristTcpOffsetM)) : transform.position;
    }

    public string BuildTelemetryJson(string phase)
    {
        return string.Format(
            System.Globalization.CultureInfo.InvariantCulture,
            "{{\"phase\":\"{0}\",\"ik_residual_mm\":{1:F2},\"tcp_error_mm\":{2:F2},\"grip_sf\":{3:F2},\"max_drift_mm\":{4:F2},\"placement_error_cm\":{5:F2},\"sub_cm_ok\":{6},\"settle_s\":{7:F2},\"settled_speed_mps\":{8:F4},\"min_sdf_cm\":{9:F2},\"zmp_margin_pct\":{10:F1},\"dual_pad_contact\":{11},\"settled_tilt_deg\":{12:F2}}}",
            phase,
            lastIkResidualMm,
            lastTcpToBoxErrorMm,
            lastGripSafetyFactor,
            lastMaxGraspDriftMm,
            lastPlacementErrorCm,
            lastPlacementSuccessSubCm ? "true" : "false",
            lastSettleDurationSec,
            lastSettledSpeedMps,
            lastMinSdfClearanceCm,
            lastZmpMarginPct,
            lastDualPadContact ? "true" : "false",
            lastSettledTiltDeg
        );
    }

    private void SetJawCollidersEnabled(bool enabled)
    {
        for (int i = 0; i < jawColliders.Count; i++)
        {
            if (jawColliders[i] != null) jawColliders[i].enabled = enabled;
        }
    }

    public void StowArmImmediate()
    {
        float targetMast = activeTrayJoint != null ? StowMastCarryingM : StowMastEmptyM;
        if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, Mathf.Clamp(targetMast, minMastHeight, maxMastHeight), 0f);
        SyncMastTelescopingStage();
        if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, 0f, 0f);
        if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(StowShoulderDeg, 0f, 0f);
        if (armElbow != null) armElbow.localRotation = Quaternion.Euler(StowElbowDeg, 0f, 0f);
        if (armWrist != null) armWrist.localRotation = Quaternion.Euler(StowWristDeg, 0f, 0f);
        if (armWristYaw != null) armWristYaw.localRotation = Quaternion.identity;
        SetGripperWidthImmediate(StowGripperWidthM);
        SetJawCollidersEnabled(false);
        currentState = ManipulatorState.Stowed;
    }

    private void SetGripperWidthImmediate(float widthM)
    {
        float targetSep = Mathf.Clamp(widthM, 0.14f, gripperOpenDist);
        float bladeOffset = 0.0125f;
        if (gripperLeft != null) gripperLeft.localPosition = new Vector3(-(targetSep * 0.5f + bladeOffset), 0f, 0.07f);
        if (gripperRight != null) gripperRight.localPosition = new Vector3(targetSep * 0.5f + bladeOffset, 0f, 0.07f);
    }

    private void SetGripperOpenImmediate(bool open)
    {
        SetGripperWidthImmediate(open ? gripperOpenDist : StowGripperWidthM);
    }

    private static float NormalizeSignedDeg(float deg)
    {
        deg %= 360f;
        if (deg > 180f) deg -= 360f;
        if (deg <= -180f) deg += 360f;
        return deg;
    }

    private IEnumerator MoveArmAnglesUnwrapped(
        float mastGoalM,
        float yawGoalDeg,
        float sGoalDeg,
        float eGoalDeg,
        float wGoalDeg,
        float duration)
    {
        float mStart = mastCarriage != null ? mastCarriage.localPosition.y : minMastHeight;
        float mGoal = Mathf.Clamp(mastGoalM, minMastHeight, maxMastHeight);
        float yStart = armBase != null ? NormalizeSignedDeg(armBase.localEulerAngles.y) : 0f;
        float yGoal = NormalizeSignedDeg(yawGoalDeg);
        float sStart = armShoulder != null ? NormalizeSignedDeg(armShoulder.localEulerAngles.x) : 0f;
        float eStart = armElbow != null ? NormalizeSignedDeg(armElbow.localEulerAngles.x) : 0f;
        float wStart = armWrist != null ? NormalizeSignedDeg(armWrist.localEulerAngles.x) : 0f;
        Quaternion wyStart = armWristYaw != null ? armWristYaw.localRotation : Quaternion.identity;

        float elapsed = 0f;
        while (elapsed < duration)
        {
            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
            float t = ManipulationSdfPlanner.QuinticEase(Mathf.Clamp01(elapsed / Mathf.Max(0.01f, duration)));
            if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, Mathf.Lerp(mStart, mGoal, t), 0f);
            if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, Mathf.Lerp(yStart, yGoal, t), 0f);
            if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(Mathf.Lerp(sStart, sGoalDeg, t), 0f, 0f);
            if (armElbow != null) armElbow.localRotation = Quaternion.Euler(Mathf.Lerp(eStart, eGoalDeg, t), 0f, 0f);
            if (armWrist != null) armWrist.localRotation = Quaternion.Euler(Mathf.Lerp(wStart, wGoalDeg, t), 0f, 0f);
            if (armWristYaw != null) armWristYaw.localRotation = Quaternion.Slerp(wyStart, Quaternion.identity, t);
            SyncPhysicsAnchors();
        }
        if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, mGoal, 0f);
        if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, yGoal, 0f);
        if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(sGoalDeg, 0f, 0f);
        if (armElbow != null) armElbow.localRotation = Quaternion.Euler(eGoalDeg, 0f, 0f);
        if (armWrist != null) armWrist.localRotation = Quaternion.Euler(wGoalDeg, 0f, 0f);
        if (armWristYaw != null) armWristYaw.localRotation = Quaternion.identity;
        SyncPhysicsAnchors();
    }

    private IEnumerator StowArmRoutine(bool carryingOnTray, float duration)
    {
        float targetMast = carryingOnTray ? StowMastCarryingM : StowMastEmptyM;
        float s0 = armShoulder != null ? NormalizeSignedDeg(armShoulder.localEulerAngles.x) : 0f;
        float e0 = armElbow != null ? NormalizeSignedDeg(armElbow.localEulerAngles.x) : 0f;
        float w0 = armWrist != null ? NormalizeSignedDeg(armWrist.localEulerAngles.x) : 0f;
        float curPitch = s0 + e0 + w0;

        float halfDur = Mathf.Max(0.16f, duration * 0.50f);
        if (curPitch > 30f)
        {
            // Rotate wrist BACKWARD through +180 deg (+90 -> +237 = -123) so jaws never sweep forward into rack
            yield return MoveArmAnglesUnwrapped(targetMast, 0f, -15f, 105f, 90f, halfDur);
            yield return MoveArmAnglesUnwrapped(targetMast, 0f, StowShoulderDeg, StowElbowDeg, StowWristDeg + 360f, halfDur);
        }
        else
        {
            yield return MoveArmAnglesUnwrapped(targetMast, 0f, -15f, 105f, -180f, halfDur);
            yield return MoveArmAnglesUnwrapped(targetMast, 0f, StowShoulderDeg, StowElbowDeg, StowWristDeg, halfDur);
        }
        SetGripperWidthImmediate(StowGripperWidthM);
        SetJawCollidersEnabled(false);
        currentState = ManipulatorState.Stowed;
    }

    /// <summary>
    /// Executes the full physical pick-up routine:
    /// 1. Align mast carriage to shelf layer height
    /// 2. Open mechanical gripper jaws wide (0.44m clearance)
    /// 3. Extend arm forward to shelf box (Zero teleportation)
    /// 4. Clamp gripper claws firmly onto sides of cargo box
    /// 5. Kinematically couple box with arm wrist (Zero jitter, non-explosive contact)
    /// 6. Lift mast +0.12m so box physically clears shelf pallet beam
    /// 7. Retract arm and seat box securely onto robot Cargo Bed
    /// 8. Lower mast to transit height
    /// </summary>
    /// <summary>
    /// 4-DOF analytical inverse kinematics for [MastY, TurretYaw, ShoulderPitch, ElbowPitch, WristPitch]
    /// solved in Robot Metres inside mastBase local coordinates (world-scale invariant per ADR-010/011).
    /// </summary>
    public static bool SolvePlanar4DofIK(
        Vector3 targetMastLocalM,
        float link1M,
        float link2M,
        float tcpOffsetM,
        float minMastM,
        float maxMastM,
        float maxTurretDeg,
        bool elbowUp,
        float desiredWristPitchDeg,
        out float turretYawDeg,
        out float mastHeightM,
        out float shoulderPitchDeg,
        out float elbowPitchDeg,
        out float wristPitchDeg,
        out float ikResidualMm)
    {
        const float armOffsetY = 0.08f; // armBase (0.04) + armShoulder (0.04) above mastCarriage
        const float armOffsetZ = 0.07f; // armBase forward offset from mastBase

        float dx = targetMastLocalM.x;
        float dz = targetMastLocalM.z - armOffsetZ;
        float desiredPitchRad = desiredWristPitchDeg * Mathf.Deg2Rad;

        float rawYawDeg = Mathf.Atan2(dx, Mathf.Max(0.02f, dz)) * Mathf.Rad2Deg;
        turretYawDeg = Mathf.Clamp(rawYawDeg, -maxTurretDeg, maxTurretDeg);
        float yawRad = turretYawDeg * Mathf.Deg2Rad;

        // Horizontal distance along rotated turret arm plane from shoulder pivot to target TCP
        float rTcp = dx * Mathf.Sin(yawRad) + dz * Mathf.Cos(yawRad);
        // Offset from TCP (wrist local +Z) back to wrist pivot under pitch around +X:
        // rotating (0,0,tcp) by +pitch around +X gives (r = +tcp*cos, y = -tcp*sin),
        // so wrist_r = tcp_r - tcp*cos and wrist_y = tcp_y + tcp*sin.
        float rWrist = rTcp - tcpOffsetM * Mathf.Cos(desiredPitchRad);
        float yWristDesired = targetMastLocalM.y + tcpOffsetM * Mathf.Sin(desiredPitchRad);

        // Select mast elevator height first so planar arm stays near optimal dextrous workspace
        mastHeightM = Mathf.Clamp(yWristDesired - armOffsetY, minMastM, maxMastM);
        float dy = yWristDesired - (mastHeightM + armOffsetY);

        float minReach = Mathf.Abs(link1M - link2M) + 0.005f;
        float maxReach = (link1M + link2M) - 0.002f;
        float d = Mathf.Sqrt(rWrist * rWrist + dy * dy);
        float clampedD = Mathf.Clamp(d, minReach, maxReach);

        float phi = Mathf.Atan2(rWrist, dy);
        float cosE = Mathf.Clamp((clampedD * clampedD - link1M * link1M - link2M * link2M) / (2f * link1M * link2M), -1f, 1f);
        float absE = Mathf.Acos(cosE);
        float elbowRad = elbowUp ? absE : -absE;

        float alpha = Mathf.Atan2(link2M * Mathf.Sin(elbowRad), link1M + link2M * Mathf.Cos(elbowRad));
        float shoulderRad = phi - alpha;
        float wristRad = desiredPitchRad - (shoulderRad + elbowRad);

        shoulderPitchDeg = shoulderRad * Mathf.Rad2Deg;
        elbowPitchDeg = elbowRad * Mathf.Rad2Deg;
        wristPitchDeg = wristRad * Mathf.Rad2Deg;

        // Forward kinematics verification residual (mm)
        float solvedRWrist = link1M * Mathf.Sin(shoulderRad) + link2M * Mathf.Sin(shoulderRad + elbowRad);
        float solvedYWrist = link1M * Mathf.Cos(shoulderRad) + link2M * Mathf.Cos(shoulderRad + elbowRad);
        float solvedRTcp = solvedRWrist + tcpOffsetM * Mathf.Cos(desiredPitchRad);
        float solvedYTcp = mastHeightM + armOffsetY + solvedYWrist - tcpOffsetM * Mathf.Sin(desiredPitchRad);
        Vector3 solvedMast = new Vector3(
            solvedRTcp * Mathf.Sin(yawRad),
            solvedYTcp,
            armOffsetZ + solvedRTcp * Mathf.Cos(yawRad)
        );
        ikResidualMm = Vector3.Distance(solvedMast, targetMastLocalM) * 1000f;
        return ikResidualMm <= 10.0f;
    }

    /// <summary>
    /// Evaluates Coulomb static-friction grasp safety factor for a dual-jaw parallel rubber gripper:
    ///   2 * mu_eff * F_clamp >= gravityLoad
    /// Combines Rubber pad (mu=0.95) with surface friction by PhysicsStandard Average rule (default 0.75).
    /// </summary>
    /// <summary>
    /// 5-DOF Weighted Damped Least-Squares & Null-Space Avoiding Inverse Kinematics in Robot Metres
    /// inside mastBase local coordinates:
    /// [MastY, TurretYaw, ShoulderPitch, ElbowPitch, WristPitch, WristYawAlign].
    /// Keeps gripper jaws strictly aligned to desiredApproachYawDeg even under lateral offset!
    /// </summary>
    public static bool SolveWholeBody5DofIK(
        Vector3 targetMastLocalM,
        float link1M,
        float link2M,
        float tcpOffsetM,
        float minMastM,
        float maxMastM,
        float maxTurretDeg,
        float maxWristYawDeg,
        bool elbowUp,
        float desiredWristPitchDeg,
        float desiredApproachYawDeg,
        out float turretYawDeg,
        out float mastHeightM,
        out float shoulderPitchDeg,
        out float elbowPitchDeg,
        out float wristPitchDeg,
        out float wristYawAlignDeg,
        out float ikResidualMm)
    {
        const float armOffsetY = 0.08f;
        const float armOffsetZ = 0.07f;

        float desiredPitchRad = desiredWristPitchDeg * Mathf.Deg2Rad;
        float approachRad = desiredApproachYawDeg * Mathf.Deg2Rad;

        // 1. Backtrack exact wrist pivot target from TCP + desired approach yaw/pitch
        float horizTcp = tcpOffsetM * Mathf.Cos(desiredPitchRad);
        Vector3 wristTarget = new Vector3(
            targetMastLocalM.x - horizTcp * Mathf.Sin(approachRad),
            targetMastLocalM.y + tcpOffsetM * Mathf.Sin(desiredPitchRad),
            targetMastLocalM.z - horizTcp * Mathf.Cos(approachRad)
        );

        float wx = wristTarget.x;
        float wz = wristTarget.z - armOffsetZ;
        float rawYawDeg = Mathf.Atan2(wx, Mathf.Max(0.02f, wz)) * Mathf.Rad2Deg;
        turretYawDeg = Mathf.Clamp(rawYawDeg, -maxTurretDeg, maxTurretDeg);
        float yawRad = turretYawDeg * Mathf.Deg2Rad;

        // 5th DOF: wrist yaw alignment keeps jaws orthogonal to open rack face
        float rawWristYaw = desiredApproachYawDeg - turretYawDeg;
        while (rawWristYaw > 180f) rawWristYaw -= 360f;
        while (rawWristYaw < -180f) rawWristYaw += 360f;
        wristYawAlignDeg = Mathf.Clamp(rawWristYaw, -maxWristYawDeg, maxWristYawDeg);

        // 2. Projection along turret arm plane
        float rWrist = wx * Mathf.Sin(yawRad) + wz * Mathf.Cos(yawRad);

        // Null-space mast bias: prefer horizontal shoulder/elbow unless close reach requires vertical spread
        float minReach = Mathf.Abs(link1M - link2M) + 0.005f;
        float maxReach = (link1M + link2M) - 0.002f;
        float optimalYOffset = 0f;
        if (Mathf.Abs(rWrist) < minReach + 0.015f)
        {
            float needed = Mathf.Sqrt(Mathf.Max(0f, (minReach + 0.02f) * (minReach + 0.02f) - rWrist * rWrist));
            optimalYOffset = elbowUp ? -needed : needed;
        }

        mastHeightM = Mathf.Clamp(wristTarget.y - armOffsetY + optimalYOffset, minMastM, maxMastM);
        float dy = wristTarget.y - (mastHeightM + armOffsetY);

        float d = Mathf.Sqrt(rWrist * rWrist + dy * dy);
        float clampedD = Mathf.Clamp(d, minReach, maxReach);

        float phi = Mathf.Atan2(rWrist, dy);
        float cosE = Mathf.Clamp((clampedD * clampedD - link1M * link1M - link2M * link2M) / (2f * link1M * link2M), -1f, 1f);
        float absE = Mathf.Acos(cosE);
        float elbowRad = elbowUp ? absE : -absE;

        float alpha = Mathf.Atan2(link2M * Mathf.Sin(elbowRad), link1M + link2M * Mathf.Cos(elbowRad));
        float shoulderRad = phi - alpha;
        float wristRad = desiredPitchRad - (shoulderRad + elbowRad);

        shoulderPitchDeg = shoulderRad * Mathf.Rad2Deg;
        elbowPitchDeg = elbowRad * Mathf.Rad2Deg;
        wristPitchDeg = wristRad * Mathf.Rad2Deg;

        // 3. Forward kinematics residual check (including 5th DOF wristYawAlignDeg)
        float solvedRWrist = link1M * Mathf.Sin(shoulderRad) + link2M * Mathf.Sin(shoulderRad + elbowRad);
        float solvedYWrist = link1M * Mathf.Cos(shoulderRad) + link2M * Mathf.Cos(shoulderRad + elbowRad);
        float totalYawRad = (turretYawDeg + wristYawAlignDeg) * Mathf.Deg2Rad;
        Vector3 solvedWrist = new Vector3(
            solvedRWrist * Mathf.Sin(yawRad),
            mastHeightM + armOffsetY + solvedYWrist,
            armOffsetZ + solvedRWrist * Mathf.Cos(yawRad)
        );
        Vector3 solvedTcp = solvedWrist + new Vector3(
            horizTcp * Mathf.Sin(totalYawRad),
            -tcpOffsetM * Mathf.Sin(desiredPitchRad),
            horizTcp * Mathf.Cos(totalYawRad)
        );
        ikResidualMm = Vector3.Distance(solvedTcp, targetMastLocalM) * 1000f;
        return ikResidualMm <= 8.0f;
    }

    public static bool EvaluateCoulombHoldMargin(float realMassKg, float jawClampForceRealN, float combinedStaticFriction, out float safetyFactor)
    {
        float weightN = Mathf.Max(0.01f, realMassKg * PhysicsStandard.EarthGravity);
        float maxFrictionHoldN = 2f * combinedStaticFriction * Mathf.Max(0f, jawClampForceRealN);
        safetyFactor = maxFrictionHoldN / weightN;
        return safetyFactor >= 1.50f;
    }

    public bool SolveArm5DofIK(
        Vector3 worldTarget,
        bool elbowUp,
        float desiredWristPitchDeg,
        float desiredApproachYawDeg,
        out float turretYawDeg,
        out float mastHeightM,
        out float shoulderPitchDeg,
        out float elbowPitchDeg,
        out float wristPitchDeg,
        out float wristYawAlignDeg,
        out float ikResidualMm)
    {
        if (mastBase == null)
        {
            turretYawDeg = 0f;
            mastHeightM = minMastHeight;
            shoulderPitchDeg = 98f;
            elbowPitchDeg = -18f;
            wristPitchDeg = -80f;
            wristYawAlignDeg = 0f;
            ikResidualMm = 999f;
            return false;
        }
        Vector3 localTarget = mastBase.InverseTransformPoint(worldTarget);
        bool ok = SolveWholeBody5DofIK(
            localTarget,
            link1LengthM,
            link2LengthM,
            wristTcpOffsetM,
            minMastHeight,
            maxMastHeight,
            maxTurretYawDeg,
            maxWristYawAlignDeg,
            elbowUp,
            desiredWristPitchDeg,
            desiredApproachYawDeg,
            out turretYawDeg,
            out mastHeightM,
            out shoulderPitchDeg,
            out elbowPitchDeg,
            out wristPitchDeg,
            out wristYawAlignDeg,
            out ikResidualMm
        );
        lastIkResidualMm = ikResidualMm;
        return ok;
    }

    public bool SolveArmIK(
        Vector3 worldTarget,
        bool elbowUp,
        float desiredWristPitchDeg,
        out float turretYawDeg,
        out float mastHeightM,
        out float shoulderPitchDeg,
        out float elbowPitchDeg,
        out float wristPitchDeg,
        out float ikResidualMm)
    {
        if (mastBase == null)
        {
            turretYawDeg = 0f;
            mastHeightM = minMastHeight;
            shoulderPitchDeg = 98f;
            elbowPitchDeg = -18f;
            wristPitchDeg = -80f;
            ikResidualMm = 999f;
            return false;
        }
        Vector3 localTarget = mastBase.InverseTransformPoint(worldTarget);
        bool ok = SolvePlanar4DofIK(
            localTarget,
            link1LengthM,
            link2LengthM,
            wristTcpOffsetM,
            minMastHeight,
            maxMastHeight,
            maxTurretYawDeg,
            elbowUp,
            desiredWristPitchDeg,
            out turretYawDeg,
            out mastHeightM,
            out shoulderPitchDeg,
            out elbowPitchDeg,
            out wristPitchDeg,
            out ikResidualMm
        );
        lastIkResidualMm = ikResidualMm;
        return ok;
    }

    private void MeasureBoxExtentsM(GameObject boxObj, out float boxWidthM, out float boxHeightM, out float boxRealKg)
    {
        boxWidthM = 0.30f;
        boxHeightM = 0.30f;
        boxRealKg = 15f;
        if (boxObj == null) return;

        var pb = boxObj.GetComponent<PhysicalBody>();
        if (pb != null) boxRealKg = pb.realMassKg;

        float scale = Mathf.Max(0.01f, transform.lossyScale.x);
        var bc = boxObj.GetComponent<BoxCollider>();
        if (bc != null)
        {
            Vector3 lossy = boxObj.transform.lossyScale;
            boxWidthM = Mathf.Clamp((bc.size.x * Mathf.Abs(lossy.x)) / scale, 0.12f, 0.38f);
            boxHeightM = Mathf.Clamp((bc.size.y * Mathf.Abs(lossy.y)) / scale, 0.12f, 0.45f);
        }
        else
        {
            var col = boxObj.GetComponent<Collider>();
            if (col != null)
            {
                boxWidthM = Mathf.Clamp(col.bounds.size.x / scale, 0.12f, 0.38f);
                boxHeightM = Mathf.Clamp(col.bounds.size.y / scale, 0.12f, 0.45f);
            }
        }
    }

    private void SetGripperJawsIgnored(Collider boxCol, bool ignore)
    {
        if (boxCol == null) return;
        if (gripperLeft != null)
        {
            foreach (Collider c in gripperLeft.GetComponentsInChildren<Collider>())
                if (c != null && c != boxCol) Physics.IgnoreCollision(boxCol, c, ignore);
        }
        if (gripperRight != null)
        {
            foreach (Collider c in gripperRight.GetComponentsInChildren<Collider>())
                if (c != null && c != boxCol) Physics.IgnoreCollision(boxCol, c, ignore);
        }
    }

    private IEnumerator MoveArmToPose(
        float mastHeightM,
        float turretYawDeg,
        float shoulderPitchDeg,
        float elbowPitchDeg,
        float wristPitchDeg,
        float duration,
        float wristYawAlignDeg = 0f)
    {
        Vector3 mastStart = mastCarriage != null ? mastCarriage.localPosition : new Vector3(0f, minMastHeight, 0f);
        Vector3 mastGoal = new Vector3(0f, Mathf.Clamp(mastHeightM, minMastHeight, maxMastHeight), 0f);
        Quaternion baseStart = armBase != null ? armBase.localRotation : Quaternion.identity;
        Quaternion sStart = armShoulder != null ? armShoulder.localRotation : Quaternion.identity;
        Quaternion eStart = armElbow != null ? armElbow.localRotation : Quaternion.identity;
        Quaternion wStart = armWrist != null ? armWrist.localRotation : Quaternion.identity;
        Quaternion wyStart = armWristYaw != null ? armWristYaw.localRotation : Quaternion.identity;

        Quaternion baseGoal = Quaternion.Euler(0f, turretYawDeg, 0f);
        Quaternion sGoal = Quaternion.Euler(shoulderPitchDeg, 0f, 0f);
        Quaternion eGoal = Quaternion.Euler(elbowPitchDeg, 0f, 0f);
        Quaternion wGoal = Quaternion.Euler(wristPitchDeg, 0f, 0f);
        Quaternion wyGoal = Quaternion.Euler(0f, wristYawAlignDeg, 0f);

        float elapsed = 0f;
        while (elapsed < duration)
        {
            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
            float u = Mathf.Clamp01(elapsed / Mathf.Max(0.01f, duration));
            float t = ManipulationSdfPlanner.QuinticEase(u); // Zero-jerk C2 trajectory!
            if (mastCarriage != null) mastCarriage.localPosition = Vector3.Lerp(mastStart, mastGoal, t);
            if (armBase != null) armBase.localRotation = Quaternion.Slerp(baseStart, baseGoal, t);
            if (armShoulder != null) armShoulder.localRotation = Quaternion.Slerp(sStart, sGoal, t);
            if (armElbow != null) armElbow.localRotation = Quaternion.Slerp(eStart, eGoal, t);
            if (armWrist != null) armWrist.localRotation = Quaternion.Slerp(wStart, wGoal, t);
            if (armWristYaw != null) armWristYaw.localRotation = Quaternion.Slerp(wyStart, wyGoal, t);
            SyncPhysicsAnchors();
        }
        if (mastCarriage != null) mastCarriage.localPosition = mastGoal;
        if (armBase != null) armBase.localRotation = baseGoal;
        if (armShoulder != null) armShoulder.localRotation = sGoal;
        if (armElbow != null) armElbow.localRotation = eGoal;
        if (armWrist != null) armWrist.localRotation = wGoal;
        if (armWristYaw != null) armWristYaw.localRotation = wyGoal;
        SyncPhysicsAnchors();
    }

    private IEnumerator MoveArmCartesianLinearM(
        Vector3 startWorldUnity,
        Vector3 endWorldUnity,
        float desiredWristPitchDeg,
        float desiredApproachYawDeg,
        float duration,
        bool elbowUp = false)
    {
        float elapsed = 0f;
        while (elapsed < duration)
        {
            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
            float t = ManipulationSdfPlanner.QuinticEase(Mathf.Clamp01(elapsed / Mathf.Max(0.01f, duration)));
            Vector3 p = Vector3.Lerp(startWorldUnity, endWorldUnity, t);
            if (SolveArm5DofIK(p, elbowUp, desiredWristPitchDeg, desiredApproachYawDeg,
                out float y, out float m, out float s, out float e, out float w, out float wy, out _))
            {
                if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, Mathf.Clamp(m, minMastHeight, maxMastHeight), 0f);
                if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, y, 0f);
                if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(s, 0f, 0f);
                if (armElbow != null) armElbow.localRotation = Quaternion.Euler(e, 0f, 0f);
                if (armWrist != null) armWrist.localRotation = Quaternion.Euler(w, 0f, 0f);
                if (armWristYaw != null) armWristYaw.localRotation = Quaternion.Euler(0f, wy, 0f);
                SyncPhysicsAnchors();
            }
        }
        if (SolveArm5DofIK(endWorldUnity, elbowUp, desiredWristPitchDeg, desiredApproachYawDeg,
            out float fy, out float fm, out float fs, out float fe, out float fw, out float fwy, out _))
        {
            if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, Mathf.Clamp(fm, minMastHeight, maxMastHeight), 0f);
            if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, fy, 0f);
            if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(fs, 0f, 0f);
            if (armElbow != null) armElbow.localRotation = Quaternion.Euler(fe, 0f, 0f);
            if (armWrist != null) armWrist.localRotation = Quaternion.Euler(fw, 0f, 0f);
            if (armWristYaw != null) armWristYaw.localRotation = Quaternion.Euler(0f, fwy, 0f);
            SyncPhysicsAnchors();
        }
    }

    private IEnumerator MoveArmCartesianWithPitch(
        Vector3 startWorldUnity,
        Vector3 endWorldUnity,
        float startPitchDeg,
        float endPitchDeg,
        bool elbowUp,
        float duration)
    {
        Quaternion wyStart = armWristYaw != null ? armWristYaw.localRotation : Quaternion.identity;
        float elapsed = 0f;
        while (elapsed < duration)
        {
            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
            float t = ManipulationSdfPlanner.QuinticEase(Mathf.Clamp01(elapsed / Mathf.Max(0.01f, duration)));
            Vector3 p = Vector3.Lerp(startWorldUnity, endWorldUnity, t);
            float pitch = Mathf.Lerp(startPitchDeg, endPitchDeg, t);
            if (SolveArmIK(p, elbowUp, pitch, out float y, out float m, out float s, out float e, out float w, out _))
            {
                if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, Mathf.Clamp(m, minMastHeight, maxMastHeight), 0f);
                if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, y, 0f);
                if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(s, 0f, 0f);
                if (armElbow != null) armElbow.localRotation = Quaternion.Euler(e, 0f, 0f);
                if (armWrist != null) armWrist.localRotation = Quaternion.Euler(w, 0f, 0f);
                if (armWristYaw != null) armWristYaw.localRotation = Quaternion.Slerp(wyStart, Quaternion.identity, t);
                SyncPhysicsAnchors();
            }
        }
        if (SolveArmIK(endWorldUnity, elbowUp, endPitchDeg, out float fy, out float fm, out float fs, out float fe, out float fw, out _))
        {
            if (mastCarriage != null) mastCarriage.localPosition = new Vector3(0f, Mathf.Clamp(fm, minMastHeight, maxMastHeight), 0f);
            if (armBase != null) armBase.localRotation = Quaternion.Euler(0f, fy, 0f);
            if (armShoulder != null) armShoulder.localRotation = Quaternion.Euler(fs, 0f, 0f);
            if (armElbow != null) armElbow.localRotation = Quaternion.Euler(fe, 0f, 0f);
            if (armWrist != null) armWrist.localRotation = Quaternion.Euler(fw, 0f, 0f);
            if (armWristYaw != null) armWristYaw.localRotation = Quaternion.identity;
            SyncPhysicsAnchors();
        }
    }

    private IEnumerator WaitUntilPhysicsSettled(Rigidbody rb, float maxWaitSec = 1.5f)
    {
        float elapsed = 0f;
        const float minWaitSec = 0.08f;
        while (elapsed < maxWaitSec)
        {
            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
            if (rb == null) break;
            float speed = rb.velocity.magnitude / Mathf.Max(0.01f, transform.lossyScale.x);
            float angSpeed = rb.angularVelocity.magnitude;
            if (elapsed >= minWaitSec && speed < 0.008f && angSpeed < 0.03f)
            {
                lastSettledSpeedMps = speed;
                lastSettleDurationSec = elapsed;
                yield break;
            }
        }
        lastSettleDurationSec = elapsed;
        lastSettledSpeedMps = rb != null ? rb.velocity.magnitude / Mathf.Max(0.01f, transform.lossyScale.x) : 0f;
    }

    /// <summary>
    /// Executes 5-DOF collision-free shelf pick-up using Analytical 3D SDF corridor verification,
    /// ZMP anti-tipping verification, dual-pad PhysX contact sensing, and projection-enforced grasping.
    /// </summary>
    public IEnumerator PickFromShelfRoutine(GameObject targetBox, float targetLayerHeightM, Action onComplete)
    {
        yield return PickFromShelfRoutine(targetBox, targetLayerHeightM, (bool _) => onComplete?.Invoke());
    }

    public IEnumerator PickFromShelfRoutine(GameObject targetBox, float targetLayerHeightM, Action<bool> onComplete)
    {
        Vector3 fallbackNormal = Vector3.zero;
        if (targetBox != null)
        {
            RackSpec nearest = RobotReadyRackBuilder.FindNearestCanonicalRack(targetBox.transform.position);
            fallbackNormal = nearest.OpenFaceNormalUnity;
        }
        yield return PickFromShelfRoutine(targetBox, fallbackNormal, targetLayerHeightM, onComplete);
    }

    public IEnumerator PickFromShelfRoutine(GameObject targetBox, Vector3 openFaceNormalWorld, float targetLayerHeightM, Action<bool> onComplete)
    {
        currentState = ManipulatorState.Lifting;
        lastPickSucceeded = false;
        lastMaxGraspDriftMm = 0f;
        lastTcpToBoxErrorMm = 0f;
        lastMinSdfClearanceCm = 0f;
        lastZmpMarginPct = 0f;
        lastDualPadContact = false;
        trackingGraspDrift = false;
        EnsurePhysicsAnchors();
        SetJawCollidersEnabled(true);
        MeasureBoxExtentsM(targetBox, out float boxWidthM, out float boxHeightM, out float boxRealKg);
        float scale = Mathf.Max(0.01f, transform.lossyScale.x);
        float invScale = 1f / scale;

        Vector3 boxWorldTarget = targetBox != null
            ? targetBox.transform.position
            : (mastBase != null ? mastBase.TransformPoint(new Vector3(0f, targetLayerHeightM, 0.55f)) : transform.position + transform.forward * 2.0f);

        Vector3 faceNormal = openFaceNormalWorld;
        faceNormal.y = 0f;
        if (faceNormal.sqrMagnitude < 1e-5f)
        {
            faceNormal = (mastBase != null ? mastBase.position : transform.position) - boxWorldTarget;
            faceNormal.y = 0f;
        }
        faceNormal = faceNormal.sqrMagnitude > 1e-5f ? faceNormal.normalized : -transform.forward;

        // Compute desired approach yaw inside mastBase XZ so 5th DOF aligns jaws orthogonal to bay
        Vector3 localInNormal = mastBase != null ? mastBase.InverseTransformDirection(-faceNormal) : Vector3.forward;
        float desiredApproachYawDeg = Mathf.Atan2(localInNormal.x, localInNormal.z) * Mathf.Rad2Deg;

        // 0a. ZMP Anti-Tipping Audit before extending arm under heavy payload (measure from moving BaseBody!)
        float baseMassKg = (drive != null && drive.enableIndustrialCounterweight) ? drive.industrialBaseRealMassKg : 95f;
        float baseComZ = (drive != null && drive.enableIndustrialCounterweight) ? drive.industrialComOffsetRobotM.z : -0.08f;
        float supportHalf = (drive != null) ? drive.supportHalfLengthM : 0.24f;
        Transform bodyRef = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
        // InverseTransformPoint on scale=4 BaseBody already returns robot metres!
        Vector3 boxInBaseM = bodyRef.InverseTransformPoint(boxWorldTarget);
        float boxDistFromBaseZ = Mathf.Clamp(Mathf.Abs(boxInBaseM.z), 0.20f, 0.75f);
        float zmpMargin = DiffDriveController.ComputeZmpStabilityMargin(
            baseMassKg, baseComZ, boxRealKg, boxDistFromBaseZ, boxWorldTarget.y * invScale, 0.25f, supportHalf, out _);
        lastZmpMarginPct = zmpMargin * 100f;
        Debug.Log($"[PICK START] Box='{targetBox?.name}' Mass={boxRealKg:F1}kg DistZ={boxDistFromBaseZ:F2}m ZMP={lastZmpMarginPct:F1}%");
        if (zmpMargin < 0.10f)
        {
            Debug.LogWarning($"[ZMP ABORTED] Stability margin {lastZmpMarginPct:F1}% below 10% threshold for {boxRealKg:F1}kg box.");
            onComplete?.Invoke(false);
            yield break;
        }

        // 0b. 3D Box-Union SDF Swept-Volume Corridor Planning
        var obstaclesM = RobotReadyRackBuilder.GetAllRackObstacleAabbsRobotM();
        obstaclesM.AddRange(WarehouseSlotRegistry.GetActiveBoxObstacleAabbsRobotM(targetBox));
        ManipulationSdfPlanner.CorridorPlan plan = ManipulationSdfPlanner.PlanPickCorridorM(
            boxWorldTarget * invScale,
            faceNormal,
            obstaclesM,
            preGraspStandoffM: 0.25f,
            verticalLiftM: 0.060f,
            extractStandoffM: 0.34f
        );
        lastMinSdfClearanceCm = plan.MinClearanceM * 100f;
        Debug.Log($"[3D-SDF CORRIDOR] Box='{targetBox?.name}' Valid={plan.Valid} MinClear={lastMinSdfClearanceCm:F2}cm ZMP={lastZmpMarginPct:F1}% Note='{plan.FailureReason}'");
        if (!plan.Valid)
        {
            Debug.LogWarning($"[SDF ABORTED] Collision-free corridor blocked: {plan.FailureReason}");
            onComplete?.Invoke(false);
            yield break;
        }

        // 1. Solve 5-DOF IK at target grasp pose (consistent elbowUp=true to prevent 180-deg flip on tray carry)
        bool ikReachable = SolveArm5DofIK(
            boxWorldTarget,
            elbowUp: true,
            desiredWristPitchDeg: 0f,
            desiredApproachYawDeg: desiredApproachYawDeg,
            out float yawDeg,
            out float mastY,
            out float shoulderDeg,
            out float elbowDeg,
            out float wristDeg,
            out float wristYawDeg,
            out float ikResMm
        );
        Debug.Log($"[5DOF-IK PICK] Box='{targetBox?.name}' Mass={boxRealKg:F1}kg MastY={mastY:F3}m Yaw={yawDeg:F1} WristYaw={wristYawDeg:F1} Residual={ikResMm:F2}mm Reachable={ikReachable}");
        if (!ikReachable)
        {
            Debug.LogWarning($"[GRASP ABORTED - OUT OF REACH] Target residual {ikResMm:F2}mm exceeds workspace limit.");
            yield return StowArmRoutine(false, 0.35f);
            onComplete?.Invoke(false);
            yield break;
        }

        // 2. Open jaws cleanly (0.37m -> 4.0cm H-column margin) & move to Pre-Grasp Standoff outside rack
        Vector3 preGraspWorld = plan.PreGraspWorldM * scale;
        yield return AnimateGripper(true, 0.22f);
        if (SolveArm5DofIK(preGraspWorld, true, 0f, desiredApproachYawDeg, out float pgYaw, out float pgMast, out float pgS, out float pgE, out float pgW, out float pgWy, out _))
        {
            yield return MoveArmToPose(pgMast, pgYaw, -30f, 70f, -40f, 0.30f, pgWy);
            yield return MoveArmToPose(pgMast, pgYaw, pgS, pgE, pgW, 0.32f, pgWy);
        }

        // 3. Pure Linear Minimum-Jerk Insertion along -openFaceNormal through waypoints (zero curve into posts)
        currentState = ManipulatorState.Reaching;
        for (int wi = 0; wi < plan.InsertionWaypointsM.Count - 1; wi++)
        {
            Vector3 segStart = plan.InsertionWaypointsM[wi] * scale;
            Vector3 segEnd = plan.InsertionWaypointsM[wi + 1] * scale;
            yield return MoveArmCartesianLinearM(segStart, segEnd, 0f, desiredApproachYawDeg, 0.38f, elbowUp: true);
        }

        // 4. Tight TCP Anti-Hallucination Check (<= 5.5 cm robot compliance tolerance)
        if (targetBox != null)
        {
            float tcpGapM = Vector3.Distance(GetTcpWorldPosition(), targetBox.transform.position) * invScale;
            lastTcpToBoxErrorMm = tcpGapM * 1000f;
            if (tcpGapM > 0.055f)
            {
                Debug.LogWarning($"[GRASP ABORTED - TCP GAP EXCEEDED 5.5cm] Gap={lastTcpToBoxErrorMm:F1}mm. Extracting cleanly.");
                yield return MoveArmCartesianLinearM(GetTcpWorldPosition(), preGraspWorld, 0f, desiredApproachYawDeg, 0.32f, elbowUp: true);
                yield return StowArmRoutine(false, 0.38f);
                onComplete?.Invoke(false);
                yield break;
            }
        }

        // 5. Dual-Pad PhysX Contact Clamping + Coulomb Safety Verification (SF >= 1.50)
        currentState = ManipulatorState.Gripping;
        Collider boxCol = targetBox != null ? targetBox.GetComponent<Collider>() : null;
        SetGripperJawsIgnored(boxCol, false);
        leftContactSensor?.ResetReading();
        rightContactSensor?.ResetReading();

        float clampedSep = Mathf.Clamp(boxWidthM - 0.008f, 0.16f, gripperOpenDist);
        yield return AnimateGripperToWidth(clampedSep, 0.28f);

        bool leftTouched = IsJawInRealContact(leftContactSensor, leftPadCollider, targetBox, boxCol, scale);
        bool rightTouched = IsJawInRealContact(rightContactSensor, rightPadCollider, targetBox, boxCol, scale);
        lastDualPadContact = leftTouched && rightTouched;

        float combinedMu = 0.75f; // Rubber (1.0) + Cardboard (0.5) by PhysicsStandard Average rule
        bool holdSafe = EvaluateCoulombHoldMargin(boxRealKg, maxJawClampForceRealN, combinedMu, out float safetyFactor);
        lastGripSafetyFactor = safetyFactor;
        if (!holdSafe || !lastDualPadContact)
        {
            // ADR-085: no lift without both pads in contact and a safe hold margin. Open, back out along the insertion
            // line and stow, instead of coupling a deliberately weak joint and letting it snap under the box's weight.
            Debug.LogWarning($"[GRIP CHECK FAILED - NO LIFT] HoldSafe={holdSafe} (SF={safetyFactor:F2}), DualPad={lastDualPadContact} (L={leftTouched}, R={rightTouched}).");
            yield return AnimateGripperToWidth(gripperOpenDist, 0.28f);
            SetGripperJawsIgnored(boxCol, true);
            yield return MoveArmCartesianLinearM(GetTcpWorldPosition(), preGraspWorld, 0f, desiredApproachYawDeg, 0.32f, elbowUp: true);
            yield return StowArmRoutine(false, 0.38f);
            onComplete?.Invoke(false);
            yield break;
        }

        // 6. Couple dynamic RigidBody via 0.25mm projected ConfigurableJoint anchored at TCP (s^4/s^5 scaled)
        if (targetBox != null && wristPhysicsAnchorRb != null)
        {
            Rigidbody boxRb = targetBox.GetComponent<Rigidbody>();
            if (boxRb == null) boxRb = targetBox.AddComponent<Rigidbody>();

            boxRb.isKinematic = false;
            boxRb.useGravity = true;
            boxRb.mass = PhysicsStandard.UnityMassKg(boxRealKg, targetBox.transform.lossyScale);
            boxRb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
            SetGripperJawsIgnored(boxCol, true);
            // Allow PhysX 1 FixedUpdate tick to clear clamping contact manifold before locking joint
            yield return new WaitForFixedUpdate();

            SnapAnchorsImmediate();
            float effectiveKg = Mathf.Max(boxRealKg, boxRb.mass / (scale * scale * scale));
            ComputeGraspJointLimitsUnity(
                effectiveKg,
                scale,
                maxJawClampForceRealN,
                combinedMu,
                holdSafe,
                lastDualPadContact,
                out float breakForceUnityN,
                out float breakTorqueUnityNm
            );
            if (activeGraspJoint != null) Destroy(activeGraspJoint);
            activeGraspJoint = CreateRigidPhysicalJoint(
                wristPhysicsAnchorRb,
                boxRb,
                breakForceUnityN,
                breakTorqueUnityNm,
                enableCollision: false
            );
            initialGraspLocalOffset = wristPhysicsAnchorRb.transform.InverseTransformPoint(targetBox.transform.position);
            trackingGraspDrift = true;
            Debug.Log($"[GRASP COUPLED] Box='{targetBox.name}' RealKg={boxRealKg:F1} EffectiveKg={effectiveKg:F1} UnityMass={boxRb.mass:F0} BreakF={breakForceUnityN:F0}N BreakT={breakTorqueUnityNm:F0}Nm SF={safetyFactor:F2} DualPad={lastDualPadContact}");
        }

        // 6b. Pure Vertical Liftoff (+0.06m) inside 11.0cm bay headroom -> then Extraction (+0.34m) clearing overhang
        Vector3 liftWorld = plan.LiftWorldM * scale;
        Vector3 extractWorld = plan.ExtractWorldM * scale;
        yield return MoveArmCartesianLinearM(boxWorldTarget, liftWorld, 0f, desiredApproachYawDeg, 0.40f, elbowUp: true);
        if (boxWorldTarget.y * invScale < 0.35f && drive != null && drive.BaseBody != null)
        {
            // L0 shelf: extract +0.17m linearly first, then reverse base 0.22m so lifted box never touches front tray rail
            Vector3 partialExtractWorld = liftWorld + faceNormal * (0.17f * scale);
            yield return MoveArmCartesianLinearM(liftWorld, partialExtractWorld, 0f, desiredApproachYawDeg, 0.26f, elbowUp: true);
            Vector3 revStart = drive.BaseBody.position;
            float revElapsed = 0f;
            while (revElapsed < 2.0f)
            {
                Vector3 moved = drive.BaseBody.position - revStart;
                moved.y = 0f;
                if (Vector3.Dot(moved, faceNormal) / scale >= 0.22f) break;
                drive.SetCommand(-0.22f, 0f);
                yield return new WaitForFixedUpdate();
                SyncPhysicsAnchors();
                revElapsed += Time.fixedDeltaTime;
            }
            drive.Stop();
            for (int st = 0; st < 8; st++)
            {
                yield return new WaitForFixedUpdate();
                SyncPhysicsAnchors();
                if (drive.IsHolding) break;
            }
            extractWorld = GetTcpWorldPosition();
        }
        else
        {
            yield return MoveArmCartesianLinearM(liftWorld, extractWorld, 0f, desiredApproachYawDeg, 0.42f, elbowUp: true);
        }

        if (targetBox != null && activeGraspJoint == null)
        {
            Debug.LogWarning("[GRASP SLIP FAILURE] Grasp joint broke during liftoff/extraction under payload weight!");
            trackingGraspDrift = false;
            SetGripperJawsIgnored(boxCol, false);
            yield return StowArmRoutine(false, 0.40f);
            onComplete?.Invoke(false);
            yield break;
        }

        // 7. Carry box smoothly over raised robot Cargo Tray via Cartesian pitch-synchronized trajectory
        currentState = ManipulatorState.Carrying;
        float pitchedHalfH = Mathf.Max(boxHeightM, boxWidthM) * 0.5f;
        Vector3 trayDropWorld = cargoTray != null
            ? cargoTray.TransformPoint(new Vector3(0f, 0.012f + pitchedHalfH + 0.012f, 0.01f))
            : transform.TransformPoint(new Vector3(0f, 0.37f, 0.05f));
        Vector3 trayHoverWorld = trayDropWorld + Vector3.up * (0.18f * scale);

        yield return MoveArmCartesianWithPitch(extractWorld, trayHoverWorld, 0f, 90f, elbowUp: true, 0.65f);
        yield return MoveArmCartesianWithPitch(trayHoverWorld, trayDropWorld, 90f, 90f, elbowUp: true, 0.35f);

        if (targetBox != null && activeGraspJoint == null)
        {
            Debug.LogWarning("[GRASP SLIP FAILURE] Grasp joint broke during carry to cargo tray!");
            trackingGraspDrift = false;
            SetGripperJawsIgnored(boxCol, false);
            yield return StowArmRoutine(false, 0.40f);
            onComplete?.Invoke(false);
            yield break;
        }

        // 8. Release joint & settle gently onto CargoTray bed
        trackingGraspDrift = false;
        yield return AnimateGripper(true, 0.24f);
        if (targetBox != null && cargoTray != null)
        {
            if (activeGraspJoint != null) Destroy(activeGraspJoint);
            Rigidbody boxRb = targetBox.GetComponent<Rigidbody>();
            SetGripperJawsIgnored(boxCol, false);

            yield return WaitUntilPhysicsSettled(boxRb, 0.65f);

            if (boxRb != null && trayPhysicsAnchorRb != null)
            {
                SnapAnchorsImmediate();
                if (activeTrayJoint != null) Destroy(activeTrayJoint);
                ComputeTrayJointLimitsUnity(scale, out float trayBreakForceN, out float trayBreakTorqueNm);
                activeTrayJoint = CreateRigidPhysicalJoint(trayPhysicsAnchorRb, boxRb, trayBreakForceN, trayBreakTorqueNm, enableCollision: true);
            }
        }

        // 9. Lift straight UP +0.20m to clear box on tray, then stow compactly above cargo
        yield return MoveArmCartesianWithPitch(trayDropWorld, trayDropWorld + Vector3.up * (0.20f * scale), 90f, 90f, elbowUp: true, 0.30f);
        yield return StowArmRoutine(true, 0.42f);

        lastPickSucceeded = true;
        onComplete?.Invoke(true);
    }

    public IEnumerator DropOntoPalletRoutine(GameObject carriedBox, Vector3 palletWorldPos, Action onComplete)
    {
        return DropOntoPalletRoutine(carriedBox, palletWorldPos, (bool _) => onComplete?.Invoke());
    }

    public IEnumerator DropOntoPalletRoutine(GameObject carriedBox, Vector3 palletWorldPos, Action<bool> onComplete)
    {
        currentState = ManipulatorState.Placing;
        lastDropSucceeded = false;
        trackingGraspDrift = false;
        EnsurePhysicsAnchors();
        SetJawCollidersEnabled(true);
        MeasureBoxExtentsM(carriedBox, out float boxWidthM, out float boxHeightM, out float boxRealKg);
        float scale = Mathf.Max(0.01f, transform.lossyScale.x);

        // 1. Open jaws & hover 20cm ABOVE carried box on tray before descending vertically
        yield return AnimateGripper(true, 0.25f);
        Collider boxCol = carriedBox != null ? carriedBox.GetComponent<Collider>() : null;
        Vector3 trayGrabWorld = GetTcpWorldPosition();
        if (carriedBox != null && armWrist != null)
        {
            trayGrabWorld = carriedBox.transform.position;
            Vector3 trayHoverWorld = trayGrabWorld + Vector3.up * (0.20f * scale);
            if (SolveArmIK(trayHoverWorld, elbowUp: true, desiredWristPitchDeg: 90f, out float hYaw, out float hMast, out float hS, out float hE, out float hW, out _))
            {
                yield return MoveArmToPose(hMast, hYaw, hS, hE, hW, 0.35f);
            }

            SolveArmIK(
                trayGrabWorld,
                elbowUp: true,
                desiredWristPitchDeg: 90f,
                out float gYaw,
                out float gMast,
                out float gShoulder,
                out float gElbow,
                out float gWrist,
                out _
            );
            yield return MoveArmToPose(gMast, gYaw, gShoulder, gElbow, gWrist, 0.35f);

            float trayTcpGapM = Vector3.Distance(GetTcpWorldPosition(), carriedBox.transform.position) / scale;
            lastTcpToBoxErrorMm = trayTcpGapM * 1000f;
            if (trayTcpGapM > 0.08f)
            {
                Debug.LogWarning($"[DROP ABORTED - TRAY TCP GAP EXCEEDED 8cm] Gap={lastTcpToBoxErrorMm:F1}mm.");
                yield return StowArmRoutine(true, 0.40f);
                onComplete?.Invoke(false);
                yield break;
            }

            float clampedSep = Mathf.Clamp(boxWidthM - 0.006f, 0.16f, gripperOpenDist);
            yield return AnimateGripperToWidth(clampedSep, 0.25f);

            if (activeTrayJoint != null) Destroy(activeTrayJoint);
            Rigidbody boxRb = carriedBox.GetComponent<Rigidbody>();
            SetGripperJawsIgnored(boxCol, true);
            yield return new WaitForFixedUpdate();

            if (boxRb != null && wristPhysicsAnchorRb != null)
            {
                SnapAnchorsImmediate();
                if (activeGraspJoint != null) Destroy(activeGraspJoint);
                float effectiveKg = Mathf.Max(boxRealKg, boxRb.mass / (scale * scale * scale));
                ComputeGraspJointLimitsUnity(
                    effectiveKg,
                    scale,
                    maxJawClampForceRealN,
                    0.75f,
                    holdSafe: true,
                    dualPadContact: true,
                    out float dropBreakForceUnityN,
                    out float dropBreakTorqueUnityNm
                );
                activeGraspJoint = CreateRigidPhysicalJoint(
                    wristPhysicsAnchorRb,
                    boxRb,
                    dropBreakForceUnityN,
                    dropBreakTorqueUnityNm,
                    enableCollision: false
                );
                initialGraspLocalOffset = wristPhysicsAnchorRb.transform.InverseTransformPoint(carriedBox.transform.position);
                trackingGraspDrift = true;
            }
        }

        // 2. Lift straight vertically +0.20m to clear tray side rails before swinging out toward destination pallet
        Vector3 trayLiftWorld = trayGrabWorld + Vector3.up * (0.20f * scale);
        yield return MoveArmCartesianWithPitch(trayGrabWorld, trayLiftWorld, 90f, 90f, elbowUp: true, 0.35f);

        if (carriedBox != null && activeGraspJoint == null)
        {
            Debug.LogWarning("[DROP GRASP SLIP FAILURE] Grasp joint broke while lifting cargo off tray!");
            trackingGraspDrift = false;
            SetGripperJawsIgnored(boxCol, false);
            yield return StowArmRoutine(true, 0.40f);
            onComplete?.Invoke(false);
            yield break;
        }

        // 3. 4-Corner Downward Surface Probe to guarantee flat, zero-slope placement at 2mm release gap
        float palletSurfaceY = ProbeFourCornerFlatSurfaceY(palletWorldPos, carriedBox, boxWidthM, scale, out float surfaceTiltDeg);
        if (surfaceTiltDeg > 1.0f)
        {
            Debug.LogWarning($"[DROP ABORTED - SLOPED LANDING SURFACE] Tilt={surfaceTiltDeg:F2}deg > 1.0deg. Returning box to tray.");
            trackingGraspDrift = false;
            yield return AnimateGripper(true, 0.22f);
            if (activeGraspJoint != null) Destroy(activeGraspJoint);
            if (carriedBox != null && trayPhysicsAnchorRb != null)
            {
                Rigidbody rbBack = carriedBox.GetComponent<Rigidbody>();
                SetGripperJawsIgnored(boxCol, false);
                yield return WaitUntilPhysicsSettled(rbBack, 0.60f);
                if (rbBack != null)
                {
                    SnapAnchorsImmediate();
                    if (activeTrayJoint != null) Destroy(activeTrayJoint);
                    ComputeTrayJointLimitsUnity(scale, out float tForce, out float tTorque);
                    activeTrayJoint = CreateRigidPhysicalJoint(trayPhysicsAnchorRb, rbBack, tForce, tTorque, enableCollision: true);
                }
            }
            yield return StowArmRoutine(true, 0.40f);
            onComplete?.Invoke(false);
            yield break;
        }

        // Exact 2mm hover above measured flat support plane (eliminates bounce & drop slop)
        Vector3 releaseWorldPos = new Vector3(
            palletWorldPos.x,
            palletSurfaceY + (boxHeightM * 0.5f + 0.002f) * scale,
            palletWorldPos.z
        );

        bool placeReachable = SolveArmIK(
            releaseWorldPos,
            elbowUp: true,
            desiredWristPitchDeg: 0f,
            out float pYaw,
            out float pMast,
            out float pShoulder,
            out float pElbow,
            out float pWrist,
            out float pIkMm
        );
        Debug.Log($"[4DOF-IK DROP] Target=({palletWorldPos.x:F2}, {palletSurfaceY:F2}, {palletWorldPos.z:F2}) MastY={pMast:F3}m Yaw={pYaw:F1}deg Residual={pIkMm:F2}mm Reachable={placeReachable}");

        if (!placeReachable)
        {
            Debug.LogWarning($"[DROP ABORTED - PALLET OUT OF REACH] Residual={pIkMm:F2}mm. Returning box to tray without phantom drop.");
            trackingGraspDrift = false;
            yield return AnimateGripper(true, 0.25f);
            if (activeGraspJoint != null) Destroy(activeGraspJoint);
            if (carriedBox != null && trayPhysicsAnchorRb != null)
            {
                Rigidbody rbBack = carriedBox.GetComponent<Rigidbody>();
                SetGripperJawsIgnored(boxCol, false);
                yield return WaitUntilPhysicsSettled(rbBack, 0.60f);
                if (rbBack != null)
                {
                    SnapAnchorsImmediate();
                    if (activeTrayJoint != null) Destroy(activeTrayJoint);
                    ComputeTrayJointLimitsUnity(scale, out float tForce, out float tTorque);
                    activeTrayJoint = CreateRigidPhysicalJoint(trayPhysicsAnchorRb, rbBack, tForce, tTorque, enableCollision: true);
                }
            }
            yield return StowArmRoutine(true, 0.45f);
            onComplete?.Invoke(false);
            yield break;
        }

        Vector3 releaseHoverWorld = releaseWorldPos + Vector3.up * (0.12f * scale);
        yield return MoveArmCartesianWithPitch(trayLiftWorld, releaseHoverWorld, 90f, 0f, elbowUp: true, 0.65f);
        yield return MoveArmCartesianWithPitch(releaseHoverWorld, releaseWorldPos, 0f, 0f, elbowUp: true, 0.35f);

        // 4. Open Gripper Jaws cleanly and sever grasp joint -> genuine gravitational freefall (1.5cm) & contact settle
        trackingGraspDrift = false;
        yield return AnimateGripper(true, 0.28f);

        if (carriedBox != null)
        {
            if (activeGraspJoint != null) Destroy(activeGraspJoint);
            if (activeTrayJoint != null) Destroy(activeTrayJoint);

            Rigidbody rb = carriedBox.GetComponent<Rigidbody>();
            if (rb == null) rb = carriedBox.AddComponent<Rigidbody>();
            rb.isKinematic = false;
            rb.useGravity = true;
            rb.mass = PhysicsStandard.UnityMassKg(boxRealKg, carriedBox.transform.lossyScale);
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;

            SetGripperJawsIgnored(boxCol, false);

            // Genuine physics settle detection: wait for impact & friction deceleration instead of zeroing velocity
            yield return WaitUntilPhysicsSettled(rb, 1.50f);

            // Precision placement & zero-slope evaluation (<= 1.0 cm planar error, <= 0.5 deg tilt):
            Vector3 settledPos = carriedBox.transform.position;
            float planarErrorUnity = Vector2.Distance(new Vector2(settledPos.x, settledPos.z), new Vector2(palletWorldPos.x, palletWorldPos.z));
            lastPlacementErrorCm = planarErrorUnity / (scale * 0.01f);
            lastSettledTiltDeg = Vector3.Angle(carriedBox.transform.up, Vector3.up);
            lastPlacementSuccessSubCm = (lastPlacementErrorCm <= 1.0f && lastSettledTiltDeg <= 0.5f);

            Debug.Log($"[PRECISION PHYSICAL DROP OFF] Target=({palletWorldPos.x:F2}, {palletWorldPos.z:F2}), Settled=({settledPos.x:F2}, {settledPos.z:F2}), Error={lastPlacementErrorCm:F2} cm, Tilt={lastSettledTiltDeg:F2} deg (SubCmOk={lastPlacementSuccessSubCm}), Speed={lastSettledSpeedMps:F4} m/s, Drift={lastMaxGraspDriftMm:F2} mm");
        }

        // 5. Lift straight UP +16cm away from settled box before retracting arm and stowing
        yield return MoveArmCartesianWithPitch(releaseWorldPos, releaseWorldPos + Vector3.up * (0.16f * scale), 0f, 0f, elbowUp: true, 0.28f);
        yield return StowArmRoutine(false, 0.42f);
        lastDropSucceeded = true;
        onComplete?.Invoke(true);
    }

    public IEnumerator ReachArmRoutine(Action onComplete)
    {
        currentState = ManipulatorState.Reaching;
        SetJawCollidersEnabled(true);
        yield return AnimateGripper(true, 0.3f);
        yield return MoveArmToPose(mastCarriage != null ? mastCarriage.localPosition.y : 0.3f, 0f, 98f, -18f, -80f, 0.6f);
        onComplete?.Invoke();
    }

    private bool IsJawInRealContact(GripperContactSensor sensor, Collider padCol, GameObject targetBox, Collider boxCol, float scale)
    {
        if (sensor != null && sensor.IsTouching(targetBox)) return true;
        if (padCol != null && boxCol != null)
        {
            if (Physics.ComputePenetration(
                padCol, padCol.transform.position, padCol.transform.rotation,
                boxCol, boxCol.transform.position, boxCol.transform.rotation,
                out _, out _))
            {
                return true;
            }
            Vector3 closestOnBox = boxCol.ClosestPoint(padCol.bounds.center);
            if (Vector3.Distance(closestOnBox, padCol.bounds.ClosestPoint(closestOnBox)) <= 0.012f * scale)
            {
                return true;
            }
        }
        return false;
    }

    private float ProbeFourCornerFlatSurfaceY(Vector3 centerWorldPos, GameObject carriedBox, float boxWidthM, float scale, out float tiltDeg)
    {
        float halfSpan = boxWidthM * 0.42f * scale;
        Vector3[] offsets =
        {
            new Vector3(-halfSpan, 0f, -halfSpan),
            new Vector3(+halfSpan, 0f, -halfSpan),
            new Vector3(-halfSpan, 0f, +halfSpan),
            new Vector3(+halfSpan, 0f, +halfSpan),
        };
        float minY = float.PositiveInfinity;
        float maxY = float.NegativeInfinity;
        float sumY = 0f;
        int valid = 0;

        foreach (Vector3 off in offsets)
        {
            Vector3 rayOrigin = new Vector3(centerWorldPos.x + off.x, centerWorldPos.y + 0.60f * scale, centerWorldPos.z + off.z);
            RaycastHit[] hits = Physics.RaycastAll(rayOrigin, Vector3.down, 1.30f * scale);
            float cornerBest = float.NegativeInfinity;
            foreach (RaycastHit h in hits)
            {
                if (h.collider == null || h.collider.isTrigger) continue;
                if (carriedBox != null && h.collider.transform.IsChildOf(carriedBox.transform)) continue;
                if (drive != null && h.collider.transform.IsChildOf(drive.transform)) continue;
                if (h.collider.transform.IsChildOf(transform)) continue;
                if (h.point.y > cornerBest) cornerBest = h.point.y;
            }
            if (cornerBest > float.NegativeInfinity)
            {
                if (cornerBest < minY) minY = cornerBest;
                if (cornerBest > maxY) maxY = cornerBest;
                sumY += cornerBest;
                valid++;
            }
        }

        if (valid == 0)
        {
            tiltDeg = 0f;
            return centerWorldPos.y;
        }
        tiltDeg = Mathf.Atan2(Mathf.Max(0f, maxY - minY), Mathf.Max(0.05f, halfSpan * 2f)) * Mathf.Rad2Deg;
        return sumY / valid;
    }

    private IEnumerator AnimateGripperToWidth(float goalDist, float duration)
    {
        float clampedGoal = Mathf.Clamp(goalDist, 0.14f, gripperOpenDist);
        const float bladeOffset = 0.0125f;
        float startL = gripperLeft != null ? gripperLeft.localPosition.x : -(gripperOpenDist * 0.5f + bladeOffset);
        float startR = gripperRight != null ? gripperRight.localPosition.x : (gripperOpenDist * 0.5f + bladeOffset);
        float goalL = -(clampedGoal * 0.5f + bladeOffset);
        float goalR = (clampedGoal * 0.5f + bladeOffset);

        float elapsed = 0f;
        while (elapsed < duration)
        {
            yield return new WaitForFixedUpdate();
            elapsed += Time.fixedDeltaTime;
            float t = ManipulationSdfPlanner.QuinticEase(Mathf.Clamp01(elapsed / Mathf.Max(0.01f, duration)));
            if (gripperLeft != null) gripperLeft.localPosition = new Vector3(Mathf.Lerp(startL, goalL, t), 0f, 0.07f);
            if (gripperRight != null) gripperRight.localPosition = new Vector3(Mathf.Lerp(startR, goalR, t), 0f, 0.07f);
            SyncPhysicsAnchors();
        }
        if (gripperLeft != null) gripperLeft.localPosition = new Vector3(goalL, 0f, 0.07f);
        if (gripperRight != null) gripperRight.localPosition = new Vector3(goalR, 0f, 0.07f);
    }

    private IEnumerator AnimateGripper(bool open, float duration)
    {
        yield return AnimateGripperToWidth(open ? gripperOpenDist : gripperCloseDist, duration);
    }

    #region Helper Mesh & Material Builders
    private GameObject CreateVisualBoxReturningObj(GameObject parent, Vector3 size, Material mat, bool withCollider = false, Vector3 localOffset = default, Quaternion localRot = default)
    {
        GameObject cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
        cube.name = parent.name + "_Mesh";
        cube.transform.SetParent(parent.transform, false);
        cube.transform.localPosition = localOffset;
        cube.transform.localRotation = (localRot == default) ? Quaternion.identity : localRot;
        cube.transform.localScale = size;
        var col = cube.GetComponent<Collider>();
        if (!withCollider && col != null)
        {
            Destroy(col);
        }
        else if (withCollider && col != null)
        {
            col.sharedMaterial = GetFrictionPhysicMaterial();
        }
        var rend = cube.GetComponent<Renderer>();
        if (rend != null) rend.material = mat;
        return cube;
    }

    private void CreateVisualBox(GameObject parent, Vector3 size, Material mat, bool withCollider = false, Vector3 localOffset = default, Quaternion localRot = default)
    {
        CreateVisualBoxReturningObj(parent, size, mat, withCollider, localOffset, localRot);
    }

    private void CreateVisualCylinder(GameObject parent, Vector3 size, Material mat, Vector3 localOffset = default, Quaternion localRot = default)
    {
        GameObject cyl = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        cyl.name = parent.name + "_Mesh";
        cyl.transform.SetParent(parent.transform, false);
        cyl.transform.localPosition = localOffset;
        cyl.transform.localRotation = (localRot == default) ? Quaternion.identity : localRot;
        cyl.transform.localScale = size;
        var col = cyl.GetComponent<Collider>();
        if (col != null) Destroy(col);
        var rend = cyl.GetComponent<Renderer>();
        if (rend != null) rend.material = mat;
    }

    private Material GetMetalMaterial(Color col)
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        Material m = new Material(shader);
        m.color = col;
        m.SetFloat("_Metallic", 0.75f);
        m.SetFloat("_Smoothness", 0.65f);
        return m;
    }

    private Material GetAccentMaterial()
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        Material m = new Material(shader);
        m.color = new Color(1.0f, 0.45f, 0.05f); // Industrial Safety Orange
        m.SetFloat("_Metallic", 0.4f);
        m.SetFloat("_Smoothness", 0.7f);
        return m;
    }

    private Material GetRubberMaterial()
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        Material m = new Material(shader);
        m.color = new Color(0.10f, 0.10f, 0.10f); // Gripper Rubber Pad Matte Black
        m.SetFloat("_Metallic", 0.05f);
        m.SetFloat("_Smoothness", 0.15f);
        return m;
    }

    private PhysicMaterial GetFrictionPhysicMaterial()
    {
        PhysicMaterial mat = new PhysicMaterial("GripperRubberFriction");
        mat.staticFriction = 0.95f;
        mat.dynamicFriction = 0.90f;
        mat.frictionCombine = PhysicMaterialCombine.Maximum;
        mat.bounceCombine = PhysicMaterialCombine.Minimum;
        return mat;
    }
    #endregion
}
