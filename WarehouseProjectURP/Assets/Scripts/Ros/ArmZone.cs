using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// ADR-088: the zone around the working arm (operations scene only). While the ManipulatorCarrier on the same robot
/// works (IsManipulating: from the docking until the box is stowed or placed), a red ring of radius radiusM is drawn on
/// the floor round the robot's centre, and reacting workers who see it wait at its edge (NpcMover, KeepOutZone).
///
/// Radius 1.0 m: the arm reaches 0.29 + 0.25 + 0.22 = 0.76 m from its shoulder and the mast sits 0.16 m behind the
/// robot's centre, at most 0.92 m, rounded up. A marked warning zone, not a protective field: the arm's stopping time
/// and a safety sensor are not modelled. The ring has no collider: lidar, contacts and /map are unchanged.
///
/// ScenarioLoader adds it at Play only to a robot that carries a ManipulatorCarrier, so the benchmark scene has none.
/// </summary>
[DisallowMultipleComponent]
public class ArmZone : MonoBehaviour
{
    [Tooltip("Zone radius round the robot's centre, robot metres.")]
    public float radiusM = 1.0f;
    [Tooltip("Width of the ring drawn on the floor, robot metres.")]
    public float ringWidthM = 0.04f;
    public Color ringColor = new Color(0.90f, 0.10f, 0.10f);

    private ManipulatorCarrier carrier;
    private DiffDriveController drive;
    private GameObject ring;
    private float builtRadiusM = -1f;

    /// <summary>The arm is working and the zone is on.</summary>
    public bool Active { get { return isActiveAndEnabled && carrier != null && carrier.IsManipulating; } }

    /// <summary>The zone radius while the arm works, 0 otherwise (what the workers ask).</summary>
    public float ActiveRadiusM { get { return Active ? radiusM : 0f; } }

    void Awake()
    {
        carrier = GetComponent<ManipulatorCarrier>();
        drive = GetComponent<DiffDriveController>();
    }

    void LateUpdate()
    {
        bool on = Active;
        if (ring == null || !Mathf.Approximately(builtRadiusM, radiusM)) BuildRing();
        if (ring.activeSelf != on) ring.SetActive(on);
        if (!on) return;
        Transform body = (drive != null && drive.BaseBody != null) ? drive.BaseBody : transform;
        ring.transform.position = new Vector3(body.position.x, 0.02f, body.position.z);
    }

    void OnDisable()
    {
        if (ring != null) ring.SetActive(false);
    }

    void OnDestroy()
    {
        if (ring != null) Destroy(ring);
    }

    /// <summary>A flat annulus on the floor (a root object: the robot's scale and turn do not apply).</summary>
    private void BuildRing()
    {
        if (ring != null) Destroy(ring);
        float scale = PhysicsStandard.WorldScale;
        float outer = Mathf.Max(0.01f, radiusM) * scale;
        float inner = Mathf.Max(0f, radiusM - ringWidthM) * scale;
        const int n = 72;
        var v = new List<Vector3>(2 * n);
        var t = new List<int>(6 * n);
        for (int i = 0; i < n; i++)
        {
            float a = 2f * Mathf.PI * i / n;
            float c = Mathf.Cos(a), s = Mathf.Sin(a);
            v.Add(new Vector3(outer * c, 0f, outer * s));
            v.Add(new Vector3(inner * c, 0f, inner * s));
        }
        for (int i = 0; i < n; i++)
        {
            int o0 = 2 * i, i0 = o0 + 1, o1 = (2 * i + 2) % (2 * n), i1 = o1 + 1;
            t.Add(o0); t.Add(i0); t.Add(o1);   // clockwise seen from above: faces up in Unity
            t.Add(o1); t.Add(i0); t.Add(i1);
        }
        var mesh = new Mesh { name = "ArmZoneRing" };
        mesh.SetVertices(v);
        mesh.SetTriangles(t, 0);
        mesh.RecalculateNormals();
        mesh.RecalculateBounds();

        ring = new GameObject("ArmZoneRing");
        ring.AddComponent<MeshFilter>().sharedMesh = mesh;
        var r = ring.AddComponent<MeshRenderer>();
        Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Unlit/Color") ?? Shader.Find("Standard");
        if (shader != null) r.sharedMaterial = new Material(shader) { color = ringColor, name = "ArmZoneRing" };
        r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        ring.SetActive(false);
        builtRadiusM = radiusM;
    }
}
