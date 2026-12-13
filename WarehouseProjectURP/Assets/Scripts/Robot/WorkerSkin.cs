using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// ADR-088: the teammate's worker body (HumanoidWorker.AssembleHumanoidModel, branch Hieunewwarehouse 06e437d) worn by
/// our capsule workers: hi-vis vest in the class colour of ADR-070, reflective bands, hard hat, trousers, boots, and arms
/// and legs that swing with the worker's measured speed (his gait).
///
/// The parts are a MeshFilter and a MeshRenderer each, never a Collider: the lidar (LaserScanner casts against
/// colliders), the contacts (/sim/collision) and /map (WarehouseMapPublisher) see the capsule exactly as before. The
/// capsule's own renderer is switched off; the class marker of WorkerLook stays above the head.
///
/// The body is his model scaled uniformly so its top is the capsule's top: a scenario worker's capsule is centred
/// 1 Unity unit above the floor and scaled (w, 2, w), so it shows from the floor up to 3 units; his model is 2.05 units
/// tall, so the scale is 1.46 and his shoulders (0.38 units from the centre line) end 0.139 robot metres from the
/// centre, inside the 0.15 m capsule.
/// </summary>
[DisallowMultipleComponent]
public class WorkerSkin : MonoBehaviour
{
    public const string RootName = "WorkerSkin";
    /// <summary>His model's height in Unity units at scale 1 (floor to the top of the hard hat).</summary>
    public const float ModelHeightU = 2.05f;
    /// <summary>A primitive capsule's half height in its own units.</summary>
    private const float CapsuleHalfHeight = 1f;

    [Tooltip("Unity units per robot metre.")]
    public float worldScale = 4f;

    private Transform torso, armLeft, armRight, legLeft, legRight;
    private Vector3 lastPosition;
    private bool hasLast;
    private float speedMps;
    private float gaitPhase;

    // One mesh per primitive and one material per colour, shared by every worker of every reset (a material per worker
    // would leak one per reset: materials are not destroyed with their GameObject).
    private static readonly Dictionary<PrimitiveType, Mesh> Meshes = new Dictionary<PrimitiveType, Mesh>();
    private static readonly Dictionary<Color, Material> Materials = new Dictionary<Color, Material>();

    public static readonly Color StripeColor = new Color(0.92f, 0.94f, 0.96f);
    public static readonly Color HelmetColor = new Color(1.0f, 0.82f, 0.05f);
    public static readonly Color SkinColor = new Color(0.94f, 0.78f, 0.65f);
    public static readonly Color PantsColor = new Color(0.12f, 0.18f, 0.28f);
    public static readonly Color BootsColor = new Color(0.12f, 0.12f, 0.14f);
    public static readonly Color GlovesColor = new Color(0.25f, 0.25f, 0.25f);

    /// <summary>
    /// Puts the body on <paramref name="worker"/> (a primitive capsule, scaled about y only and turned about y only),
    /// replacing an older one, and switches the capsule's renderer off. <paramref name="centreHeightU"/>: the height of
    /// the capsule's centre above the floor in Unity units (1 for every scenario worker and the avatar); it is passed in
    /// because the avatar is built before it is placed.
    /// </summary>
    public static WorkerSkin Attach(GameObject worker, Color vest, float worldScale, float centreHeightU)
    {
        if (worker == null) return null;
        Transform old = worker.transform.Find(RootName);
        if (old != null)
        {
            old.name = RootName + "_old";
            Remove(old.gameObject);
        }

        Vector3 ps = worker.transform.lossyScale;
        float sx = Mathf.Max(Mathf.Abs(ps.x), 1e-4f), sy = Mathf.Max(Mathf.Abs(ps.y), 1e-4f), sz = Mathf.Max(Mathf.Abs(ps.z), 1e-4f);
        float top = centreHeightU + CapsuleHalfHeight * sy;    // the capsule's top above the floor
        float k = ScaleFor(top);

        var root = new GameObject(RootName);
        root.transform.SetParent(worker.transform, false);
        root.transform.localPosition = new Vector3(0f, -centreHeightU / sy, 0f);   // the floor
        root.transform.localRotation = Quaternion.identity;
        root.transform.localScale = new Vector3(k / sx, k / sy, k / sz);            // uniform k in the world
        var skin = root.AddComponent<WorkerSkin>();
        skin.worldScale = worldScale;
        skin.Build(vest);

        Renderer body = worker.GetComponent<Renderer>();
        if (body != null) body.enabled = false;
        return skin;
    }

    /// <summary>The uniform scale that makes his model <paramref name="topU"/> Unity units tall.</summary>
    public static float ScaleFor(float topU)
    {
        return Mathf.Max(0.1f, topU / ModelHeightU);
    }

    private void Build(Color vest)
    {
        Material matVest = MaterialOf(vest);
        Material matStripe = MaterialOf(StripeColor);
        Material matHelmet = MaterialOf(HelmetColor);
        Material matSkin = MaterialOf(SkinColor);
        Material matPants = MaterialOf(PantsColor);
        Material matBoots = MaterialOf(BootsColor);
        Material matGloves = MaterialOf(GlovesColor);

        // His model, part for part (positions and sizes in his units, the root at the floor, facing +Z)
        torso = Node("Torso", transform, new Vector3(0f, 0.95f, 0f));
        Part(torso, PrimitiveType.Cube, new Vector3(0.52f, 0.58f, 0.30f), new Vector3(0f, 0.30f, 0f), matVest);
        Part(torso, PrimitiveType.Cube, new Vector3(0.53f, 0.06f, 0.31f), new Vector3(0f, 0.36f, 0f), matStripe);
        Part(torso, PrimitiveType.Cube, new Vector3(0.53f, 0.06f, 0.31f), new Vector3(0f, 0.18f, 0f), matStripe);

        Transform head = Node("Head", torso, new Vector3(0f, 0.68f, 0f));
        Part(head, PrimitiveType.Sphere, new Vector3(0.24f, 0.26f, 0.24f), Vector3.zero, matSkin);
        Part(head, PrimitiveType.Sphere, new Vector3(0.28f, 0.18f, 0.30f), new Vector3(0f, 0.10f, 0f), matHelmet);
        Part(head, PrimitiveType.Cube, new Vector3(0.32f, 0.03f, 0.34f), new Vector3(0f, 0.04f, 0.03f), matHelmet);

        armLeft = Node("Arm_Left", torso, new Vector3(-0.32f, 0.54f, 0f));
        Part(armLeft, PrimitiveType.Cylinder, new Vector3(0.12f, 0.28f, 0.12f), new Vector3(0f, -0.28f, 0f), matVest);
        Part(armLeft, PrimitiveType.Sphere, new Vector3(0.12f, 0.12f, 0.12f), new Vector3(0f, -0.58f, 0f), matGloves);
        armRight = Node("Arm_Right", torso, new Vector3(0.32f, 0.54f, 0f));
        Part(armRight, PrimitiveType.Cylinder, new Vector3(0.12f, 0.28f, 0.12f), new Vector3(0f, -0.28f, 0f), matVest);
        Part(armRight, PrimitiveType.Sphere, new Vector3(0.12f, 0.12f, 0.12f), new Vector3(0f, -0.58f, 0f), matGloves);

        legLeft = Node("Leg_Left", transform, new Vector3(-0.15f, 0.90f, 0f));
        Part(legLeft, PrimitiveType.Cylinder, new Vector3(0.16f, 0.42f, 0.16f), new Vector3(0f, -0.42f, 0f), matPants);
        Part(legLeft, PrimitiveType.Cube, new Vector3(0.16f, 0.14f, 0.26f), new Vector3(0f, -0.84f, 0.05f), matBoots);
        legRight = Node("Leg_Right", transform, new Vector3(0.15f, 0.90f, 0f));
        Part(legRight, PrimitiveType.Cylinder, new Vector3(0.16f, 0.42f, 0.16f), new Vector3(0f, -0.42f, 0f), matPants);
        Part(legRight, PrimitiveType.Cube, new Vector3(0.16f, 0.14f, 0.26f), new Vector3(0f, -0.84f, 0.05f), matBoots);
    }

    private static Transform Node(string name, Transform parent, Vector3 localPos)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.transform.localPosition = localPos;
        return go.transform;
    }

    private static void Part(Transform parent, PrimitiveType type, Vector3 scale, Vector3 localPos, Material mat)
    {
        var go = new GameObject(parent.name + "_" + type);
        go.transform.SetParent(parent, false);
        go.transform.localPosition = localPos;
        go.transform.localScale = scale;
        go.AddComponent<MeshFilter>().sharedMesh = MeshOf(type);
        var r = go.AddComponent<MeshRenderer>();
        if (mat != null) r.sharedMaterial = mat;
    }

    /// <summary>The built-in mesh of a primitive, taken once from a temporary primitive whose collider is switched off
    /// at once (as WorkerLook does with its marker), so no physics query ever sees it.</summary>
    private static Mesh MeshOf(PrimitiveType type)
    {
        Mesh mesh;
        if (Meshes.TryGetValue(type, out mesh) && mesh != null) return mesh;
        GameObject tmp = GameObject.CreatePrimitive(type);
        Collider c = tmp.GetComponent<Collider>();
        if (c != null) c.enabled = false;
        tmp.SetActive(false);
        mesh = tmp.GetComponent<MeshFilter>().sharedMesh;
        Remove(tmp);
        Meshes[type] = mesh;
        return mesh;
    }

    /// <summary>Destroy in Play, DestroyImmediate in edit mode (EditMode tests), where Destroy is refused.</summary>
    private static void Remove(Object o)
    {
        if (Application.isPlaying) Destroy(o);
        else DestroyImmediate(o);
    }

    private static Material MaterialOf(Color color)
    {
        Material mat;
        if (Materials.TryGetValue(color, out mat) && mat != null) return mat;
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        if (shader == null) return null;
        mat = new Material(shader) { color = color, name = "WorkerSkin_" + ColorUtility.ToHtmlStringRGB(color) };
        Materials[color] = mat;
        return mat;
    }

    /// <summary>His gait: the step frequency in rad/s at a walking speed in robot m/s (4.2 at 0.6 m/s, within 0.4-1.8 of it).</summary>
    public static float GaitFrequency(float speedMps)
    {
        return 4.2f * Mathf.Clamp(speedMps / 0.6f, 0.4f, 1.8f);
    }

    void OnEnable()
    {
        hasLast = false;   // a worker switched on somewhere new did not walk there
    }

    void LateUpdate()
    {
        float dt = Time.deltaTime;
        if (dt <= 0f || transform.parent == null) return;
        Vector3 p = transform.parent.position;
        if (hasLast)
        {
            Vector3 d = p - lastPosition;
            d.y = 0f;
            float v = d.magnitude / Mathf.Max(worldScale, 1e-4f) / dt;
            speedMps = Mathf.Lerp(speedMps, v, Mathf.Clamp01(10f * dt));   // smooths frame-to-frame jitter
        }
        lastPosition = p;
        hasLast = true;
        Animate(dt);
    }

    private void Animate(float dt)
    {
        if (speedMps < 0.0125f)   // his 0.05 Unity units/s: standing, the limbs come back to rest
        {
            float k = Mathf.Clamp01(8f * dt);
            if (armLeft != null) armLeft.localRotation = Quaternion.Slerp(armLeft.localRotation, Quaternion.identity, k);
            if (armRight != null) armRight.localRotation = Quaternion.Slerp(armRight.localRotation, Quaternion.identity, k);
            if (legLeft != null) legLeft.localRotation = Quaternion.Slerp(legLeft.localRotation, Quaternion.identity, k);
            if (legRight != null) legRight.localRotation = Quaternion.Slerp(legRight.localRotation, Quaternion.identity, k);
            return;
        }
        gaitPhase += dt * GaitFrequency(speedMps);
        float s = Mathf.Sin(gaitPhase);
        if (armLeft != null) armLeft.localRotation = Quaternion.Euler(26f * s, 0f, 0f);
        if (armRight != null) armRight.localRotation = Quaternion.Euler(-26f * s, 0f, 0f);
        if (legLeft != null) legLeft.localRotation = Quaternion.Euler(-22f * s, 0f, 0f);
        if (legRight != null) legRight.localRotation = Quaternion.Euler(22f * s, 0f, 0f);
        if (torso != null) torso.localPosition = new Vector3(0f, 0.95f + 0.03f * Mathf.Abs(s), 0f);   // step bounce
    }
}
