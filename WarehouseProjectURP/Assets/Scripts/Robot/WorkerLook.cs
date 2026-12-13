using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// ADR-070: a worker's class is visible in Unity. Each class has its own colour and its own marker above the head, so
/// the class reads in a video and also for a viewer who cannot tell the colours apart (the shape alone is enough):
///
///   reactive      bluish green  #009E73  circle (flat disc)
///   distracted    orange        #E69F00  triangle (flat prism, pointing where the worker walks)
///   non-reactive  reddish purple #CC79A7 square (flat plate)
///   human         blue          #0072B2  diamond (a square turned 45 degrees), the human-driven worker of ADR-071
///
/// The colours are four of the eight of Okabe and Ito's colour-universal-design palette. The marker has no collider, so
/// the lidar, the contact log and the map are unchanged; it sits above the capsule, far above the scan plane.
/// </summary>
public static class WorkerLook
{
    public enum Shape { Circle, Triangle, Square, Diamond, None }

    public const string MarkerName = "ClassMarker";

    public static readonly Color ReactiveColor = Rgb(0x00, 0x9E, 0x73);
    public static readonly Color DistractedColor = Rgb(0xE6, 0x9F, 0x00);
    public static readonly Color NonReactiveColor = Rgb(0xCC, 0x79, 0xA7);
    public static readonly Color HumanColor = Rgb(0x00, 0x72, 0xB2);
    public static readonly Color UnknownColor = new Color(0.6f, 0.6f, 0.6f);

    /// <summary>The colour of a class ("reactive", "distracted", "non-reactive", "human"); grey for anything else.</summary>
    public static Color ColorOf(string workerClass)
    {
        switch (workerClass)
        {
            case "reactive": return ReactiveColor;
            case "distracted": return DistractedColor;
            case "non-reactive": return NonReactiveColor;
            case "human": return HumanColor;
            default: return UnknownColor;
        }
    }

    /// <summary>The marker shape of a class; None (no marker) for an unknown class.</summary>
    public static Shape ShapeOf(string workerClass)
    {
        switch (workerClass)
        {
            case "reactive": return Shape.Circle;
            case "distracted": return Shape.Triangle;
            case "non-reactive": return Shape.Square;
            case "human": return Shape.Diamond;
            default: return Shape.None;
        }
    }

    // One material per class and one triangle mesh, shared by every worker of every reset (a new material per worker
    // would leak one per reset: materials are not destroyed with their GameObject).
    private static readonly Dictionary<string, Material> Materials = new Dictionary<string, Material>();
    private static Mesh triangleMesh;

    /// <summary>
    /// Colours <paramref name="worker"/> (the capsule) by class and puts the class marker above it, replacing an older
    /// marker. Call it once the class is known (after NpcMover.InitReactive).
    /// </summary>
    public static void Apply(GameObject worker, string workerClass)
    {
        if (worker == null) return;
        Material mat = MaterialOf(workerClass);
        Renderer body = worker.GetComponent<Renderer>();
        if (body != null && mat != null) body.sharedMaterial = mat;

        Transform old = worker.transform.Find(MarkerName);
        if (old != null) Object.Destroy(old.gameObject);
        Shape shape = ShapeOf(workerClass);
        if (shape == Shape.None) return;

        GameObject marker = MakeMarker(shape);
        marker.name = MarkerName;
        Collider c = marker.GetComponent<Collider>();
        if (c != null)
        {
            c.enabled = false;   // gone at once for the physics, destroyed at the end of the frame
            Object.Destroy(c);
        }
        Renderer r = marker.GetComponent<Renderer>();
        if (r != null && mat != null) r.sharedMaterial = mat;

        // Sizes in world units, turned into the parent's local units (the capsule is scaled (w, 2, w), turned about y only).
        Vector3 ps = worker.transform.lossyScale;
        float width = Mathf.Max(ps.x, 0.01f);
        float size = Mathf.Max(1.8f * width, 1.2f);       // wider than the body, readable from the overhead camera
        float thick = 0.15f;
        float top = 1f * ps.y;                            // capsule top above its centre (primitive half height 1)
        marker.transform.SetParent(worker.transform, false);
        marker.transform.localPosition = new Vector3(0f, (top + 0.35f) / Mathf.Max(ps.y, 0.01f), 0f);
        marker.transform.localRotation = shape == Shape.Diamond ? Quaternion.Euler(0f, 45f, 0f) : Quaternion.identity;
        float sx = size / width, sz = size / Mathf.Max(ps.z, 0.01f), sy = thick / Mathf.Max(ps.y, 0.01f);
        if (shape == Shape.Circle) sy *= 0.5f;            // the cylinder primitive is 2 units tall
        marker.transform.localScale = new Vector3(sx, sy, sz);
    }

    private static GameObject MakeMarker(Shape shape)
    {
        switch (shape)
        {
            case Shape.Circle: return GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            case Shape.Triangle:
            {
                var go = new GameObject();
                go.AddComponent<MeshFilter>().sharedMesh = TriangleMesh();
                go.AddComponent<MeshRenderer>();
                return go;
            }
            default: return GameObject.CreatePrimitive(PrimitiveType.Cube);   // square, diamond (turned 45 degrees)
        }
    }

    private static Material MaterialOf(string workerClass)
    {
        string key = workerClass ?? "";
        Material mat;
        if (Materials.TryGetValue(key, out mat) && mat != null) return mat;
        Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
        if (shader == null) return null;
        mat = new Material(shader) { color = ColorOf(workerClass), name = "Worker_" + (key.Length > 0 ? key : "unknown") };
        Materials[key] = mat;
        return mat;
    }

    /// <summary>A flat triangular prism of unit size, pointing along local +Z (the worker's walking direction).</summary>
    private static Mesh TriangleMesh()
    {
        if (triangleMesh != null) return triangleMesh;
        Vector3 a = new Vector3(0f, 0f, 0.6f), b = new Vector3(-0.5f, 0f, -0.4f), c = new Vector3(0.5f, 0f, -0.4f);
        Vector3 up = new Vector3(0f, 0.5f, 0f), dn = new Vector3(0f, -0.5f, 0f);
        var v = new List<Vector3>();
        var t = new List<int>();
        void Quad(Vector3 p, Vector3 q)
        {
            int i = v.Count;
            v.Add(p + dn); v.Add(q + dn); v.Add(q + up); v.Add(p + up);
            t.Add(i); t.Add(i + 1); t.Add(i + 2); t.Add(i); t.Add(i + 2); t.Add(i + 3);   // outward (clockwise seen from outside)
        }
        int k = v.Count;
        v.Add(a + up); v.Add(c + up); v.Add(b + up);          // top, clockwise seen from above = facing up in Unity
        t.Add(k); t.Add(k + 1); t.Add(k + 2);
        k = v.Count;
        v.Add(a + dn); v.Add(b + dn); v.Add(c + dn);          // bottom
        t.Add(k); t.Add(k + 1); t.Add(k + 2);
        Quad(a, c); Quad(c, b); Quad(b, a);
        triangleMesh = new Mesh { name = "WorkerTriangle" };
        triangleMesh.SetVertices(v);
        triangleMesh.SetTriangles(t, 0);
        triangleMesh.RecalculateNormals();
        triangleMesh.RecalculateBounds();
        return triangleMesh;
    }

    private static Color Rgb(int r, int g, int b)
    {
        return new Color(r / 255f, g / 255f, b / 255f);
    }
}
