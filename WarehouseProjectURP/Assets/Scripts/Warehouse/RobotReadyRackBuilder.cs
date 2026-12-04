using System;
using System.Collections.Generic;
using UnityEngine;

namespace Warehouse.Layout
{
    /// <summary>
    /// Axis-aligned 3D bounding box used for exact rack/slot geometry,
    /// static collision auditing, and 3D Signed Distance Field (SDF) planning.
    /// </summary>
    [Serializable]
    public struct Aabb3D
    {
        public Vector3 Min;
        public Vector3 Max;
        public string Label;

        public Aabb3D(Vector3 min, Vector3 max, string label = "")
        {
            Min = Vector3.Min(min, max);
            Max = Vector3.Max(min, max);
            Label = label ?? string.Empty;
        }

        public Vector3 Center => (Min + Max) * 0.5f;
        public Vector3 Size => Max - Min;
        public Vector3 Extents => (Max - Min) * 0.5f;

        public static Aabb3D FromCenterSize(Vector3 center, Vector3 size, string label = "")
        {
            Vector3 half = new Vector3(Mathf.Abs(size.x), Mathf.Abs(size.y), Mathf.Abs(size.z)) * 0.5f;
            return new Aabb3D(center - half, center + half, label);
        }

        public bool Intersects(Aabb3D other, float margin = 0f)
        {
            return (Min.x + margin < other.Max.x && Max.x - margin > other.Min.x) &&
                   (Min.y + margin < other.Max.y && Max.y - margin > other.Min.y) &&
                   (Min.z + margin < other.Max.z && Max.z - margin > other.Min.z);
        }
    }

    [Serializable]
    public struct RackSpec
    {
        public string RackId;
        public Vector3 CenterUnity;
        public Vector3 OpenFaceNormalUnity; // (+Z or -Z) preferred aisle-facing normal

        public RackSpec(string rackId, Vector3 centerUnity, Vector3 openFaceNormalUnity)
        {
            RackId = rackId;
            CenterUnity = centerUnity;
            OpenFaceNormalUnity = openFaceNormalUnity.normalized;
        }
    }

    /// <summary>
    /// Parametric Open-Front Cantilever Shelving Rack Builder (Zero-Slope, Zero Side-Bracing).
    /// Replaces legacy random-yaw ShelvingRackRandom + overlapping box001/002 prefabs with:
    /// - 12 zero-yaw cantilever racks aligned cleanly to Unity X (length) / Z (aisle-open faces)
    /// - Recessed central H-columns at x_local = +-1.08 u (NO corner posts, NO side X-bracing)
    /// - Monolithic flat zero-slope steel decks at L0..L3 (11.0 cm headroom above every 0.225 m box)
    /// - Minimum 4.0 cm lateral jaw clearance on EVERY bay (P0, P1, P2) at 100% rack occupancy.
    /// </summary>
    public static class RobotReadyRackBuilder
    {
        public const float WorldScale = PhysicsStandard.WorldScale; // 4.0f
        public const string CanonicalRackName = "ShelvingRackRandom(Clone)";
        public const string UpgradedTagName = "RobotReadyCantileverRack";

        // Rack physical dimensions in Unity units (divide by WorldScale = 4 for robot metres)
        public const float RackLengthU = 6.48f;        // 1.62 m robot
        public const float RackDepthU = 1.40f;         // 0.35 m robot
        public const float DeckThicknessU = 0.10f;     // 0.025 m robot
        public const float SpineBeamHeightU = 0.06f;   // 0.015 m robot
        public const float SpineBeamDepthU = 0.16f;    // 0.040 m robot
        public const float ColumnXOffsetU = 1.08f;     // +-0.27 m robot (between P0|P1 and P1|P2)
        public const float ColumnWidthU = 0.16f;       // 0.040 m robot
        public const float ColumnHeightU = 4.64f;      // 1.16 m robot (up to L3 deckTop)
        public const float BaseFootWidthU = 0.36f;
        public const float BaseFootHeightU = 0.22f;
        public const float BaseFootDepthU = 1.36f;

        // 4 level deckTopY in Unity units (robot metres: 0.08, 0.44, 0.80, 1.16)
        public static readonly float[] DeckTopYU = { 0.32f, 1.76f, 3.20f, 4.64f };

        // 3 bay center X offsets along rack long axis (robot metres: -0.54, 0.00, +0.54)
        public static readonly float[] BayLocalXU = { -2.16f, 0.00f, 2.16f };

        // Standard cargo box size in Unity units (robot metres: 0.30 x 0.225 x 0.30)
        public static readonly Vector3 StandardBoxSizeU = new Vector3(1.20f, 0.90f, 1.20f);
        public static readonly Vector3 StandardBoxSizeM = new Vector3(0.30f, 0.225f, 0.30f);

        // Flush resting gap above deckTopY (0.5 mm Unity = 0.125 mm robot)
        public const float FlushSpawnClearanceU = 0.0005f;

        // Canonical robot approach & dock standoffs (robot metres)
        public const float NavDockStandoffM = 0.95f;    // 3.80 u outside rack center -> clears 0.40 m inflation
        public const float GraspStandoffM = 0.54f;      // 2.16 u outside box center -> r_wrist = 0.41 m

        // Canonical 12 racks matching Warehouse.unity coordinates (Zero Yaw, 2-sided open along +-Z)
        public static readonly RackSpec[] CanonicalRacks =
        {
            // Column 1 (Unity X = -12.5 -> ROS Y = +3.125)
            new RackSpec("R01", new Vector3(-12.5f, 0f, +15.0f), new Vector3(0f, 0f, -1f)),
            new RackSpec("R02", new Vector3(-12.5f, 0f,  +5.0f), new Vector3(0f, 0f, -1f)),
            new RackSpec("R11", new Vector3(-12.5f, 0f,  -5.0f), new Vector3(0f, 0f, +1f)),
            new RackSpec("R12", new Vector3(-12.5f, 0f, -15.0f), new Vector3(0f, 0f, +1f)),

            // Column 2 (Unity X = 0.0 -> ROS Y = 0.0)
            new RackSpec("R05", new Vector3(  0.0f, 0f, +15.0f), new Vector3(0f, 0f, -1f)),
            new RackSpec("R06", new Vector3(  0.0f, 0f,  +5.0f), new Vector3(0f, 0f, -1f)),
            new RackSpec("R07", new Vector3(  0.0f, 0f,  -5.0f), new Vector3(0f, 0f, +1f)),
            new RackSpec("R08", new Vector3(  0.0f, 0f, -15.0f), new Vector3(0f, 0f, +1f)),

            // Column 3 (Unity X = +12.5 -> ROS Y = -3.125)
            new RackSpec("R09", new Vector3(+12.5f, 0f, +15.0f), new Vector3(0f, 0f, -1f)),
            new RackSpec("R10", new Vector3(+12.5f, 0f,  +5.0f), new Vector3(0f, 0f, -1f)),
            new RackSpec("R04", new Vector3(+12.5f, 0f,  -5.0f), new Vector3(0f, 0f, +1f)),
            new RackSpec("R03", new Vector3(+12.5f, 0f, -15.0f), new Vector3(0f, 0f, +1f)),
        };

        /// <summary>
        /// Returns exact static collider AABBs for a single canonical cantilever rack in Unity world space.
        /// Pure math (safe for EditMode, PlayMode, and headless verification).
        /// </summary>
        public static List<Aabb3D> GetRackObstacleAabbsUnity(RackSpec rack)
        {
            Vector3 c = rack.CenterUnity;
            var list = new List<Aabb3D>(12);

            // 2 recessed central H-columns
            list.Add(Aabb3D.FromCenterSize(
                c + new Vector3(-ColumnXOffsetU, ColumnHeightU * 0.5f, 0f),
                new Vector3(ColumnWidthU, ColumnHeightU, ColumnWidthU),
                $"{rack.RackId}_Column_L"));
            list.Add(Aabb3D.FromCenterSize(
                c + new Vector3(+ColumnXOffsetU, ColumnHeightU * 0.5f, 0f),
                new Vector3(ColumnWidthU, ColumnHeightU, ColumnWidthU),
                $"{rack.RackId}_Column_R"));

            // 2 heavy floor base feet under columns
            list.Add(Aabb3D.FromCenterSize(
                c + new Vector3(-ColumnXOffsetU, BaseFootHeightU * 0.5f, 0f),
                new Vector3(BaseFootWidthU, BaseFootHeightU, BaseFootDepthU),
                $"{rack.RackId}_BaseFoot_L"));
            list.Add(Aabb3D.FromCenterSize(
                c + new Vector3(+ColumnXOffsetU, BaseFootHeightU * 0.5f, 0f),
                new Vector3(BaseFootWidthU, BaseFootHeightU, BaseFootDepthU),
                $"{rack.RackId}_BaseFoot_R"));

            // 4 monolithic zero-slope flat decks + under-deck spine stiffeners on L1..L3
            for (int lvl = 0; lvl < DeckTopYU.Length; lvl++)
            {
                float topY = DeckTopYU[lvl];
                list.Add(Aabb3D.FromCenterSize(
                    c + new Vector3(0f, topY - DeckThicknessU * 0.5f, 0f),
                    new Vector3(RackLengthU, DeckThicknessU, RackDepthU),
                    $"{rack.RackId}_Deck_L{lvl}"));

                if (lvl > 0)
                {
                    list.Add(Aabb3D.FromCenterSize(
                        c + new Vector3(0f, topY - DeckThicknessU - SpineBeamHeightU * 0.5f, 0f),
                        new Vector3(RackLengthU, SpineBeamHeightU, SpineBeamDepthU),
                        $"{rack.RackId}_Spine_L{lvl}"));
                }
            }

            return list;
        }

        /// <summary>Returns all static rack collider AABBs across the entire warehouse in Robot Metres (scale-invariant).</summary>
        public static List<Aabb3D> GetAllRackObstacleAabbsRobotM()
        {
            float invScale = 1f / WorldScale;
            var all = new List<Aabb3D>(CanonicalRacks.Length * 11);
            foreach (RackSpec rack in CanonicalRacks)
            {
                foreach (Aabb3D u in GetRackObstacleAabbsUnity(rack))
                {
                    all.Add(new Aabb3D(u.Min * invScale, u.Max * invScale, u.Label));
                }
            }
            return all;
        }

        public static RackSpec FindNearestCanonicalRack(Vector3 worldPos)
        {
            RackSpec best = CanonicalRacks[0];
            float bestSq = float.MaxValue;
            foreach (RackSpec spec in CanonicalRacks)
            {
                Vector3 d = spec.CenterUnity - worldPos;
                d.y = 0f;
                float sq = d.sqrMagnitude;
                if (sq < bestSq)
                {
                    bestSq = sq;
                    best = spec;
                }
            }
            return best;
        }

        /// <summary>
        /// Upgrades all ShelvingRackRandom(Clone) racks in the active scene to zero-yaw
        /// Open-Front Cantilever Racks and removes all legacy tilted/overlapping box001/002(Clone) objects.
        /// Safe in both EditMode and PlayMode (Awake).
        /// </summary>
        public static int UpgradeAllWarehouseRacksInScene()
        {
            // 1. Purge any stray legacy random boxes (box001(Clone), box002(Clone))
            PurgeLegacyRandomBoxes();

            // 2. Gather existing rack GameObjects
            var existingRacks = new List<GameObject>();
            foreach (Transform t in UnityEngine.Object.FindObjectsOfType<Transform>(true))
            {
                if (t != null && t.name == CanonicalRackName)
                {
                    existingRacks.Add(t.gameObject);
                }
            }

            Transform shelvesParent = GameObject.Find("GeneratedWarehouse/Shelves")?.transform;
            if (shelvesParent == null)
            {
                GameObject gw = GameObject.Find("GeneratedWarehouse") ?? new GameObject("GeneratedWarehouse");
                GameObject sh = new GameObject("Shelves");
                sh.transform.SetParent(gw.transform, false);
                shelvesParent = sh.transform;
            }

            // Pair existing racks 1:1 with canonical positions (or create if fewer than 12)
            var assigned = new HashSet<GameObject>();
            int upgraded = 0;

            foreach (RackSpec spec in CanonicalRacks)
            {
                GameObject target = null;
                float bestSq = float.MaxValue;
                foreach (GameObject cand in existingRacks)
                {
                    if (cand == null || assigned.Contains(cand)) continue;
                    Vector3 d = cand.transform.position - spec.CenterUnity;
                    d.y = 0f;
                    float sq = d.sqrMagnitude;
                    if (sq < bestSq)
                    {
                        bestSq = sq;
                        target = cand;
                    }
                }

                if (target == null)
                {
                    target = new GameObject(CanonicalRackName);
                    target.transform.SetParent(shelvesParent, false);
                }

                assigned.Add(target);
                BuildOrUpgradeRack(target, spec);
                upgraded++;
            }

            // Clean up any extra duplicate racks beyond the 12 canonical racks
            foreach (GameObject extra in existingRacks)
            {
                if (extra != null && !assigned.Contains(extra))
                {
                    SafeDestroyImmediateOrRuntime(extra);
                }
            }

            Physics.SyncTransforms();
            return upgraded;
        }

        public static void PurgeLegacyRandomBoxes()
        {
            var toDelete = new List<GameObject>();
            foreach (Transform t in UnityEngine.Object.FindObjectsOfType<Transform>(true))
            {
                if (t == null) continue;
                string nl = t.name.ToLowerInvariant();
                if (nl.StartsWith("box001") || nl.StartsWith("box002"))
                {
                    toDelete.Add(t.gameObject);
                }
            }
            foreach (GameObject go in toDelete)
            {
                SafeDestroyImmediateOrRuntime(go);
            }
        }

        /// <summary>
        /// Rebuilds a rack root GameObject in-place into a zero-yaw Parametric Cantilever Rack.
        /// Preserves CanonicalRackName ("ShelvingRackRandom(Clone)") and static Steel PhysicalBody for ADR-011 tests.
        /// </summary>
        public static void BuildOrUpgradeRack(GameObject rackRoot, RackSpec spec)
        {
            if (rackRoot == null) return;
            rackRoot.name = CanonicalRackName;
            rackRoot.isStatic = true;
            rackRoot.transform.position = spec.CenterUnity;
            rackRoot.transform.rotation = Quaternion.identity; // Zero yaw!
            rackRoot.transform.localScale = Vector3.one;

            // Remove all existing children cleanly
            var children = new List<GameObject>();
            for (int i = 0; i < rackRoot.transform.childCount; i++)
            {
                children.Add(rackRoot.transform.GetChild(i).gameObject);
            }
            foreach (GameObject ch in children)
            {
                SafeDestroyImmediateOrRuntime(ch);
            }

            // Remove any stray colliders/rigidbodies on the root itself
            foreach (Collider c in rackRoot.GetComponents<Collider>()) SafeDestroyComponent(c);
            foreach (Rigidbody rb in rackRoot.GetComponents<Rigidbody>()) SafeDestroyComponent(rb);

            // Materials
            Material columnMat = CreateRackMaterial(new Color(0.11f, 0.30f, 0.56f), 0.72f, 0.55f); // Industrial Safety Blue
            Material deckMat = CreateRackMaterial(new Color(0.24f, 0.27f, 0.32f), 0.55f, 0.45f);   // Brushed Steel Deck
            Material footMat = CreateRackMaterial(new Color(0.92f, 0.56f, 0.08f), 0.40f, 0.55f);   // Safety Amber Base Foot
            Material stripeMat = CreateRackMaterial(new Color(0.95f, 0.72f, 0.12f), 0.20f, 0.40f); // Bay Alignment Guide
            PhysicMaterial steelPhys = PhysicsStandard.MaterialOf(SurfaceMaterial.Steel);

            // Structural hierarchy marker
            GameObject frameRoot = new GameObject(UpgradedTagName + "_" + spec.RackId);
            frameRoot.transform.SetParent(rackRoot.transform, false);
            frameRoot.isStatic = true;

            // 1. Dual Recessed Central H-Columns (+-1.08 u, 0 corners, 0 X-bracing)
            CreateSolidPart(frameRoot.transform, "Column_Left",
                new Vector3(-ColumnXOffsetU, ColumnHeightU * 0.5f, 0f),
                new Vector3(ColumnWidthU, ColumnHeightU, ColumnWidthU),
                columnMat, steelPhys, withCollider: true);

            CreateSolidPart(frameRoot.transform, "Column_Right",
                new Vector3(+ColumnXOffsetU, ColumnHeightU * 0.5f, 0f),
                new Vector3(ColumnWidthU, ColumnHeightU, ColumnWidthU),
                columnMat, steelPhys, withCollider: true);

            // 2. Heavy Base Feet under H-Columns (keep robot navigation footprint clear)
            CreateSolidPart(frameRoot.transform, "BaseFoot_Left",
                new Vector3(-ColumnXOffsetU, BaseFootHeightU * 0.5f, 0f),
                new Vector3(BaseFootWidthU, BaseFootHeightU, BaseFootDepthU),
                footMat, steelPhys, withCollider: true);

            CreateSolidPart(frameRoot.transform, "BaseFoot_Right",
                new Vector3(+ColumnXOffsetU, BaseFootHeightU * 0.5f, 0f),
                new Vector3(BaseFootWidthU, BaseFootHeightU, BaseFootDepthU),
                footMat, steelPhys, withCollider: true);

            // 3. Top Stabilizer Tie-Bar connecting the 2 central columns (far above L3 boxes)
            CreateSolidPart(frameRoot.transform, "TopTieBeam",
                new Vector3(0f, ColumnHeightU + 0.06f, 0f),
                new Vector3(ColumnXOffsetU * 2f + ColumnWidthU, 0.12f, ColumnWidthU),
                columnMat, steelPhys, withCollider: false);

            // 4. 4 Monolithic Flat Zero-Slope Steel Decks (L0..L3)
            for (int lvl = 0; lvl < DeckTopYU.Length; lvl++)
            {
                float topY = DeckTopYU[lvl];
                CreateSolidPart(frameRoot.transform, $"Deck_L{lvl}",
                    new Vector3(0f, topY - DeckThicknessU * 0.5f, 0f),
                    new Vector3(RackLengthU, DeckThicknessU, RackDepthU),
                    deckMat, steelPhys, withCollider: true);

                if (lvl > 0)
                {
                    CreateSolidPart(frameRoot.transform, $"SpineBeam_L{lvl}",
                        new Vector3(0f, topY - DeckThicknessU - SpineBeamHeightU * 0.5f, 0f),
                        new Vector3(RackLengthU, SpineBeamHeightU, SpineBeamDepthU),
                        columnMat, steelPhys, withCollider: true);
                }

                // Subtle non-colliding bay center guide markers on deck edges (for visual alignment verification)
                foreach (float bx in BayLocalXU)
                {
                    CreateSolidPart(frameRoot.transform, $"BayMarker_L{lvl}_{bx:F0}",
                        new Vector3(bx, topY + 0.002f, spec.OpenFaceNormalUnity.z * (RackDepthU * 0.5f - 0.03f)),
                        new Vector3(0.40f, 0.004f, 0.04f),
                        stripeMat, steelPhys, withCollider: false);
                }
            }

            // 5. ADR-011 Static Steel PhysicalBody on rackRoot
            PhysicalBody pb = rackRoot.GetComponent<PhysicalBody>() ?? rackRoot.AddComponent<PhysicalBody>();
            pb.isStatic = true;
            pb.material = SurfaceMaterial.Steel;
            pb.realMassKg = 0f;
            pb.Apply();
        }

        private static GameObject CreateSolidPart(
            Transform parent,
            string name,
            Vector3 localPos,
            Vector3 localScale,
            Material visualMat,
            PhysicMaterial physMat,
            bool withCollider)
        {
            GameObject part = GameObject.CreatePrimitive(PrimitiveType.Cube);
            part.name = name;
            part.isStatic = true;
            part.transform.SetParent(parent, false);
            part.transform.localPosition = localPos;
            part.transform.localRotation = Quaternion.identity;
            part.transform.localScale = localScale;

            Collider col = part.GetComponent<Collider>();
            if (!withCollider && col != null)
            {
                SafeDestroyComponent(col);
            }
            else if (withCollider && col != null)
            {
                col.enabled = true;
                col.isTrigger = false;
                col.sharedMaterial = physMat;
            }

            Renderer rend = part.GetComponent<Renderer>();
            if (rend != null && visualMat != null)
            {
                rend.sharedMaterial = visualMat;
            }
            return part;
        }

        private static Material CreateRackMaterial(Color color, float metallic, float smoothness)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
            Material mat = new Material(shader);
            mat.color = color;
            mat.SetFloat("_Metallic", metallic);
            mat.SetFloat("_Smoothness", smoothness);
            return mat;
        }

        private static void SafeDestroyImmediateOrRuntime(GameObject go)
        {
            if (go == null) return;
            foreach (Collider c in go.GetComponentsInChildren<Collider>(true))
            {
                if (c != null) c.enabled = false;
            }
            go.SetActive(false);
            if (!Application.isPlaying)
                UnityEngine.Object.DestroyImmediate(go);
            else
                UnityEngine.Object.Destroy(go);
        }

        private static void SafeDestroyComponent(Component comp)
        {
            if (comp == null) return;
            if (comp is Collider col) col.enabled = false;
            if (!Application.isPlaying)
                UnityEngine.Object.DestroyImmediate(comp);
            else
                UnityEngine.Object.Destroy(comp);
        }
    }
}
