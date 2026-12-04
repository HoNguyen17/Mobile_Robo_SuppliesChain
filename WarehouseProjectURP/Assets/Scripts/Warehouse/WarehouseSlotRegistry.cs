using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

namespace Warehouse.Layout
{
    [Serializable]
    public struct SlotSpec
    {
        public int BoxId;
        public string SlotId;
        public string Code;
        public string Sku;
        public string DisplayName;
        public BoxCategory Category;
        public float RealMassKg;
        public string RackId;
        public int Level;
        public int Bay;
        public Vector3 BoxCenterUnity;
        public Vector3 BoxCenterRos;
        public Vector3 OpenFaceNormalUnity;
        public Vector3 OpenFaceNormalRos;
        public float NavDockRosX;
        public float NavDockRosY;
        public float NavDockRosTheta;
        public float GraspStandoffRosX;
        public float GraspStandoffRosY;
        public float GraspStandoffRosTheta;
        public Vector3 NavDockWorldUnity;
        public Vector3 GraspStandoffWorldUnity;
        public float DeckTopYUnity;
        public bool PopulatedByDefault;

        public Color CategoryColor
        {
            get
            {
                switch (Category)
                {
                    case BoxCategory.Fragile: return new Color(0.05f, 0.80f, 0.96f);   // Cyan Fragile
                    case BoxCategory.Heavy: return new Color(0.94f, 0.22f, 0.24f);     // Safety Crimson Heavy 30kg
                    default: return new Color(0.98f, 0.56f, 0.08f);                    // Industrial Orange Standard 15kg
                }
            }
        }
    }

    /// <summary>
    /// Single Source of Truth for all 144 canonical warehouse shelf slots (12 racks x 4 levels x 3 bays).
    /// Synchronizes Unity world coordinates, REP-103 ROS coordinates, open-face approach normals,
    /// navigation standoffs, grasp standoffs, and dynamic PhysX cargo box spawning.
    /// </summary>
    public static class WarehouseSlotRegistry
    {
        private struct PrimarySlotDef
        {
            public int BoxId;
            public string SlotId;
            public string Code;
            public string Sku;
            public string Name;
            public BoxCategory Category;
        }

        private static readonly PrimarySlotDef[] PrimaryDefs =
        {
            new PrimarySlotDef { BoxId = 1,  SlotId = "R01-L0-P0", Code = "B-0001", Sku = "ELEC-901", Name = "Vi Mạch Điều Khiển",     Category = BoxCategory.Fragile  },
            new PrimarySlotDef { BoxId = 2,  SlotId = "R02-L1-P2", Code = "B-0002", Sku = "GLSS-442", Name = "Kính Cảm Ứng Quang Học",  Category = BoxCategory.Standard },
            new PrimarySlotDef { BoxId = 3,  SlotId = "R03-L1-P1", Code = "B-0003", Sku = "BATT-108", Name = "Khối Pin Lithium LiFePO4", Category = BoxCategory.Heavy    },
            new PrimarySlotDef { BoxId = 4,  SlotId = "R04-L0-P2", Code = "B-0004", Sku = "MECH-330", Name = "Cụm Bánh Răng Cơ Khí",     Category = BoxCategory.Fragile  },
            new PrimarySlotDef { BoxId = 5,  SlotId = "R05-L2-P0", Code = "B-0005", Sku = "CHEM-712", Name = "Hóa Chất Chống Ẩm",        Category = BoxCategory.Heavy    },
            new PrimarySlotDef { BoxId = 6,  SlotId = "R06-L2-P1", Code = "B-0006", Sku = "SENS-205", Name = "Cảm Biến LiDAR 2D",        Category = BoxCategory.Standard },
            new PrimarySlotDef { BoxId = 7,  SlotId = "R07-L1-P2", Code = "B-0007", Sku = "CHIP-881", Name = "Vi Xử Lý Jetson Xavier",   Category = BoxCategory.Standard },
            new PrimarySlotDef { BoxId = 8,  SlotId = "R08-L0-P1", Code = "B-0008", Sku = "TOOL-504", Name = "Bộ Hiệu Chuẩn Laser",      Category = BoxCategory.Fragile  },
            new PrimarySlotDef { BoxId = 9,  SlotId = "R09-L3-P0", Code = "B-0009", Sku = "ROBO-619", Name = "Khớp Robot 5-DOF",         Category = BoxCategory.Fragile  },
            new PrimarySlotDef { BoxId = 10, SlotId = "R10-L3-P2", Code = "B-0010", Sku = "CABL-112", Name = "Cuộn Cáp Robot Chịu Uốn",  Category = BoxCategory.Fragile  },
            new PrimarySlotDef { BoxId = 11, SlotId = "R11-L2-P2", Code = "B-0011", Sku = "LENS-303", Name = "Cụm Kính Stereo Camera",   Category = BoxCategory.Standard },
            new PrimarySlotDef { BoxId = 12, SlotId = "R12-L3-P1", Code = "B-0012", Sku = "POWR-990", Name = "Biến Áp Công Nghiệp",      Category = BoxCategory.Heavy    },
        };

        // 24 extra neighbor / edge slots populated by default (total 36 live dynamic boxes across all 12 racks)
        private static readonly HashSet<string> ExtraDefaultPopulatedSlots = new HashSet<string>
        {
            "R01-L0-P1", "R01-L2-P2",
            "R02-L1-P0", "R02-L3-P1",
            "R03-L1-P0", "R03-L1-P2", // R03-L1 full row (P0, P1, P2) to prove zero neighbor interference!
            "R04-L1-P1", "R04-L2-P0",
            "R05-L0-P1", "R05-L2-P2",
            "R06-L0-P0", "R06-L2-P2",
            "R07-L1-P0", "R07-L3-P1",
            "R08-L1-P2", "R08-L2-P0",
            "R09-L1-P1", "R09-L3-P2",
            "R10-L0-P0", "R10-L2-P1",
            "R11-L0-P2", "R11-L3-P0",
            "R12-L0-P0", "R12-L1-P2",
        };

        private static List<SlotSpec> cachedSlots;
        private static Dictionary<int, SlotSpec> cachedByBoxId;
        private static Dictionary<string, SlotSpec> cachedBySlotId;

        public static IReadOnlyList<SlotSpec> AllSlots
        {
            get
            {
                EnsureBuilt();
                return cachedSlots;
            }
        }

        public static bool TryGetByBoxId(int boxId, out SlotSpec slot)
        {
            EnsureBuilt();
            return cachedByBoxId.TryGetValue(boxId, out slot);
        }

        public static bool TryGetBySlotId(string slotId, out SlotSpec slot)
        {
            EnsureBuilt();
            if (string.IsNullOrEmpty(slotId))
            {
                slot = default;
                return false;
            }
            return cachedBySlotId.TryGetValue(slotId.Trim().ToUpperInvariant(), out slot);
        }

        private static void EnsureBuilt()
        {
            if (cachedSlots != null) return;

            var primaryBySlot = new Dictionary<string, PrimarySlotDef>(PrimaryDefs.Length);
            foreach (PrimarySlotDef p in PrimaryDefs) primaryBySlot[p.SlotId] = p;

            cachedSlots = new List<SlotSpec>(144);
            cachedByBoxId = new Dictionary<int, SlotSpec>(144);
            cachedBySlotId = new Dictionary<string, SlotSpec>(144);

            int nextExtraBoxId = 13;
            float invScale = 1f / RobotReadyRackBuilder.WorldScale;

            foreach (RackSpec rack in RobotReadyRackBuilder.CanonicalRacks)
            {
                for (int lvl = 0; lvl < RobotReadyRackBuilder.DeckTopYU.Length; lvl++)
                {
                    float deckTopY = RobotReadyRackBuilder.DeckTopYU[lvl];
                    float boxCenterY = deckTopY +
                        RobotReadyRackBuilder.StandardBoxSizeU.y * 0.5f +
                        RobotReadyRackBuilder.FlushSpawnClearanceU;

                    for (int bay = 0; bay < RobotReadyRackBuilder.BayLocalXU.Length; bay++)
                    {
                        string slotId = $"{rack.RackId}-L{lvl}-P{bay}";
                        float localX = RobotReadyRackBuilder.BayLocalXU[bay];
                        Vector3 boxCenterU = new Vector3(
                            rack.CenterUnity.x + localX,
                            boxCenterY,
                            rack.CenterUnity.z
                        );

                        Vector3 normalU = rack.OpenFaceNormalUnity; // (0,0,+1) or (0,0,-1)
                        Vector3 navDockU = new Vector3(
                            boxCenterU.x,
                            0f,
                            boxCenterU.z + normalU.z * (RobotReadyRackBuilder.NavDockStandoffM * RobotReadyRackBuilder.WorldScale)
                        );
                        Vector3 graspDockU = new Vector3(
                            boxCenterU.x,
                            0f,
                            boxCenterU.z + normalU.z * (RobotReadyRackBuilder.GraspStandoffM * RobotReadyRackBuilder.WorldScale)
                        );

                        // REP-103 conversion: rosX = unityZ / 4, rosY = -unityX / 4
                        Vector3 boxCenterRos = new Vector3(boxCenterU.z * invScale, -boxCenterU.x * invScale, boxCenterU.y * invScale);
                        Vector3 normalRos = new Vector3(normalU.z, -normalU.x, 0f);

                        // Robot faces -normalU: if normalU.z > 0 (Unity +Z), face Unity -Z => unityYaw = 180 => rosTheta = pi
                        // if normalU.z < 0 (Unity -Z), face Unity +Z => unityYaw = 0 => rosTheta = 0
                        float rosTheta = normalU.z > 0f ? Mathf.PI : 0f;

                        int boxId;
                        string code;
                        string sku;
                        string name;
                        BoxCategory cat;
                        bool popDefault;

                        if (primaryBySlot.TryGetValue(slotId, out PrimarySlotDef pdef))
                        {
                            boxId = pdef.BoxId;
                            code = pdef.Code;
                            sku = pdef.Sku;
                            name = pdef.Name;
                            cat = pdef.Category;
                            popDefault = true;
                        }
                        else
                        {
                            boxId = nextExtraBoxId++;
                            code = $"B-{boxId:D4}";
                            sku = $"CARGO-{boxId:D3}";
                            name = $"Kiện Hàng {slotId}";
                            int catMod = (lvl + bay) % 3;
                            cat = catMod == 0 ? BoxCategory.Fragile : (catMod == 1 ? BoxCategory.Standard : BoxCategory.Heavy);
                            popDefault = ExtraDefaultPopulatedSlots.Contains(slotId);
                        }

                        var spec = new SlotSpec
                        {
                            BoxId = boxId,
                            SlotId = slotId,
                            Code = code,
                            Sku = sku,
                            DisplayName = name,
                            Category = cat,
                            RealMassKg = PhysicsStandard.BoxRealMassKg(cat),
                            RackId = rack.RackId,
                            Level = lvl,
                            Bay = bay,
                            BoxCenterUnity = boxCenterU,
                            BoxCenterRos = boxCenterRos,
                            OpenFaceNormalUnity = normalU,
                            OpenFaceNormalRos = normalRos,
                            NavDockRosX = navDockU.z * invScale,
                            NavDockRosY = -navDockU.x * invScale,
                            NavDockRosTheta = rosTheta,
                            GraspStandoffRosX = graspDockU.z * invScale,
                            GraspStandoffRosY = -graspDockU.x * invScale,
                            GraspStandoffRosTheta = rosTheta,
                            NavDockWorldUnity = navDockU,
                            GraspStandoffWorldUnity = graspDockU,
                            DeckTopYUnity = deckTopY,
                            PopulatedByDefault = popDefault,
                        };

                        cachedSlots.Add(spec);
                        cachedByBoxId[boxId] = spec;
                        cachedBySlotId[slotId] = spec;
                    }
                }
            }

            cachedSlots.Sort((a, b) => a.BoxId.CompareTo(b.BoxId));
        }

        /// <summary>
        /// Spawns or resets a physically-accurate, zero-slope StandardCargoBox at its canonical flush shelf position.
        /// Keeps box dynamic (useGravity = true, isKinematic = false) under ADR-011 with centered pivot.
        /// </summary>
        public static GameObject SpawnStandardCargoBox(SlotSpec slot)
        {
            string boxName = $"WarehouseCargoBox_{slot.BoxId:D3}";
            GameObject box = GameObject.Find(boxName);
            if (box == null)
            {
                box = GameObject.CreatePrimitive(PrimitiveType.Cube);
                box.name = boxName;
            }

            box.isStatic = false;
            box.transform.SetParent(null, true);
            box.transform.localScale = RobotReadyRackBuilder.StandardBoxSizeU;
            box.transform.position = slot.BoxCenterUnity;
            box.transform.rotation = Quaternion.identity;

            Renderer rend = box.GetComponent<Renderer>();
            if (rend != null)
            {
                Shader shader = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
                if (shader != null)
                {
                    Material mat = new Material(shader);
                    mat.color = slot.CategoryColor;
                    mat.SetFloat("_Smoothness", 0.35f);
                    rend.material = mat;
                }
            }

            PhysicalBody pb = box.GetComponent<PhysicalBody>() ?? box.AddComponent<PhysicalBody>();
            pb.material = SurfaceMaterial.Cardboard;
            pb.isStatic = false;
            pb.realMassKg = slot.RealMassKg;
            pb.Apply();

            Collider col = box.GetComponent<Collider>();
            if (col != null)
            {
                col.enabled = true;
                col.isTrigger = false;
                col.sharedMaterial = PhysicsStandard.MaterialOf(SurfaceMaterial.Cardboard);
            }

            Rigidbody rb = box.GetComponent<Rigidbody>() ?? box.AddComponent<Rigidbody>();
            rb.mass = PhysicsStandard.UnityMassKg(slot.RealMassKg, box.transform.lossyScale);
            rb.isKinematic = false;
            rb.useGravity = true;
            rb.velocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
            rb.solverIterations = 16;
            rb.solverVelocityIterations = 8;

            return box;
        }

        /// <summary>Returns the current populated cargo box AABBs in robot metres for SDF avoidance (optionally excluding the target box).</summary>
        public static List<Aabb3D> GetActiveBoxObstacleAabbsRobotM(GameObject excludeBox = null)
        {
            float invScale = 1f / RobotReadyRackBuilder.WorldScale;
            var result = new List<Aabb3D>();
            foreach (Rigidbody rb in UnityEngine.Object.FindObjectsOfType<Rigidbody>())
            {
                if (rb == null || !rb.gameObject.activeInHierarchy) continue;
                if (excludeBox != null && rb.gameObject == excludeBox) continue;
                if (!rb.name.StartsWith("WarehouseCargoBox_")) continue;
                Collider col = rb.GetComponent<Collider>();
                if (col == null || !col.enabled) continue;
                Bounds b = col.bounds;
                result.Add(new Aabb3D(b.min * invScale, b.max * invScale, rb.name));
            }
            return result;
        }

        /// <summary>
        /// Returns all 144 slot AABBs in robot metres assuming 100% shelf occupancy (worst-case density audit),
        /// excluding a specified slotId.
        /// </summary>
        public static List<Aabb3D> GetAll144SlotBoxAabbsRobotM(string excludeSlotId)
        {
            EnsureBuilt();
            float invScale = 1f / RobotReadyRackBuilder.WorldScale;
            var list = new List<Aabb3D>(144);
            foreach (SlotSpec s in cachedSlots)
            {
                if (!string.IsNullOrEmpty(excludeSlotId) && s.SlotId == excludeSlotId) continue;
                Vector3 cM = s.BoxCenterUnity * invScale;
                list.Add(Aabb3D.FromCenterSize(cM, RobotReadyRackBuilder.StandardBoxSizeM, s.SlotId));
            }
            return list;
        }

        public static string ExportToJson()
        {
            EnsureBuilt();
            var sb = new StringBuilder(32768);
            CultureInfo inv = CultureInfo.InvariantCulture;
            sb.AppendLine("{");
            sb.AppendLine("  \"schema_version\": \"2.0-cantilever-zero-slop\",");
            sb.AppendLine($"  \"world_scale\": {RobotReadyRackBuilder.WorldScale.ToString("F1", inv)},");
            sb.AppendLine($"  \"total_slots\": {cachedSlots.Count},");
            sb.AppendLine($"  \"dropoff_station\": {{\"ros_x\": 6.32, \"ros_y\": 5.87, \"ros_theta\": 0.0, \"unity_x\": -23.48, \"unity_y\": 0.40, \"unity_z\": 25.28}},");
            sb.AppendLine("  \"slots\": [");

            for (int i = 0; i < cachedSlots.Count; i++)
            {
                SlotSpec s = cachedSlots[i];
                string comma = (i + 1 < cachedSlots.Count) ? "," : "";
                sb.Append("    {");
                sb.AppendFormat(inv, "\"box_id\":{0},\"slot_id\":\"{1}\",\"code\":\"{2}\",\"sku\":\"{3}\",\"name\":\"{4}\",\"category\":\"{5}\",\"mass_kg\":{6:F1},\"rack_id\":\"{7}\",\"level\":{8},\"bay\":{9},\"populated_default\":{10},",
                    s.BoxId, s.SlotId, s.Code, s.Sku, EscapeJson(s.DisplayName), s.Category.ToString(), s.RealMassKg,
                    s.RackId, s.Level, s.Bay, s.PopulatedByDefault ? "true" : "false");
                sb.AppendFormat(inv, "\"box_center_unity\":[{0:F4},{1:F4},{2:F4}],\"box_center_ros\":[{3:F4},{4:F4},{5:F4}],",
                    s.BoxCenterUnity.x, s.BoxCenterUnity.y, s.BoxCenterUnity.z,
                    s.BoxCenterRos.x, s.BoxCenterRos.y, s.BoxCenterRos.z);
                sb.AppendFormat(inv, "\"open_face_normal_unity\":[{0:F1},{1:F1},{2:F1}],\"open_face_normal_ros\":[{3:F1},{4:F1},{5:F1}],",
                    s.OpenFaceNormalUnity.x, s.OpenFaceNormalUnity.y, s.OpenFaceNormalUnity.z,
                    s.OpenFaceNormalRos.x, s.OpenFaceNormalRos.y, s.OpenFaceNormalRos.z);
                sb.Append("\"dock_pose_ros\":{");
                sb.AppendFormat(inv, "\"x\":{0:F4},\"y\":{1:F4},\"theta\":{2:F6}", s.NavDockRosX, s.NavDockRosY, s.NavDockRosTheta);
                sb.Append("},\"grasp_standoff_pose_ros\":{");
                sb.AppendFormat(inv, "\"x\":{0:F4},\"y\":{1:F4},\"theta\":{2:F6}", s.GraspStandoffRosX, s.GraspStandoffRosY, s.GraspStandoffRosTheta);
                sb.Append("},\"deck_top_y_unity\":");
                sb.Append(s.DeckTopYUnity.ToString("F4", inv));
                sb.AppendLine("}" + comma);
            }

            sb.AppendLine("  ]");
            sb.AppendLine("}");
            return sb.ToString();
        }

        private static string EscapeJson(string s)
        {
            if (string.IsNullOrEmpty(s)) return string.Empty;
            return s.Replace("\\", "\\\\").Replace("\"", "\\\"");
        }
    }
}
