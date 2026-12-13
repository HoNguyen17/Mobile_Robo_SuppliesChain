using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace Warehouse.Layout.Editor
{
    /// <summary>
    /// The operations scene (ADR-085): the teammate's cantilever racks, 144 slots and mobile manipulator, kept apart
    /// from the benchmark world.
    ///
    /// "Robotics > Warehouse > Create Operations Scene" copies Scenes/Warehouse.unity to Scenes/WarehouseOps.unity,
    /// opens the copy, rebuilds its 12 racks as zero-yaw open-front cantilever racks, removes the 81 legacy boxes,
    /// places the 36 default cargo boxes, applies the ADR-011 physics standard, puts a ManipulatorCarrier on the robot,
    /// switches the robot to the mobile-manipulator body, exports warehouse_slots.json and saves the copy.
    /// Scenes/Warehouse.unity is never modified: every scenario, offline map and parity result belongs to it.
    ///
    /// "Rebuild Robot-Ready Warehouse (Zero-Slop)" redoes the rebuild in the open scene and refuses any scene but the
    /// operations scene.
    /// </summary>
    public static class RebuildRobotReadyWarehouseMenu
    {
        public const string BenchmarkScenePath = "Assets/Scenes/Warehouse.unity";
        public const string OperationsScenePath = "Assets/Scenes/WarehouseOps.unity";
        public const string OperationsSceneName = "WarehouseOps";

        [MenuItem("Robotics/Warehouse/Create Operations Scene (racks + arm)")]
        public static void CreateOperationsScene()
        {
            if (EditorApplication.isPlaying)
            {
                EditorUtility.DisplayDialog("Create Operations Scene", "Stop Play mode first.", "OK");
                return;
            }
            if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
            if (AssetDatabase.LoadAssetAtPath<SceneAsset>(OperationsScenePath) != null &&
                !EditorUtility.DisplayDialog("Create Operations Scene",
                    OperationsScenePath + " exists. Replace it with a fresh copy of the benchmark scene?", "Replace", "Cancel"))
                return;

            AssetDatabase.DeleteAsset(OperationsScenePath);
            if (!AssetDatabase.CopyAsset(BenchmarkScenePath, OperationsScenePath))
            {
                Debug.LogError("[OperationsScene] Could not copy " + BenchmarkScenePath + " to " + OperationsScenePath);
                return;
            }

            Scene scene = EditorSceneManager.OpenScene(OperationsScenePath, OpenSceneMode.Single);
            RebuildInActiveScene();

            DiffDriveController drive = Object.FindObjectOfType<DiffDriveController>();
            if (drive == null)
            {
                Debug.LogError("[OperationsScene] No DiffDriveController in the copied scene; robot left unchanged.");
            }
            else
            {
                drive.enableIndustrialCounterweight = true;
                EditorUtility.SetDirty(drive);
                ItemCarrier plain = drive.GetComponent<ItemCarrier>();
                if (plain != null) Object.DestroyImmediate(plain); // never two carriers on /sim/attach_item
                ManipulatorCarrier carrier = drive.GetComponent<ManipulatorCarrier>();
                if (carrier == null) carrier = drive.gameObject.AddComponent<ManipulatorCarrier>();
                carrier.upgradeSceneRacksOnAwake = false; // baked above
                EditorUtility.SetDirty(carrier);
            }

            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log("[OperationsScene] Saved " + OperationsScenePath + ". The benchmark scene " + BenchmarkScenePath +
                      " is unchanged; reopen it for any A/B or scenario run.");
        }

        [MenuItem("Robotics/Warehouse/Rebuild Robot-Ready Warehouse (Zero-Slop)")]
        public static void RebuildWarehouse()
        {
            Scene scene = SceneManager.GetActiveScene();
            if (scene.name != OperationsSceneName)
            {
                EditorUtility.DisplayDialog("Rebuild Robot-Ready Warehouse",
                    "Only the operations scene (" + OperationsScenePath + ") may be rebuilt. The open scene is '" +
                    scene.name + "'; the benchmark world must not change (ADR-085). Use 'Create Operations Scene'.", "OK");
                return;
            }
            RebuildInActiveScene();
            EditorSceneManager.MarkSceneDirty(scene);
        }

        private static void RebuildInActiveScene()
        {
            int upgraded = RobotReadyRackBuilder.UpgradeAllWarehouseRacksInScene();

            // Remove old WarehouseCargoBox_* instances before clean respawn
            foreach (Transform t in Object.FindObjectsOfType<Transform>(true))
            {
                if (t != null && t.name.StartsWith("WarehouseCargoBox_"))
                {
                    Object.DestroyImmediate(t.gameObject);
                }
            }

            int spawned = 0;
            foreach (SlotSpec slot in WarehouseSlotRegistry.AllSlots)
            {
                if (slot.PopulatedByDefault)
                {
                    WarehouseSlotRegistry.SpawnStandardCargoBox(slot);
                    spawned++;
                }
            }

            PhysicsStandardMenu.ApplyPhysicsStandard();
            ExportSlotsJson();

            Debug.Log($"[RebuildRobotReadyWarehouse] Upgraded {upgraded} racks (zero yaw, zero side bracing), spawned {spawned} zero-slop boxes, and exported warehouse_slots.json.");
        }

        [MenuItem("Robotics/Warehouse/Export Canonical Slot Registry JSON")]
        public static void ExportSlotsJson()
        {
            string projectRoot = Path.GetFullPath(Path.Combine(Application.dataPath, "..", ".."));
            string targetPath = Path.Combine(projectRoot, "ros1", "warehouse_mission", "config", "warehouse_slots.json");
            Directory.CreateDirectory(Path.GetDirectoryName(targetPath));
            File.WriteAllText(targetPath, WarehouseSlotRegistry.ExportToJson());
            Debug.Log($"[WarehouseSlotRegistry] Exported 144 canonical slots to {targetPath}");
        }
    }
}
