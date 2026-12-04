using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace Warehouse.Layout.Editor
{
    /// <summary>
    /// Unity Editor Menu: "Robotics > Warehouse > Rebuild Robot-Ready Warehouse (Zero-Slop)"
    /// 1. Upgrades all 12 racks to zero-yaw Open-Front Cantilever Racks (removes X-bracing & corner posts).
    /// 2. Purges all 81 legacy tilted/offset box001/002(Clone) objects.
    /// 3. Spawns 36 zero-slop StandardCargoBox items flush on monolithic decks.
    /// 4. Applies ADR-011 Physics Standard and exports ros1/warehouse_mission/config/warehouse_slots.json.
    /// </summary>
    public static class RebuildRobotReadyWarehouseMenu
    {
        [MenuItem("Robotics/Warehouse/Rebuild Robot-Ready Warehouse (Zero-Slop)")]
        public static void RebuildWarehouse()
        {
            Scene scene = SceneManager.GetActiveScene();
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
            EditorSceneManager.MarkSceneDirty(scene);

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
