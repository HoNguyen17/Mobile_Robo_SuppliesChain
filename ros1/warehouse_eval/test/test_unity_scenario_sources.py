"""Source checks on the Unity side of ADR-019 (nothing here runs Unity): the old protocol is still there, the new
files have .meta files, and the seeded path is only taken for messages with a '?'."""
import os
import re
import unittest

from warehouse_eval import scenario_spec as spec

ASSETS = os.path.join(spec.REPO_DIR, "WarehouseProjectURP", "Assets")


def read(*parts):
    with open(os.path.join(ASSETS, *parts), "r", encoding="utf-8") as f:
        return f.read()


class UnityScenarioSourcesTest(unittest.TestCase):
    def setUp(self):
        self.loader = read("Scripts", "Ros", "ScenarioLoader.cs")

    def test_the_plain_reset_still_builds_the_hardcoded_scenarios(self):
        self.assertIn('CreateCrossingNpc(new Vector3(-6f, 1f, 0f), new Vector3(6f, 1f, 0f), 0.5f, "S04_Worker")', self.loader)
        for sid in ("S-01", "S-02", "S-03", "S-04"):
            self.assertIn('scenarioId == "%s"' % sid, self.loader)

    def test_only_a_message_with_a_question_mark_takes_the_seeded_path(self):
        body = self.loader[self.loader.index("private void OnResetScenario"):self.loader.index("// ---- Seeded protocol")]
        self.assertRegex(body, r"IndexOf\('\?'\) >= 0\)\s*\{\s*OnSeededReset\(msg\.data\);\s*return;")
        self.assertIn("string scenarioId = msg.data.Trim().ToUpper();", body)
        self.assertIn("ResetRobotPose();\n            SetupScenarioObstacles(scenarioId);", body.replace("\r\n", "\n"))

    def test_a_plain_reset_ends_seeded_mode_so_the_draggable_box_comes_back(self):
        body = self.loader[self.loader.index("private void EndSeededMode"):self.loader.index("private string SetupSpecScenario")]
        self.assertIn("prePlacedDraggableObstacle.SetActive(true)", body)
        self.assertIn("draggableHiddenBySeeded", body)

    def test_the_seeded_path_never_falls_back_to_the_old_one(self):
        seeded = self.loader[self.loader.index("private void OnSeededReset"):self.loader.index("private void FailSeededReset")]
        self.assertNotIn("SetupScenarioObstacles(", seeded)
        self.assertGreaterEqual(seeded.count("FailSeededReset("), 4)

    def test_isolation_defaults_on_and_the_hotkeys_respect_it(self):
        self.assertRegex(self.loader, r"public bool isolateSeededScenarios = true;")
        self.assertIn("if (seededActive && isolateSeededScenarios)", self.loader)

    def test_box_on_keeps_the_draggable_box_and_puts_it_back_where_it_starts(self):
        spec_cs = read("Scripts", "Robot", "ScenarioSpec.cs")
        self.assertIn('(opt == "box=on" || opt == "box=off")', spec_cs)
        self.assertIn('boxOn = opt == "box=on";', spec_cs)
        # the old overloads stay for the callers that predate ADR-023 and ADR-065
        self.assertIn("public static bool TryParse(string text, out string id, out bool hasSeed, out int seed, out string error)", spec_cs)
        self.assertIn("public static bool TryParse(string text, out string id, out bool hasSeed, out int seed, out bool boxOn, out string error)", spec_cs)
        seeded = self.loader[self.loader.index("private void OnSeededReset"):self.loader.index("private void FailSeededReset")]
        self.assertIn("out boxOn", seeded)
        self.assertIn("BeginSeededMode(boxOn);", seeded)
        begin = self.loader[self.loader.index("private void BeginSeededMode"):self.loader.index("private void EndSeededMode")]
        self.assertIn("if (boxOn) PlaceDraggableObstacle();", begin)
        self.assertIn("if (!boxOn && prePlacedDraggableObstacle != null", begin)  # box=off hides it as before
        place = begin[begin.index("private void PlaceDraggableObstacle"):]
        self.assertIn("prePlacedDraggableObstacle.SetActive(true);", place)
        self.assertIn("SetPositionAndRotation(DraggableStartUnityPos, Quaternion.identity)", place)
        self.assertIn("draggableHiddenBySeeded = false;", place)
        self.assertIn("new Vector3(2.5f, 1.5f, 10.0f)", self.loader)   # the position the box has always had
        self.assertEqual(self.loader.count("new Vector3(2.5f, 1.5f, 10.0f)"), 1)

    def test_the_manual_box_stays_isolated_even_with_box_on(self):
        begin = self.loader[self.loader.index("private void BeginSeededMode"):self.loader.index("private void EndSeededMode")]
        self.assertIn("Destroy(manualDynamicObstacle)", begin)
        self.assertIn("if (seededActive && isolateSeededScenarios)", self.loader)

    def test_the_legacy_npc_mover_behaviour_is_kept(self):
        mover = read("Scripts", "Robot", "NpcMover.cs")
        self.assertIn("Vector3.MoveTowards(transform.position, target, actualSpeed * Time.deltaTime)", mover)
        self.assertIn("if (specPath != null) return;", mover)

    def test_without_a_mix_every_spec_worker_walks_its_script_as_before(self):
        # ADR-065 rule R2: only a worker given a reaction leaves NpcPath
        mover = read("Scripts", "Robot", "NpcMover.cs")
        self.assertIn("if (reactive != null) StepReactive(Time.deltaTime);\n            else ApplySpecPose();",
                      mover.replace("\r\n", "\n"))
        self.assertIn("if (worker == null || worker.Reaction == null) return;", mover)
        seeded = self.loader[self.loader.index("private void OnSeededReset"):self.loader.index("private void FailSeededReset")]
        self.assertIn("out mix, out parseError", seeded)
        self.assertIn("SetupSpecScenario(entry, paths, seed, mix)", seeded)
        setup = self.loader[self.loader.index("private string SetupSpecScenario"):self.loader.index("private Vector2? RobotRosPosition")]
        self.assertIn("mix != null ? ReactiveWorker.SeededReaction(seed, i, mix) : null", setup)
        self.assertIn("if (reaction != null)", setup)
        # NpcPath, the scripted walk, is untouched by ADR-065
        self.assertNotIn("Reactive", read("Scripts", "Robot", "NpcPath.cs"))

    def test_the_reacting_worker_uses_the_harness_rules_for_space_and_sight(self):
        self.assertIn("MapGridMath.IsClear(staticMap.Spec, staticMap.Data, x, y, workerStepClearanceM)", self.loader)
        self.assertIn("public float workerStepClearanceM = 0.2f;", self.loader)   # scenario_harness.walk_free
        sees = self.loader[self.loader.index("private bool WorkerSeesRobot"):]
        # the harness's _free_line(a, b, 0.0) on the same static map, not a raycast that can pass between rack boards
        self.assertIn("MapGridMath.LineClear(staticMap.Spec, staticMap.Data, wx, wy, rx, ry)", sees)
        self.assertNotIn("Raycast", self.loader)
        grid = read("Scripts", "Ros", "MapGridMath.cs")
        self.assertIn("(spec.Cell / 2.0)", grid)                                    # samples every half cell, as RES / 2

    def test_npc_poses_are_published_here_only_as_ground_truth(self):
        self.assertIn('npcPosesTopic = "/sim/npc_poses"', self.loader)
        self.assertIn("PoseArrayMsg", self.loader)
        self.assertNotRegex(self.loader, r"Subscribe<PoseArrayMsg>")

    def test_every_new_unity_file_has_a_meta_file_with_a_unique_guid(self):
        files = [("Scripts", "Robot", "NpcPath.cs"), ("Scripts", "Robot", "ScenarioSpec.cs"),
                 ("Tests", "EditMode", "NpcPathTests.cs"), ("StreamingAssets", "scenarios.json"),
                 ("Scripts", "Robot", "ReactiveWorker.cs"), ("Tests", "EditMode", "ReactiveWorkerTests.cs"),
                 ("Tests", "EditMode", "Fixtures", "reactive_worker_golden.json")]   # ADR-065
        guids = []
        for parts in files:
            meta = read(*parts[:-1], parts[-1] + ".meta")
            m = re.search(r"^guid: ([0-9a-f]{32})$", meta, re.M)
            self.assertIsNotNone(m, parts)
            guids.append(m.group(1))
        for folder_meta in (("StreamingAssets.meta",), ("Tests", "EditMode", "Fixtures.meta")):
            folder = read(*folder_meta)
            self.assertIn("folderAsset: yes", folder)
            guids.append(re.search(r"^guid: ([0-9a-f]{32})$", folder, re.M).group(1))
        self.assertEqual(len(guids), len(set(guids)))


if __name__ == "__main__":
    unittest.main()
