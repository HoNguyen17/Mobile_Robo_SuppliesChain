"""Source checks on the Unity side of ADR-070 (workers shown by class, /sim/workers), ADR-071 (the human-driven
worker) and ADR-088 (worker body, walkway workers, arm zone). Nothing here runs Unity: the C# is compiled and its
EditMode tests run in the editor."""
import os
import re
import unittest

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(TEST_DIR, "..", "..", ".."))
ASSETS = os.path.join(REPO, "WarehouseProjectURP", "Assets")


def read(*parts):
    with open(os.path.join(ASSETS, *parts), "r", encoding="utf-8") as f:
        return f.read()


def guid(*parts):
    m = re.search(r"^guid: ([0-9a-f]{32})$", read(*parts[:-1], parts[-1] + ".meta"), re.M)
    return m.group(1) if m else None


class WorkersByClassSourceTest(unittest.TestCase):
    """ADR-070."""

    def setUp(self):
        self.loader = read("Scripts", "Ros", "ScenarioLoader.cs")
        self.look = read("Scripts", "Robot", "WorkerLook.cs")

    def test_the_loader_publishes_sim_workers_as_a_string_and_never_reads_it(self):
        self.assertIn('workersTopic = "/sim/workers"', self.loader)
        self.assertIn("RegisterPublisher<StringMsg>(workersTopic)", self.loader)
        self.assertIn("WorkerFeed.ToJson(", self.loader)
        self.assertNotRegex(self.loader, r"Subscribe<[^>]+>\(\s*workersTopic")
        self.assertIn("workersRateHz = 10f", self.loader)

    def test_each_spec_worker_is_coloured_by_its_class_when_spawned(self):
        body = self.loader[self.loader.index("private string SetupSpecScenario"):self.loader.index("// ---- ADR-065: what a")]
        self.assertIn("WorkerLook.Apply(npc, mover.WorkerClass)", body)
        # after the reaction is set, so the class is the drawn one
        self.assertLess(body.index("mover.InitReactive("), body.index("WorkerLook.Apply("))

    def test_the_marker_changes_nothing_the_robot_senses(self):
        self.assertIn("c.enabled = false", self.look)
        self.assertIn("Object.Destroy(c)", self.look)
        self.assertNotIn("Raycast", self.look)
        for hexcode in ("0x00, 0x9E, 0x73", "0xE6, 0x9F, 0x00", "0xCC, 0x79, 0xA7", "0x00, 0x72, 0xB2"):   # Okabe-Ito
            self.assertIn(hexcode, self.look)

    def test_the_new_files_have_meta_files_with_unique_guids(self):
        files = [("Scripts", "Robot", "WorkerLook.cs"), ("Scripts", "Ros", "WorkerFeed.cs"),
                 ("Tests", "EditMode", "WorkerFeedTests.cs")]
        guids = [guid(*f) for f in files]
        self.assertNotIn(None, guids)
        self.assertEqual(len(guids), len(set(guids)))


class HumanDrivenWorkerSourceTest(unittest.TestCase):
    """ADR-071."""

    def setUp(self):
        self.avatar = read("Scripts", "Robot", "HumanAvatar.cs")
        self.switch = read("Scripts", "Robot", "AvatarModeSwitch.cs")
        self.loader = read("Scripts", "Ros", "ScenarioLoader.cs")
        self.reporter = read("Scripts", "Ros", "CollisionReporter.cs")

    def test_the_avatar_is_built_like_a_scripted_worker(self):
        spawn = self.avatar[self.avatar.index("public static HumanAvatar Spawn"):self.avatar.index("public void SetDriven")]
        for text in ("CreatePrimitive(PrimitiveType.Capsule)", 'go.tag = "NPC"', "rb.isKinematic = true",
                     "rb.useGravity = false", "float width = 2f * radiusM * worldScale",
                     "new Vector3(width, 2.0f, width)"):
            self.assertIn(text, spawn)
        self.assertIn("float width = 2f * spec.radius_m * WorldScale", self.loader)       # the spec workers' shape
        self.assertIn('return "human"', self.avatar)
        self.assertIn("MaxSpeedMps = 1.3f", read("Scripts", "Robot", "AvatarMotion.cs"))

    def test_the_lidar_sees_it_and_the_map_leaves_it_out(self):
        # the lidar casts against every non-trigger collider on the default layers; the avatar's capsule collider stays
        # a non-trigger on the Default layer
        scanner = read("Scripts", "Ros", "LaserScanner.cs")
        self.assertIn("QueryTriggerInteraction.Ignore", scanner)
        self.assertIn("hitLayers = Physics.DefaultRaycastLayers", read("Scripts", "Ros", "LaserScanPublisher.cs"))
        self.assertNotIn("isTrigger", self.avatar)
        self.assertNotIn(".layer", self.avatar)
        # the map keeps only colliders owned by a static PhysicalBody; the avatar has none
        self.assertIn("if (owner == null || !owner.isStatic) continue;", read("Scripts", "Ros", "WarehouseMapPublisher.cs"))
        self.assertNotIn("AddComponent<PhysicalBody>", self.avatar)

    def test_the_avatar_lives_outside_the_container_every_reset_destroys(self):
        spawn = self.loader[self.loader.index("private void SpawnHumanAvatar"):self.loader.index("private bool AvatarDriven")]
        self.assertIn("HumanAvatar.Spawn(", spawn)
        self.assertNotIn("scenarioObstacleContainer", spawn)
        self.assertIn("if (enableHumanAvatar) SpawnHumanAvatar();", self.loader)
        # on /sim/npc_poses and /sim/workers only while driven
        # ADR-088: WorkersRunning = a seeded run or the operations scene's walkway workers
        self.assertIn("if (WorkersRunning || AvatarDriven)", self.loader)
        self.assertIn("private bool WorkersRunning { get { return seededActive || ambientActive; } }", self.loader)
        workers = self.loader[self.loader.index("private void PublishWorkers"):self.loader.index("private void ResetRobotPose")]
        self.assertIn('new WorkerState("human", avatar.WorkerClass', workers)

    def test_a_contact_with_the_avatar_names_the_human_class(self):
        self.assertIn("hit.GetComponentInParent<HumanAvatar>()", self.reporter)
        self.assertIn("if (human != null) workerClass = human.WorkerClass;", self.reporter)
        self.assertNotIn("?.WorkerClass", self.reporter)   # ?. skips Unity's destroyed-object check

    def test_f2_toggles_and_mutes_the_camera_and_the_navigator_keys(self):
        self.assertIn("toggleKey = KeyCode.F2", self.switch)
        self.assertIn("respawnKey = KeyCode.R", self.switch)
        self.assertIn('GetType().Name == "SimpleCameraController"', self.switch)
        self.assertIn("navigator.enableDebugKeys = false", self.switch)
        self.assertIn("navigator.enableDebugKeys = navigatorKeysWere", self.switch)

    def test_all_new_files_have_meta_files_with_unique_guids(self):
        files = [("Scripts", "Robot", n) for n in ("WorkerLook.cs", "AvatarMotion.cs", "HumanAvatar.cs",
                                                   "AvatarModeSwitch.cs", "FollowCamera.cs")]
        files += [("Scripts", "Ros", "WorkerFeed.cs"), ("Tests", "EditMode", "WorkerFeedTests.cs"),
                  ("Tests", "EditMode", "AvatarMotionTests.cs")]
        guids = [guid(*f) for f in files]
        self.assertNotIn(None, guids)
        self.assertEqual(len(guids), len(set(guids)))
        others = set()
        for root, _dirs, names in os.walk(os.path.join(ASSETS, "Scripts")):
            for n in names:
                if n.endswith(".meta"):
                    with open(os.path.join(root, n), encoding="utf-8", errors="replace") as f:
                        m = re.search(r"^guid: ([0-9a-f]{32})$", f.read(), re.M)
                    if m:
                        others.add((m.group(1), os.path.join(root, n)))
        by_guid = {}
        for g, path in others:
            by_guid.setdefault(g, []).append(path)
        self.assertEqual([p for p in by_guid.values() if len(p) > 1], [])


class WorkerLookAndArmZoneSourceTest(unittest.TestCase):
    """ADR-088: the teammate's worker body on our workers, the walkway workers and the arm zone of the operations scene."""

    def setUp(self):
        self.loader = read("Scripts", "Ros", "ScenarioLoader.cs")
        self.skin = read("Scripts", "Robot", "WorkerSkin.cs")
        self.zone = read("Scripts", "Ros", "ArmZone.cs")
        self.mover = read("Scripts", "Robot", "NpcMover.cs")

    def test_the_body_adds_no_collider_and_hides_only_the_renderer(self):
        self.assertNotRegex(self.skin, r"AddComponent<\w*Collider>")
        self.assertIn("AddComponent<MeshFilter>().sharedMesh = MeshOf(type)", self.skin)
        self.assertEqual(self.skin.count("CreatePrimitive("), 1)   # only the mesh source in MeshOf; parts are never primitives
        self.assertIn("if (c != null) c.enabled = false;", self.skin)        # the mesh source's collider, at once
        self.assertIn("body.enabled = false", self.skin)
        self.assertNotRegex(self.zone, r"AddComponent<\w*Collider>")

    def test_the_operations_scene_parts_need_a_manipulator_carrier(self):
        setup = self.loader[self.loader.index("private void SetupOperationsScene"):self.loader.index("private void StartAmbientWorkers")]
        self.assertIn("if (GetComponent<ManipulatorCarrier>() == null) return;", setup)
        self.assertIn("if (armZone != null) mover.SetKeepOut(ArmZoneRadius);", self.loader)
        self.assertEqual(self.loader.count("SetKeepOut("), 1)
        self.assertEqual(self.loader.count("AddComponent<ArmZone>()"), 1)

    def test_a_worker_waits_only_with_the_robot_in_sight_and_after_its_first_step(self):
        waits = self.mover[self.mover.index("private bool WaitsForZone"):self.mover.index("private void LookWhileHolding")]
        for text in ("keepOutRadiusM == null", "!reactive.HasStarted", "ReactiveWorker.SightM", "lineOfSight("):
            self.assertIn(text, waits)

    def test_the_new_files_have_meta_files_with_unique_guids(self):
        files = [("Scripts", "Robot", "WorkerSkin.cs"), ("Scripts", "Robot", "KeepOutZone.cs"),
                 ("Scripts", "Ros", "ArmZone.cs"), ("Tests", "EditMode", "WorkerSkinAndZoneTests.cs"),
                 ("StreamingAssets", "ops_workers.json")]
        guids = [guid(*f) for f in files]
        self.assertNotIn(None, guids)
        self.assertEqual(len(guids), len(set(guids)))

if __name__ == "__main__":
    unittest.main()
