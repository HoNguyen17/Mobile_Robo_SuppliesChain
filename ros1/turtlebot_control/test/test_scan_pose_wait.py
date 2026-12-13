"""ADR-087: a scan waits for a pose stamped at or after it, so it is projected from the interpolated pose."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

from planner_core import SCAN_POSE_WAIT_S, PoseBuffer, pose_covers  # noqa: E402

NODE = os.path.join(HERE, "..", "scripts", "planner_node.py")


class TestPoseCovers(unittest.TestCase):
    def test_empty_buffer_does_not_cover(self):
        self.assertFalse(pose_covers(PoseBuffer(), 1.0))

    def test_a_pose_after_the_scan_covers_it(self):
        b = PoseBuffer()
        b.add(1.000, 0.0, 0.0, 0.0)
        self.assertFalse(pose_covers(b, 1.020))
        b.add(1.033, 0.0, 0.0, 0.033)
        self.assertTrue(pose_covers(b, 1.020))
        self.assertTrue(pose_covers(b, 1.033))

    def test_waiting_turns_the_latest_pose_into_the_interpolated_one(self):
        # turning at 1 rad/s: a scan at 1.020 s projected from the pose at 1.000 s is 0.020 rad off; once the pose
        # at 1.033 s has arrived the buffer interpolates the yaw at 1.020 s
        b = PoseBuffer()
        b.add(1.000, 0.0, 0.0, 1.000)
        self.assertAlmostEqual(b.at(1.020)[2], 1.000)          # as launched: the older latest pose
        b.add(1.033, 0.0, 0.0, 1.033)
        self.assertAlmostEqual(b.at(1.020)[2], 1.020, places=6)

    def test_the_wait_is_bounded(self):
        self.assertLessEqual(SCAN_POSE_WAIT_S, 0.1)


class TestNodeSource(unittest.TestCase):
    def setUp(self):
        with open(NODE, encoding="utf-8") as f:
            self.src = f.read()

    def test_on_by_default_since_adopted(self):
        # ADR-087 adopted 2026-12-08: the node waits unless ~wait_scan_pose is false.
        self.assertIn('self._get_param_cached("~wait_scan_pose", True)', self.src)

    def test_both_navigation_launches_pass_the_wait_on(self):
        import xml.etree.ElementTree as ET
        launch = os.path.join(os.path.dirname(NODE), "..", "launch")
        for name, planner in (("navigation.launch", "astar_planner"), ("navigation_dstar.launch", "dstar_planner")):
            root = ET.parse(os.path.join(launch, name)).getroot()
            args = {a.get("name"): a.get("default") for a in root.findall("arg")}
            self.assertEqual(args.get("wait_scan_pose"), "true", name)
            node = next(n for n in root.findall("node") if n.get("name") == planner)
            params = {p.get("name"): p.get("value") for p in node.findall("param")}
            self.assertEqual(params.get("wait_scan_pose"), "$(arg wait_scan_pose)", name)

    def test_waits_only_for_its_own_pose_and_never_longer_than_the_bound(self):
        self.assertIn("pose_covers(self.poses, t_scan)", self.src)
        self.assertIn("time.time() - start < SCAN_POSE_WAIT_S", self.src)


if __name__ == "__main__":
    unittest.main()
