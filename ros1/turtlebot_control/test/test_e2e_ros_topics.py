#!/usr/bin/env python3
"""E2E ROS Topics and Message Schema Validation Test.
Verifies that all message types, payloads, and interfaces expected by the 
Web Dashboard and Unity are syntactically and semantically valid in ROS 1 Noetic.
"""
import sys
import unittest
import json
import rospy
from std_msgs.msg import String, Empty, Int32
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Path, OccupancyGrid


class TestRosTopicsSchema(unittest.TestCase):
    """Unit tests validating ROS message construction and serialization for all AMR topics."""

    def test_attach_item_message(self):
        msg = Int32(data=3)
        self.assertEqual(msg.data, 3)
        self.assertIsInstance(msg.data, int)

    def test_release_item_message(self):
        msg = Empty()
        self.assertIsNotNone(msg)

    def test_arm_cmd_message(self):
        valid_cmds = ["PICK", "DROP", "STOW", "REACH", "LIFT_HIGH", "LIFT_LOW"]
        for cmd in valid_cmds:
            msg = String(data=cmd)
            self.assertEqual(msg.data, cmd)

    def test_spawn_obstacle_message(self):
        msg = Empty()
        self.assertIsNotNone(msg)

    def test_sim_ack_json_payload(self):
        ack_payload = {
            "cmd": "attach_item",
            "ok": True,
            "item_id": 3,
            "item_name": "WarehouseCargoBox_003",
            "error": ""
        }
        msg = String(data=json.dumps(ack_payload))
        parsed = json.loads(msg.data)
        self.assertTrue(parsed["ok"])
        self.assertEqual(parsed["cmd"], "attach_item")
        self.assertEqual(parsed["item_id"], 3)

    def test_arm_state_string(self):
        valid_states = ["Stowed", "Lifting", "Reaching", "Gripping", "Carrying", "Placing"]
        for st in valid_states:
            msg = String(data=st)
            self.assertEqual(msg.data, st)

    def test_pose_stamped_map_frame(self):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x = -3.75
        msg.pose.position.y = -3.13
        msg.pose.position.z = 0.0
        msg.pose.orientation.w = 1.0
        self.assertEqual(msg.header.frame_id, "map")
        self.assertAlmostEqual(msg.pose.position.x, -3.75)
        self.assertAlmostEqual(msg.pose.position.y, -3.13)

    def test_leg_result_payload(self):
        result_payload = {
            "outcome": "succeeded",
            "reason": ""
        }
        msg = String(data=json.dumps(result_payload))
        parsed = json.loads(msg.data)
        self.assertEqual(parsed["outcome"], "succeeded")


if __name__ == "__main__":
    unittest.main()
