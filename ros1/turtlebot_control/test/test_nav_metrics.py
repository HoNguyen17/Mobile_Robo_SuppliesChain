"""ADR-042: the measures of human-like navigation, on synthetic traces whose answers are known by construction."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import nav_metrics as nm

DT = 0.05


def straight(v=0.25, t_end=20.0, y=0.0, stop=None):
    """Robot poses driving +x at speed v from x=0; stop=(t0, t1) holds still in between."""
    poses, x, t = [], 0.0, 0.0
    while t <= t_end + 1e-9:
        poses.append((round(t, 3), x, y, 0.0))
        if not (stop and stop[0] <= t < stop[1]):
            x += v * DT
        t += DT
    return poses


def walker(x0, y0, vx, vy, t_end=20.0, t_start=0.0):
    out, t = [], t_start
    while t <= t_end + 1e-9:
        out.append((round(t, 3), [(x0 + vx * (t - t_start), y0 + vy * (t - t_start))]))
        t += DT
    return out


ROUTE = [(0.0, 0.0), (10.0, 0.0)]


class TimeToCollisionTest(unittest.TestCase):
    def test_closing_head_on(self):
        self.assertAlmostEqual(nm.time_to_collision((2.0, 0.0), (-1.0, 0.0), 0.4), 1.6)

    def test_moving_apart_or_missing_is_never(self):
        self.assertEqual(nm.time_to_collision((2.0, 0.0), (1.0, 0.0), 0.4), math.inf)
        self.assertEqual(nm.time_to_collision((2.0, 1.0), (-1.0, 0.0), 0.4), math.inf)

    def test_already_touching_is_zero(self):
        self.assertEqual(nm.time_to_collision((0.3, 0.0), (1.0, 0.0), 0.4), 0.0)


class ContactTest(unittest.TestCase):
    def test_a_contact_while_driving_is_the_robots_a_contact_while_standing_is_not(self):
        poses = straight(stop=(5.0, 10.0))
        self.assertEqual(nm.classify_contacts([2.0, 7.0], poses), (1, 1))

    def test_a_push_on_a_standing_robot_is_not_the_robots_contact(self):
        # the robot was told to stand still; the worker's push moves its pose at the contact (Unity S-06)
        poses = [(k * DT, 1.0 + (0.3 * (k * DT - 5.0) if k * DT > 5.0 else 0.0), 0.0, 0.0) for k in range(200)]
        cmds = [(k * DT, 0.0, 0.0) for k in range(200)]
        self.assertEqual(nm.classify_contacts([5.1], poses), (1, 0))          # by the pose: wrongly "moving"
        self.assertEqual(nm.classify_contacts([5.1], poses, cmds), (0, 1))    # by the command: standing
        driving = [(k * DT, 0.2, 0.0) for k in range(200)]
        self.assertEqual(nm.classify_contacts([5.1], poses, driving), (1, 0))

    def test_contacts_are_found_in_the_traces_once_per_overlap(self):
        poses = straight(v=0.0, t_end=10.0)
        workers = walker(2.0, 0.0, -0.5, 0.0, t_end=10.0)    # walks through the standing robot
        events = nm.contact_events(poses, workers)
        self.assertEqual(len(events), 1)
        self.assertEqual(nm.classify_contacts(events, poses), (0, 1))


class SmoothnessTest(unittest.TestCase):
    def test_turn_reversals_and_spinning(self):
        cmds = [(k * DT, 0.0, 0.8 if (k // 10) % 2 == 0 else -0.8) for k in range(40)]
        s = nm.smoothness(cmds)
        self.assertEqual(s["reversals"], 3)
        self.assertAlmostEqual(s["spin_s"], 39 * DT, places=6)
        self.assertGreater(s["ang_acc_p95"], 10.0)            # a 1.6 rad/s jump in 50 ms

    def test_spin_near_counts_only_a_worker_close_and_ahead(self):
        # ADR-064: the robot stands at x = 0 and turns on the spot for 2 s (t 0 to 2), then for 2 s more (t 4 to 6)
        poses = straight(v=0.0, t_end=8.0)
        cmds = [(p[0], 0.0, 0.8 if (p[0] < 2.0 - 1e-9 or 4.0 - 1e-9 <= p[0] < 6.0 - 1e-9) else 0.0) for p in poses]
        self.assertAlmostEqual(nm.smoothness(cmds)["spin_s"], 4.0, delta=0.06)
        ahead = walker(2.0, 0.3, 0.0, 0.0, t_end=8.0)                       # 2 m ahead along the route, all along
        self.assertAlmostEqual(nm.spin_near(cmds, poses, ahead, ROUTE)["spin_near_s"], 4.0, delta=0.06)
        behind = walker(-2.0, 0.3, 0.0, 0.0, t_end=8.0)
        self.assertEqual(nm.spin_near(cmds, poses, behind, ROUTE)["spin_near_s"], 0.0)
        far = walker(4.0, 0.0, 0.0, 0.0, t_end=8.0)                          # ahead, but beyond 3 m
        self.assertEqual(nm.spin_near(cmds, poses, far, ROUTE)["spin_near_s"], 0.0)
        late = walker(2.0, 0.3, 0.0, 0.0, t_end=8.0, t_start=3.0)            # arrives between the two turns
        self.assertAlmostEqual(nm.spin_near(cmds, poses, late, ROUTE)["spin_near_s"], 2.0, delta=0.06)
        self.assertIn("spin_near_s", nm.summarize(poses, cmds, ahead, ROUTE))

    def test_a_steady_drive_is_smooth(self):
        s = nm.smoothness([(k * DT, 0.25, 0.1) for k in range(40)])
        self.assertEqual((s["reversals"], s["spin_s"], s["ang_acc_rms"], s["lin_jerk_rms"]), (0, 0.0, 0.0, 0.0))

    def test_no_difference_across_a_gap_in_the_commands(self):
        s = nm.smoothness([(0.0, 0.0, 0.0), (1.0, 0.0, 1.0)])
        self.assertEqual(s["ang_acc_rms"], 0.0)


class StopsTest(unittest.TestCase):
    def test_one_stop_of_two_seconds(self):
        s = nm.stops(straight(stop=(5.0, 7.0)))
        self.assertEqual(s["stops_n"], 1)
        self.assertAlmostEqual(s["stopped_s"], 2.0, delta=0.3)

    def test_driving_through_has_no_stop(self):
        self.assertEqual(nm.stops(straight())["stops_n"], 0)


class EncounterTest(unittest.TestCase):
    def test_head_on_passed_on_the_right(self):
        enc = nm.encounters(straight(), walker(6.0, 0.6, -0.5, 0.0), ROUTE)
        self.assertEqual(len(enc), 1)
        self.assertEqual(enc[0]["kind"], "head_on")
        self.assertEqual(enc[0]["keep_right"], 1.0)           # the worker was on the robot's left

    def test_head_on_passed_on_the_left(self):
        enc = nm.encounters(straight(), walker(6.0, -0.6, -0.5, 0.0), ROUTE)
        self.assertEqual(enc[0]["keep_right"], 0.0)

    def test_crossing_behind_the_worker(self):
        # the worker crosses x = 2 at t = 4 s, the robot gets there at t = 8 s: it passes behind
        enc = nm.encounters(straight(), walker(2.0, -2.0, 0.0, 0.5), ROUTE)
        self.assertEqual(enc[0]["kind"], "crossing")
        self.assertEqual(enc[0]["behind"], 1.0)

    def test_far_workers_are_no_encounter(self):
        self.assertEqual(nm.encounters(straight(), walker(5.0, 3.0, 0.0, 0.0), ROUTE), [])

    def test_slowing_early_is_a_reaction_ahead_of_the_closest_approach(self):
        worker = walker(5.0, 0.6, 0.0, 0.0)                    # standing beside the route at x = 5
        late = nm.encounters(straight(), worker, ROUTE)[0]
        early = nm.encounters(straight(stop=(8.0, 10.0)), worker, ROUTE)[0]   # stops 3 m before it
        self.assertEqual(late["reaction_lead_s"], 0.0)          # never slowed down
        self.assertGreater(early["reaction_lead_s"], 3.0)


class SummaryTest(unittest.TestCase):
    def test_one_flat_row_with_every_column(self):
        poses = straight()
        row = nm.summarize(poses, [(p[0], 0.25, 0.0) for p in poses], walker(6.0, 0.6, -0.5, 0.0), ROUTE)
        self.assertEqual(set(nm.COLUMNS) - set(row), set())
        self.assertEqual(row["contacts_moving"] + row["contacts_standing"], 0)
        self.assertAlmostEqual(row["detour_ratio"], 0.5, places=2)   # 5 m driven of a 10 m route
        self.assertEqual((row["headon_n"], row["headon_keep_right"]), (1, 1))
        self.assertEqual(row["min_ttc_s"], nm.TTC_CAP_S)                 # 0.6 m to the side: never on a collision course
        self.assertGreater(row["personal_space_s"], 0.0)               # passed with a 0.19 m gap

    def test_a_worker_on_the_robots_line_has_a_short_time_to_collision(self):
        poses = straight(stop=(6.0, 20.0))                              # stops 1.5 m before a standing worker
        row = nm.summarize(poses, [], walker(3.0, 0.1, 0.0, 0.0), ROUTE)
        self.assertLess(row["min_ttc_s"], 5.0)
        self.assertEqual(row["contacts_moving"], 0)


if __name__ == "__main__":
    unittest.main()
