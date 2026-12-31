"""recovery.py (ADR-034): wait, clear, back up, replan; give up after three cycles."""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import recovery as rec


def run(r, seconds, blocked=True, rear_free=True, t0=0.0, dt=0.05):
    acts = []
    t = t0
    while t < t0 + seconds - 1e-9:
        acts.append(r.update(blocked, t, rear_free))
        t += dt
    return acts, t


class RecoveryTest(unittest.TestCase):
    def test_a_hold_that_clears_by_itself_needs_no_action(self):
        r = rec.Recovery()
        acts, t = run(r, 3.0)
        self.assertEqual(set(acts), {rec.HOLD})
        self.assertEqual(r.update(False, t, True), rec.NONE)
        self.assertEqual(r.cycles, 0)

    def test_one_cycle_waits_clears_backs_up_and_replans(self):
        r = rec.Recovery()
        acts, t = run(r, rec.WAIT_S + 0.1 + rec.BACKUP_S + 0.2)
        order = [a for k, a in enumerate(acts) if k == 0 or a != acts[k - 1]]
        self.assertEqual(order[:5], [rec.HOLD, rec.CLEAR, rec.BACKUP, rec.REPLAN, rec.HOLD])
        self.assertEqual(acts.count(rec.CLEAR), 1)
        self.assertEqual(acts.count(rec.REPLAN), 1)
        backing = acts.count(rec.BACKUP) * 0.05 * abs(rec.BACKUP_V)
        self.assertAlmostEqual(backing, 0.2, delta=0.02)
        self.assertEqual(r.cycles, 1)

    def test_no_backing_up_into_something_behind(self):
        r = rec.Recovery()
        acts, _ = run(r, rec.WAIT_S + 0.2, rear_free=False)
        self.assertNotIn(rec.BACKUP, acts)
        self.assertIn(rec.REPLAN, acts)

    def test_waiting_for_a_person_never_backs_up(self):
        r = rec.Recovery()
        acts = []
        t = 0.0
        while t < rec.WAIT_S + 0.5:
            acts.append(r.update(True, t, True, may_back_up=False))   # ADR-042: a yield, not the protective field
            t += 0.05
        self.assertNotIn(rec.BACKUP, acts)
        self.assertIn(rec.REPLAN, acts)

    def test_backing_up_ends_once_the_way_ahead_is_free(self):
        r = rec.Recovery()
        acts, t = run(r, rec.WAIT_S + 0.2)                  # held, cleared, now backing up
        self.assertEqual(acts[-1], rec.BACKUP)
        self.assertEqual(r.update(False, t, True), rec.REPLAN)   # the field cleared after a few centimetres

    def test_it_gives_up_after_three_cycles(self):
        r = rec.Recovery()
        acts, _ = run(r, 3 * (rec.WAIT_S + rec.BACKUP_S + 0.3) + 1.0)
        self.assertIn(rec.ABORT, acts)
        self.assertEqual(r.cycles, rec.MAX_CYCLES)
        r.reset()
        self.assertEqual((r.cycles, r.phase), (0, rec.NONE))

    def test_rear_is_free(self):
        self.assertTrue(rec.rear_is_free([(1.0, 0.0), (-1.0, 0.0)]))
        self.assertFalse(rec.rear_is_free([(-0.4, 0.1)]))     # 0.14 m behind the footprint
        self.assertTrue(rec.rear_is_free([(-0.4, 0.5)]))      # beside, not behind

    def test_the_log_line_ab_run_counts(self):
        self.assertTrue(rec.describe(rec.CLEAR, 0).startswith("Recovery cycle 1"))
        self.assertIsNone(rec.describe(rec.HOLD, 0))

    def test_one_nav_event_per_counted_recovery_cycle(self):
        # /nav/event (architecture.md section 5) fires on exactly the steps whose log line ab_run counts
        r = rec.Recovery()
        acts, _ = run(r, 40.0, rear_free=False)
        events = [rec.event(a, c, 1.5) for a, c in zip(acts, range(len(acts)))]
        counted = [a for a in acts if (rec.describe(a, 0) or "").startswith("Recovery cycle")]
        self.assertEqual(sum(e is not None for e in events), len(counted))
        self.assertGreater(len(counted), 0)
        self.assertEqual(rec.event(rec.CLEAR, 0, 12.3456), {"type": "recovery", "sim_time_s": 12.346, "cycle": 1})
        for a in (rec.NONE, rec.HOLD, rec.BACKUP, rec.REPLAN, rec.ABORT):
            self.assertIsNone(rec.event(a, 0, 0.0))



class PeopleWaitTest(unittest.TestCase):
    """PEOPLE_WAIT (development, off): a hold for a person does not run the recovery timer."""
    def setUp(self):
        self.old = rec.PEOPLE_WAIT

    def tearDown(self):
        rec.PEOPLE_WAIT = self.old

    def hold(self, r, seconds, person, t0=0.0, dt=0.05):
        acts, t = [], t0
        while t < t0 + seconds - 1e-9:
            acts.append(r.update(True, t, True, may_back_up=False, person=person))
            t += dt
        return acts, t

    def test_off_by_default_and_then_unchanged(self):
        self.assertFalse(rec.PEOPLE_WAIT)
        acts, _ = self.hold(rec.Recovery(), rec.WAIT_S + 0.2, person=True)
        self.assertIn(rec.CLEAR, acts)

    def test_a_long_wait_for_a_person_never_clears_or_aborts(self):
        rec.PEOPLE_WAIT = True
        r = rec.Recovery()
        acts, _ = self.hold(r, 4 * rec.WAIT_S * rec.MAX_CYCLES, person=True)
        self.assertEqual(set(acts), {rec.HOLD})
        self.assertEqual(r.cycles, 0)

    def test_a_static_hold_after_a_person_hold_waits_its_own_full_time(self):
        rec.PEOPLE_WAIT = True
        r = rec.Recovery()
        _, t = self.hold(r, rec.WAIT_S - 0.5, person=True)
        acts, t2 = self.hold(r, rec.WAIT_S - 0.1, person=False, t0=t)
        self.assertEqual(set(acts), {rec.HOLD})          # not cleared 0.5 s into the static hold
        acts, _ = self.hold(r, 0.3, person=False, t0=t2)
        self.assertIn(rec.CLEAR, acts)

    def test_the_person_hold_reason_is_the_speed_layers(self):
        import motion_control as mc
        self.assertEqual(mc.YIELD_HOLD, "yielding to a worker")


if __name__ == "__main__":
    unittest.main()
