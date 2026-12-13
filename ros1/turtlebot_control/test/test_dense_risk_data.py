"""ADR-053: the labels written after a run, and the open-loop scoring of the gate on recorded runs."""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import dense_risk_data as dr  # noqa: E402

P_SAVE = [0.0, 0.1, 0.2, 0.4, 0.5]


def run(p, y=None, lead=None, dt=0.2):
    n = len(p)
    return (np.arange(n) * dt, np.asarray(p, float), np.zeros(n, int) if y is None else np.asarray(y),
            np.full(n, np.inf) if lead is None else np.asarray(lead, float))


class Labels(unittest.TestCase):
    def test_a_contact_within_the_horizon_after_the_decision(self):
        y, lead = dr.label_decisions([0.0, 5.0, 9.0, 12.0], [10.0])
        self.assertEqual(list(y), [0, 1, 1, 0])          # 10 s later is too late; at or after the contact: no
        self.assertAlmostEqual(float(lead[1]), 5.0)
        self.assertAlmostEqual(float(lead[2]), 1.0)
        self.assertTrue(np.isinf(lead[0]))

    def test_the_first_contact_after_counts(self):
        y, lead = dr.label_decisions([0.0], [3.0, 6.0])
        self.assertEqual(int(y[0]), 1)
        self.assertAlmostEqual(float(lead[0]), 3.0)

    def test_without_contacts_no_danger(self):
        y, _lead = dr.label_decisions([0.0, 1.0], [])
        self.assertEqual(list(y), [0, 0])

    def test_the_held_maps_are_never_drawn(self):
        jobs = dr.jobs_for(3000, seed=1)
        self.assertFalse([m for m, _k, _mode in jobs if m in dr.HELD_MAPS])
        self.assertTrue(all(1000 <= m < 2000 for m, _k, _mode in jobs))


class Gate(unittest.TestCase):
    def test_persistence_and_the_window(self):
        r = run([0.9] * 10 + [0.0] * 30 + [0.9] * 10)          # two alarms, far apart
        out = dr.simulate_gate([r], tau=0.5, k=3, p_save=P_SAVE, p_cause=0.03)
        self.assertEqual(out["actions"], 2)
        self.assertEqual(out["false"], 2)
        self.assertAlmostEqual(out["caused"], 0.06)
        self.assertEqual(out["false_in_calm"], 2)
        out = dr.simulate_gate([run([0.9, 0.9, 0.0, 0.9, 0.9])], tau=0.5, k=3, p_save=P_SAVE, p_cause=0.03)
        self.assertEqual(out["actions"], 0)                      # never 3 in a row

    def test_one_action_per_window(self):
        out = dr.simulate_gate([run([0.9] * 40)], tau=0.5, k=1, p_save=P_SAVE, p_cause=0.03)   # 8 s of alarm
        self.assertEqual(out["actions"], 1)

    def test_a_true_action_saves_by_its_lead(self):
        r = run([0.1, 0.9], y=[1, 1], lead=[4.0, 3.5])
        out = dr.simulate_gate([r], tau=0.5, k=1, p_save=P_SAVE, p_cause=0.03)
        self.assertEqual(out["true"], 1)
        self.assertAlmostEqual(out["saved"], 0.4)                # the 3 to 5 s bin
        self.assertEqual(out["calm_runs"], 0)

    def test_a_gap_breaks_the_streak(self):
        t = np.array([0.0, 0.2, 2.0, 2.2])
        r = (t, np.array([0.9] * 4), np.zeros(4, int), np.full(4, np.inf))
        out = dr.simulate_gate([r], tau=0.5, k=3, p_save=P_SAVE, p_cause=0.03)
        self.assertEqual(out["actions"], 0)


if __name__ == "__main__":
    unittest.main()
