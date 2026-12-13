"""ADR-069 (learn/release_eval.py): the stages and seeds fixed in the ADR, the development check and the judging rule."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import release_eval as re_  # noqa: E402


def row(sc, mix, seed, arm, contacts=0, moving=0, touched=(), classes=("reactive",), gaps=(0.4,), t=40.0, stopped=1.0,
        ok=True, holds=0, held=0.0, reasons=None):
    return {"scenario": sc, "mix": mix, "seed": seed, "arm": arm, "contacts": contacts, "contacts_moving": moving,
            "touched_classes": list(touched), "classes": list(classes), "worker_gaps": list(gaps), "t": t,
            "stopped_s": stopped, "ok": ok, "brake_holds": holds, "brake_held_s": held,
            "brake_reasons": reasons or {}, "brake_false_starts": 0}


def judged(release_change=None):
    """A full set of pairs where both arms are equal, except what release_change(row) alters on the release arm."""
    rows = []
    for sc, mix, seed, _arm in re_.tasks("judge")[::2]:
        base = row(sc, mix, seed, "base")
        rel = row(sc, mix, seed, "release")
        if release_change:
            release_change(base, rel)
        rows += [base, rel]
    return rows


class Stages(unittest.TestCase):
    def test_the_seeds_and_sizes_are_the_adrs(self):
        self.assertEqual(1200, len(re_.tasks("dev")))
        judge = re_.tasks("judge")
        self.assertEqual(26800, len(judge))
        gen = {s // 1000 for sc, _m, s, _a in judge if sc == "GEN"}
        self.assertEqual((24000, 24249), (min(gen), max(gen)))   # amendment 2
        self.assertFalse(gen & set(range(4000, 5600)), "ADR-062 used 4000-5599")
        self.assertFalse(gen & set(range(20000, 22000)), "ADR-077 uses 20000-20099 and 21000-21099")
        corner = {s for sc, _m, s, _a in judge if sc in re_.CORNERS}
        self.assertEqual((7001, 7400), (min(corner), max(corner)))


class DevCheck(unittest.TestCase):
    def test_passes_with_short_holds_and_fewer_s13_moving_contacts(self):
        rows = []
        for m in re_.MIXES:
            for s in re_.DEV_SEEDS:
                rows += [row("S-07", m, s, "base", stopped=2.0), row("S-07", m, s, "release", stopped=2.5, holds=1, held=0.6)]
                mv = 1 if s % 10 == 0 else 0
                rows += [row("S-13", m, s, "base", contacts=mv, moving=mv), row("S-13", m, s, "release")]
        rep = re_.dev_report(rows)
        self.assertTrue(rep["pass"], rep)
        self.assertEqual(0.6, rep["s07_hold_median_s"])
        self.assertEqual((30, 0), rep["s13_moving"])

    def test_fails_on_long_s07_holds(self):
        rows = []
        for m in re_.MIXES:
            for s in re_.DEV_SEEDS:
                rows += [row("S-07", m, s, "base"), row("S-07", m, s, "release", holds=1, held=2.8)]
                rows += [row("S-13", m, s, "base", contacts=1, moving=1), row("S-13", m, s, "release")]
        self.assertFalse(re_.dev_report(rows)["pass"])


class Judgement(unittest.TestCase):
    def test_equal_arms_are_not_adopted_because_safety_needs_fewer_moving_contacts(self):
        rep = re_.report(judged())
        self.assertFalse(rep["safety"])
        self.assertTrue(rep["naturalness"])
        self.assertTrue(all(e["pass"] for e in rep["efficiency"]))
        self.assertFalse(rep["adopt"])

    def test_fewer_moving_contacts_and_nothing_else_worse_is_adopted(self):
        def change(base, rel):
            if base["scenario"] in re_.CORNERS and base["seed"] % 20 == 0:
                base.update(contacts=1, contacts_moving=1)
        rep = re_.report(judged(change))
        self.assertTrue(rep["safety"], rep["p_one_sided"])
        self.assertTrue(rep["adopt"])
        self.assertIn("**Rule: ADOPT.**", re_.markdown(rep))

    def test_more_close_passes_with_reacting_workers_fail_naturalness(self):
        def change(base, rel):
            if base["scenario"] in re_.CORNERS and base["seed"] % 20 == 0:
                base.update(contacts=1, contacts_moving=1)
            if base["mix"] == "realistic" and base["scenario"] in re_.SHIPPED and base["seed"] % 10 == 0:
                rel["worker_gaps"] = [0.05]
        rep = re_.report(judged(change))
        self.assertTrue(rep["safety"])
        self.assertFalse(rep["naturalness"])
        self.assertFalse(rep["adopt"])

    def test_a_long_stop_on_one_shipped_scenario_fails_efficiency(self):
        def change(base, rel):
            if base["scenario"] in re_.CORNERS and base["seed"] % 20 == 0:
                base.update(contacts=1, contacts_moving=1)
            if base["scenario"] == "S-07":
                rel["stopped_s"] = 4.5
        rep = re_.report(judged(change))
        bad = [e["scenario"] for e in rep["efficiency"] if not e["pass"]]
        self.assertEqual(["S-07"], bad)
        self.assertFalse(rep["adopt"])

    def test_a_reacting_worker_contact_the_base_did_not_have_fails_safety(self):
        def change(base, rel):
            if base["scenario"] in re_.CORNERS and base["seed"] % 20 == 0:
                base.update(contacts=1, contacts_moving=1)
            if base["scenario"] == "S-04" and base["mix"] == "realistic" and base["seed"] == 7001:
                rel.update(contacts=1, touched_classes=["reactive"])
        rep = re_.report(judged(change))
        self.assertEqual((0, 1), rep["reacting_contacts_shipped_realistic"])
        self.assertFalse(rep["safety"])


if __name__ == "__main__":
    unittest.main()
