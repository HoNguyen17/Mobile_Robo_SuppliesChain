"""ADR-104: a person who creeps is not a wall (world_model.STILL_LETHAL).

With the switch on, a person is lethal only when the tracker's standing clock and the still clock (centre within
STILL_M) have both run STAND_LETHAL_S. A person the tracker calls standing who still edges forward is pausing.
"""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import world_model as wm
from test_world_model import RES, W, H, empty_grid, feed

ROBOT = (1.0, 3.0, 0.0)


def walk_in_then(world, grid, creep_mps, stand_s):
    """Walks in along y at 0.5 m/s, then moves on at creep_mps (0: stands) for stand_s; one scan every 0.2 s."""
    for k in range(8):
        feed(world, grid, k * 0.2, ROBOT, [(3.0, 1.5 + 0.1 * k, 0.15)])
    t, y = 1.6, 2.2
    while t < 1.6 + stand_s:
        feed(world, grid, t, ROBOT, [(3.0, y, 0.15)])
        t += 0.2
        y += creep_mps * 0.2
    return t


class StillLethalTest(unittest.TestCase):
    def setUp(self):
        self.saved = wm.STILL_LETHAL

    def tearDown(self):
        wm.STILL_LETHAL = self.saved

    def run_case(self, on, creep_mps, stand_s=wm.STAND_LETHAL_S + 1.0):
        wm.STILL_LETHAL = on
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        walk_in_then(world, grid, creep_mps, stand_s)
        tracks = [tr for tr in world.tracks if tr.confirmed]
        self.assertEqual(len(tracks), 1)
        tr = tracks[0]
        self.assertFalse(tr.moving)                     # the tracker calls them standing in every case
        return world, tr

    def test_the_switch_is_built_off(self):
        self.assertFalse(self.saved)

    def test_off_a_person_who_creeps_is_lethal_as_before(self):
        world, tr = self.run_case(False, 0.07)
        self.assertIn(tr.id, [p.id for p in world.standing_people()])

    def test_on_a_person_who_creeps_is_pausing_not_lethal(self):
        world, tr = self.run_case(True, 0.07)
        self.assertNotIn(tr.id, [p.id for p in world.standing_people()])
        self.assertIn(tr.id, [p.id for p in world.pausing_people()])
        self.assertNotIn(world.cell_of(tr.x, tr.y), set(world.obstacle_cells()))

    def test_on_a_person_who_truly_stands_is_lethal_as_before(self):
        world, tr = self.run_case(True, 0.0)
        self.assertIn(tr.id, [p.id for p in world.standing_people()])
        self.assertNotIn(tr.id, [p.id for p in world.pausing_people()])
        self.assertIn(world.cell_of(tr.x, tr.y), set(world.obstacle_cells()))

    def test_on_and_off_agree_for_a_short_pause(self):
        for on in (False, True):
            with self.subTest(on=on):
                world, tr = self.run_case(on, 0.0, stand_s=1.0)
                self.assertEqual(world.standing_people(), [])

    def test_on_the_history_is_kept_without_keep_still(self):
        wm.STILL_LETHAL = True
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        self.assertFalse(world.keep_still)
        walk_in_then(world, grid, 0.0, wm.STAND_LETHAL_S + 1.0)
        tr = [p for p in world.tracks if p.confirmed][0]
        self.assertGreaterEqual(world.still_s(tr), wm.STAND_LETHAL_S)


if __name__ == "__main__":
    unittest.main()
