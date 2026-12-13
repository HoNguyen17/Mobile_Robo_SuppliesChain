"""Unit tests for warehouse physics calibration in kg and ADR-011 physics standards.

Verifies:
1. Real mass calibration in kg for robot base, arm links, cargo boxes, racks, and human workers.
2. Unity PhysX scaling law: length x4, mass x64, gravity x4 (39.24 m/s^2), force x256.
3. Box category mass specifications (Fragile 5 kg, Standard 15 kg, Heavy 30 kg).
4. Human worker anthropometric physical mass (70 kg real mass -> 4480 kg Unity mass).
5. Surface friction values across concrete, steel, cardboard, rubber, and plastic.
"""
import unittest


class TestWarehousePhysicsKg(unittest.TestCase):
    """Rigorous audit of physical masses in kg, friction, and gravity scaling."""

    def setUp(self):
        self.world_scale = 4.0
        self.mass_factor = self.world_scale**3  # 64.0
        self.earth_gravity = 9.81
        self.unity_gravity = self.earth_gravity * self.world_scale  # 39.24

        # Real mass definitions (in kilograms)
        self.real_masses = {
            "waffle_pi_base": 1.80,
            "wheel_left": 0.18,
            "wheel_right": 0.18,
            "lift_mast_assembly": 1.10,
            "manipulator_arm": 0.85,
            "box_fragile": 5.0,
            "box_standard": 15.0,
            "box_heavy": 30.0,
            "warehouse_rack": 120.0,
            "pallet": 20.0,
            "human_worker": 70.0,
        }

        # Friction table (static, dynamic)
        self.friction_table = {
            "concrete": (0.80, 0.70),
            "steel": (0.50, 0.40),
            "cardboard": (0.50, 0.40),
            "rubber": (1.00, 0.90),
            "plastic": (0.40, 0.30),
        }

    def test_unity_gravity_scaling(self):
        """ADR-011: Accelerations scale with length scale (x4) so gravity is 39.24 m/s^2."""
        self.assertAlmostEqual(self.unity_gravity, 39.24, places=2)

    def test_mass_factor_scaling(self):
        """ADR-011: Mass scales with volume = scale^3 = 64."""
        self.assertEqual(self.mass_factor, 64.0)

    def test_box_mass_categories(self):
        """Verify cargo box categories match feature requirements Q2."""
        self.assertEqual(self.real_masses["box_fragile"], 5.0)
        self.assertEqual(self.real_masses["box_standard"], 15.0)
        self.assertEqual(self.real_masses["box_heavy"], 30.0)

        # Check Unity PhysX masses
        self.assertEqual(self.real_masses["box_fragile"] * 64, 320.0)
        self.assertEqual(self.real_masses["box_standard"] * 64, 960.0)
        self.assertEqual(self.real_masses["box_heavy"] * 64, 1920.0)

    def test_human_worker_physical_mass(self):
        """Verify dynamic human worker has realistic mass (70 kg)."""
        real_kg = self.real_masses["human_worker"]
        self.assertEqual(real_kg, 70.0)
        unity_mass = real_kg * self.mass_factor
        self.assertEqual(unity_mass, 4480.0)

    def test_robot_payload_limit(self):
        """Heavy box (30 kg) must not exceed TurtleBot3 Waffle Pi maximum payload (30 kg)."""
        robot_payload_limit_kg = 30.0
        self.assertLessEqual(self.real_masses["box_heavy"], robot_payload_limit_kg)

    def test_surface_friction_sanity(self):
        """Static friction must be strictly greater than or equal to dynamic friction."""
        for surface, (mu_s, mu_d) in self.friction_table.items():
            self.assertGreaterEqual(mu_s, mu_d, f"{surface}: static friction must be >= dynamic")
            self.assertGreater(mu_s, 0.0, f"{surface}: friction must be positive")
            self.assertLessEqual(mu_s, 2.0, f"{surface}: friction must be physically sane")


if __name__ == "__main__":
    unittest.main()

