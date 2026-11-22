import unittest
from types import SimpleNamespace

from simulation.kinova_webapp.app.server import ApiHandler


class ServerHelpersTests(unittest.TestCase):
    def test_gripper_snapshot_does_not_capture_arm_pose(self):
        handler = object.__new__(ApiHandler)
        handler.server = SimpleNamespace(
            simulator=SimpleNamespace(
                state=lambda: {
                    "joints": [0.0] * 7,
                    "tcp": {"position": [0.4, 0.0, 0.3], "quaternion": [1, 0, 0, 0]},
                    "gripper": 0.25,
                }
            )
        )
        action = handler._complete_snapshot(
            {"name": "Close", "type": "gripper", "gripper": 1.0}
        )
        self.assertEqual(action["gripper"], 1.0)
        self.assertNotIn("joints", action)
        self.assertNotIn("position", action)

    def test_center_size_zone_is_normalized_to_min_max(self):
        zone = ApiHandler._normalize_zone(
            {
                "name": "Fixture",
                "center": {"x": 0.4, "y": 0.0, "z": 0.2},
                "size": {"x": 0.1, "y": 0.2, "z": 0.3},
                "enabled": True,
            }
        )
        for actual, expected in zip(zone["min"], [0.35, -0.1, 0.05]):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(zone["max"], [0.45, 0.1, 0.35]):
            self.assertAlmostEqual(actual, expected)

    def test_zone_size_must_be_positive(self):
        with self.assertRaisesRegex(ValueError, "positive"):
            ApiHandler._normalize_zone(
                {
                    "name": "Bad",
                    "center": {"x": 0, "y": 0, "z": 0},
                    "size": {"x": 0, "y": 1, "z": 1},
                }
            )

    def test_non_box_zone_preserves_center_and_dimensions(self):
        zone = ApiHandler._normalize_zone(
            {
                "name": "Cylinder",
                "shape": "cylinder",
                "center": {"x": 0.4, "y": 0.0, "z": 0.2},
                "radius": 0.1,
                "height": 0.3,
            }
        )
        self.assertEqual(zone["shape"], "cylinder")
        self.assertEqual(zone["center"], {"x": 0.4, "y": 0.0, "z": 0.2})
        self.assertEqual(zone["radius"], 0.1)
        self.assertEqual(zone["height"], 0.3)


if __name__ == "__main__":
    unittest.main()
