import json
import tempfile
import threading
import unittest
from pathlib import Path

from simulation.kinova_webapp.app.repository import (
    PREVIEW_ZONE_ID,
    Repository,
    RepositoryError,
    point_in_zone,
    segment_intersects_zone,
    zone_envelope,
)


class RepositoryTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.path = Path(self.temporary.name) / "store.json"
        self.repository = Repository(self.path)

    def tearDown(self):
        self.temporary.cleanup()

    def test_envelopes_expand_every_shape_without_enlarging_the_restricted_zone(self):
        examples = [
            ({"shape": "box", "min": [-1, -1, -1], "max": [1, 1, 1]}, [0, 0, 1.15]),
            ({"shape": "sphere", "center": [0, 0, 0], "radius": 1}, [0, 0, 1.15]),
            ({"shape": "cylinder", "center": [0, 0, 0], "radius": 1, "height": 2}, [1.15, 0, 1.15]),
        ]
        for geometry, point in examples:
            with self.subTest(shape=geometry["shape"]):
                settings = {"thickness_m": 0.20, "speed_mps": 0.05}
                draft = {"name": "Example", **geometry, "envelope": settings}
                preview = self.repository.set_preview_zone(draft)
                self.assertEqual(self.repository.active_envelopes(), [])
                self.assertTrue(point_in_zone(point, zone_envelope(preview)))
                saved = self.repository.create("zones", draft)
                self.assertFalse(point_in_zone(point, saved))
                self.assertTrue(point_in_zone(point, self.repository.active_envelopes()[0]))
                self.assertIsNone(self.repository.first_path_violation([point]))
                self.repository.update("zones", saved["id"], {"envelope": None})
                self.assertEqual(self.repository.active_envelopes(), [])
                self.repository.delete("zones", saved["id"])
        for speed in (0, 0.11, float("nan")):
            with self.assertRaises(RepositoryError):
                self.repository.create(
                    "zones", {**draft, "envelope": {"thickness_m": 0.10, "speed_mps": speed}},
                )

    def test_saving_two_zone_previews_assigns_distinct_ids(self):
        zone_ids = []
        for name in ("Wall", "Table"):
            preview = self.repository.set_preview_zone(
                {"name": name, "min": [0.0, 0.0, 0.0], "max": [0.1, 0.1, 0.1]}
            )
            saved = self.repository.create("zones", {**preview, "enabled": False})
            self.repository.clear_preview_zone()
            self.assertNotEqual(saved["id"], PREVIEW_ZONE_ID)
            self.assertNotIn("preview", saved)
            self.assertFalse(saved["enabled"])
            zone_ids.append(saved["id"])
        self.assertEqual(len(set(zone_ids)), 2)

    def test_crud_persists_and_returns_copies(self):
        action = self.repository.create(
            "actions", {"name": "Home", "type": "joint", "joints": [0] * 7}
        )
        action["name"] = "mutated outside"
        updated = self.repository.update("actions", action["id"], {"name": "Ready"})
        self.assertEqual(updated["name"], "Ready")
        self.assertEqual(Repository(self.path).get("actions", action["id"])["name"], "Ready")
        removed = self.repository.delete("actions", action["id"])
        self.assertEqual(removed["id"], action["id"])
        self.assertEqual(json.loads(self.path.read_text())["actions"], [])

    def test_copy_action_preserves_motion_without_retargeting_sequences(self):
        source = self.repository.create("actions", {
            "name": "Grasp", "type": "cartesian", "position": [.556, .001, .069],
            "quaternion": [.5] * 4, "duration": 2.5,
            "bezier_controls": [[.45, 0, .3], [.5, 0, .2]],
        })
        sequence = self.repository.create("sequences", {"name":"Demo", "action_ids":[source["id"]]})
        first = self.repository.copy_action(source["id"])
        second = self.repository.copy_action(source["id"])
        third = self.repository.copy_action(first["id"])
        self.assertEqual(len({a["id"] for a in (source, first, second, third)}), 4)
        for number, action in enumerate((first, second, third), 1):
            self.assertEqual(action["name"], f"Grasp_copy_{number}")
            self.assertEqual({**action, "id":source["id"], "name":"Grasp"}, source)
        self.repository.update("actions", first["id"], {"position":[.4, .1, .2]})
        saved = Repository(self.path)
        self.assertEqual(saved.get("actions", source["id"]), source)
        self.assertEqual(saved.get("sequences", sequence["id"]), sequence)
        self.assertEqual(saved.get("actions", second["id"]), second)
        with self.assertRaises(KeyError):
            self.repository.copy_action("missing")

    def test_copy_with_edits_preserves_motion_settings_and_validates_before_creating(self):
        source = self.repository.create("actions", {
            "name":"Pick", "type":"cartesian", "position":[.535, .1, .072],
            "quaternion":[.5]*4, "smooth":True, "duration":2.5, "gripper":.42,
        })
        with self.assertRaises(RepositoryError):
            self.repository.copy_action(source["id"], {"position":[.4]})
        with self.assertRaises(RepositoryError):
            self.repository.copy_action(source["id"], {"type":"joint", "joints":[0]*7})
        self.assertEqual(self.repository.list("actions"), [source])
        target = self.repository.copy_action(source["id"], {
            "name":"Pre-grasp", "position":[.435, .1, .072], "id":source["id"],
        })
        self.assertNotEqual(target["id"], source["id"])
        self.assertEqual(target["name"], "Pre-grasp")
        for key in ("quaternion", "gripper", "smooth", "duration"):
            self.assertEqual(target[key], source[key])
        self.assertEqual(Repository(self.path).get("actions", source["id"]), source)

    def test_concurrent_copies_fit_the_action_editor_and_avoid_existing_names(self):
        name = "A" * 60
        source = self.repository.create("actions", {"name":name, "type":"gripper", "gripper":.35})
        self.repository.create("actions", {"name":"a" * 53 + "_copy_1", "type":"gripper", "gripper":0})
        threads = [threading.Thread(target=self.repository.copy_action, args=(source["id"],)) for _ in range(10)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        copies = Repository(self.path).list("actions")[2:]
        self.assertEqual(len(copies), 10)
        for number, action in enumerate(copies, 2):
            suffix = f"_copy_{number}"
            self.assertEqual(action["name"], name[:-len(suffix)] + suffix)
            self.assertEqual(action["gripper"], .35)

    def test_duplicate_sequence_keeps_home_delays_and_independent_reused_actions(self):
        action = self.repository.create("actions", {"name":"Open", "type":"gripper", "gripper":0})
        step = {"type":"action", "action_id":action["id"]}
        steps = [{"type":"action", "action_id":"__home__"}, step, {"type":"delay", "seconds":.35}, step]
        original = self.repository.create("sequences", {"name":"Transfer", "steps":steps})
        first = self.repository.copy_sequence(original["id"])
        second = self.repository.copy_sequence(first["id"])
        self.assertEqual([first["name"], second["name"]], ["Transfer_copy_1", "Transfer_copy_2"])
        self.assertEqual(first["steps"][0], steps[0])
        self.assertEqual(first["steps"][2], steps[2])
        copied = first["steps"][1]["action_id"]
        self.assertEqual(copied, first["steps"][3]["action_id"])
        self.assertNotEqual(copied, action["id"])
        self.assertEqual(len(self.repository.list("actions")), 3)
        self.repository.update("actions", copied, {"gripper": .6})
        saved = Repository(self.path)
        self.assertEqual(saved.get("actions", action["id"])["gripper"], 0.)
        self.assertEqual(saved.get("sequences", original["id"]), original)
        self.assertEqual(saved.get("sequences", first["id"]), first)

    def test_sequence_references_and_action_delete(self):
        action = self.repository.create(
            "actions", {"name": "A", "type": "cartesian", "position": [0.4, 0, 0.3]}
        )
        sequence = self.repository.create(
            "sequences",
            {
                "name": "Cycle",
                "steps": [
                    {"type": "action", "action_id": action["id"]},
                    {"type": "delay", "seconds": 1.5},
                ],
            },
        )
        self.assertEqual(sequence["action_ids"], [action["id"]])
        self.assertEqual(sequence["steps"][1], {"type": "delay", "seconds": 1.5})
        with self.assertRaises(RepositoryError):
            self.repository.create("sequences", {"name": "Bad", "action_ids": ["missing"]})
        with self.assertRaises(RepositoryError):
            self.repository.create(
                "sequences", {"name": "Bad delay", "steps": [{"type": "delay", "seconds": 0}]}
            )
        self.repository.delete("actions", action["id"])
        stored = self.repository.get("sequences", sequence["id"])
        self.assertEqual(stored["action_ids"], [])
        self.assertEqual(stored["steps"], [{"type": "delay", "seconds": 1.5}])

    def test_gripper_only_action(self):
        action = self.repository.create(
            "actions", {"name": "Close", "type": "gripper", "gripper": 1}
        )
        self.assertEqual(action["type"], "gripper")
        self.assertEqual(action["gripper"], 1.0)
        self.assertNotIn("joints", action)
        self.assertNotIn("position", action)
        with self.assertRaises(RepositoryError):
            self.repository.create("actions", {"name": "Missing", "type": "gripper"})
        with self.assertRaises(RepositoryError):
            self.repository.create(
                "actions", {"name": "Outside", "type": "gripper", "gripper": 1.1}
            )

    def test_zone_validation_and_geometry(self):
        zone = self.repository.create(
            "zones", {"name": "Fixture", "min": [0, 0, 0], "max": [1, 1, 1]}
        )
        self.assertTrue(point_in_zone([0.5, 0.5, 0.5], zone))
        self.assertTrue(segment_intersects_zone([-1, 0.5, 0.5], [2, 0.5, 0.5], zone))
        self.assertFalse(segment_intersects_zone([-1, 2, 0.5], [2, 2, 0.5], zone))
        self.assertEqual(self.repository.first_path_violation([[-1, 0.5, 0.5], [2, 0.5, 0.5]])["id"], zone["id"])
        self.repository.update("zones", zone["id"], {"enabled": False})
        self.assertIsNone(self.repository.first_path_violation([[0.5, 0.5, 0.5]]))
        with self.assertRaises(RepositoryError):
            self.repository.create(
                "zones", {"name": "Inside out", "min": [1, 0, 0], "max": [0, 1, 1]}
            )
        centered = self.repository.create(
            "zones",
            {"name": "UI zone", "center": {"x": 2, "y": 0, "z": 0}, "size": {"x": 2, "y": 2, "z": 2}},
        )
        self.assertEqual(centered["min"], [1.0, -1.0, -1.0])

    def test_sphere_and_cylinder_zone_geometry(self):
        sphere = self.repository.create(
            "zones",
            {
                "name": "Sphere",
                "shape": "sphere",
                "center": {"x": 0, "y": 0, "z": 0},
                "radius": 1,
            },
        )
        self.assertTrue(point_in_zone([0.5, 0, 0], sphere))
        self.assertFalse(point_in_zone([1.1, 0, 0], sphere))
        self.assertTrue(segment_intersects_zone([-2, 0, 0], [2, 0, 0], sphere))
        self.assertFalse(segment_intersects_zone([-2, 2, 0], [2, 2, 0], sphere))

        cylinder = self.repository.create(
            "zones",
            {
                "name": "Cylinder",
                "shape": "cylinder",
                "center": {"x": 0, "y": 0, "z": 0},
                "radius": 1,
                "height": 2,
            },
        )
        self.assertTrue(point_in_zone([0.5, 0, 0.9], cylinder))
        self.assertFalse(point_in_zone([0, 0, 1.1], cylinder))
        self.assertTrue(segment_intersects_zone([-2, 0, 0], [2, 0, 0], cylinder))
        self.assertTrue(segment_intersects_zone([0, 0, -2], [0, 0, 2], cylinder))
        self.assertFalse(segment_intersects_zone([-2, 0, 2], [2, 0, 2], cylinder))

        with self.assertRaises(RepositoryError):
            self.repository.create(
                "zones",
                {"name": "Bad sphere", "shape": "sphere", "center": [0, 0, 0], "radius": 0},
            )

    def test_preview_zone_is_visible_but_not_enforced_or_persisted(self):
        preview = self.repository.set_preview_zone(
            {
                "name": "Draft fixture",
                "shape": "sphere",
                "center": {"x": 0.4, "y": 0.0, "z": 0.2},
                "radius": 0.1,
            }
        )
        self.assertEqual(preview["id"], "__preview__")
        self.assertEqual(self.repository.get_preview_zone()["name"], "Draft fixture")
        self.assertFalse(preview["enabled"])
        self.assertEqual(self.repository.display_zones(), [preview])
        self.assertIsNone(self.repository.first_path_violation([[0.4, 0.0, 0.2]]))
        self.assertEqual(self.repository.list("zones"), [])
        self.repository.clear_preview_zone()
        self.assertIsNone(self.repository.get_preview_zone())
        self.assertEqual(self.repository.display_zones(), [])
        self.assertIsNone(self.repository.first_path_violation([[0.4, 0.0, 0.2]]))

    def test_concurrent_creates_do_not_lose_data(self):
        threads = [
            threading.Thread(
                target=self.repository.create,
                args=("actions", {"name": f"A{i}", "type": "joint", "joints": [i] * 7}),
            )
            for i in range(12)
        ]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        self.assertEqual(len(self.repository.list("actions")), 12)
        self.assertEqual(len(Repository(self.path).list("actions")), 12)

    def test_smooth_cartesian_action_validates_bezier_controls(self):
        action = self.repository.create(
            "actions",
            {
                "name": "Smooth carry",
                "type": "cartesian",
                "position": [0.5, -0.15, 0.1],
                "quaternion": [1, 0, 0, 0],
                "bezier_controls": [[0.5, 0, 0.3], [0.5, -0.15, 0.3]],
                "duration": 4,
            },
        )
        self.assertTrue(action["smooth"])
        self.assertEqual(len(action["bezier_controls"]), 2)
        updated = self.repository.update(
            "actions",
            action["id"],
            {"name": "Edited carry", "position": [0.5, -0.2, 0.1]},
        )
        self.assertEqual(updated["name"], "Edited carry")
        self.assertEqual(updated["position"], [0.5, -0.2, 0.1])
        self.assertEqual(updated["bezier_controls"], action["bezier_controls"])
        with self.assertRaises(RepositoryError):
            self.repository.create(
                "actions",
                {
                    "name": "Bad curve",
                    "type": "cartesian",
                    "position": [0.5, 0, 0.1],
                    "bezier_controls": [[0.5, 0, 0.3]],
                },
            )


if __name__ == "__main__":
    unittest.main()
