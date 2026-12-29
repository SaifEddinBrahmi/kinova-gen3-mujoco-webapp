import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from simulation.kinova_webapp.app.code_lab import run_pipeline, run_task
from simulation.kinova_webapp.app.lab_references import PYTHON_REFERENCES
from simulation.kinova_webapp.app.vision_task import VisionTrial
from simulation.kinova_webapp.app.repository import Repository


SOLUTIONS = {
    "mask-quality": """import cv2
import numpy as np

def build_mask(bgr_image, lower_hsv, upper_hsv):
    hsv_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv_image, lower_hsv, upper_hsv)
""",
    "centroid": """import cv2

def find_object_centre(mask):
    moments = cv2.moments(mask, binaryImage=True)
    if moments[\"m00\"] == 0:
        return None
    return (int(moments[\"m10\"] / moments[\"m00\"]), int(moments[\"m01\"] / moments[\"m00\"]))
""",
    "robust-depth": """import numpy as np

def robust_depth(samples):
    values = np.asarray(samples, dtype=float)
    valid = values[np.isfinite(values) & (values > 0.0) & (values < 5.0)]
    if len(valid) == 0:
        return None
    return float(np.median(valid))
""",
    "deproject": """import numpy as np

def pixel_to_camera(pixel, depth, camera_matrix):
    u, v = pixel
    x = (u - camera_matrix[0, 2]) * depth / camera_matrix[0, 0]
    y = (v - camera_matrix[1, 2]) * depth / camera_matrix[1, 1]
    return np.array([x, y, depth], dtype=float)
""",
    "transform": """import numpy as np

def camera_to_base(camera_point, camera_to_base_matrix):
    point_h = np.append(np.asarray(camera_point, dtype=float), 1.0)
    return (camera_to_base_matrix @ point_h)[:3]
""",
    "visual-correction": """import numpy as np

def compute_correction(current, target, gain, limits):
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    limits = np.asarray(limits, dtype=float)
    return np.clip(gain * (target - current), -limits, limits)
""",
    "safe-target": """import numpy as np

def qualify_target(point, workspace, zones):
    point = np.asarray(point, dtype=float)
    lower = np.asarray(workspace[\"min\"], dtype=float)
    upper = np.asarray(workspace[\"max\"], dtype=float)
    if not np.all((point >= lower) & (point <= upper)):
        return {\"accepted\": False, \"reason\": \"outside workspace\"}
    for zone in zones:
        if not zone[\"enabled\"]:
            continue
        centre = np.asarray(zone[\"center\"], dtype=float)
        if np.linalg.norm(point - centre) <= zone[\"radius\"]:
            return {\"accepted\": False, \"reason\": \"inside restricted zone\"}
    return {\"accepted\": True, \"reason\": \"accepted\"}
""",
}


class FakeSimulator:
    def __init__(self):
        self.rgb = np.zeros((480, 640, 3), dtype=np.uint8)
        self.rgb[210:270, 290:350] = (0, 255, 0)
        self.mask = np.zeros((480, 640), dtype=np.uint8)
        self.mask[210:270, 290:350] = 255

    def sensor_frame(self, view):
        image = self.rgb if view == "rgb" else self.mask
        suffix = ".jpg" if view == "rgb" else ".png"
        ok, encoded = cv2.imencode(suffix, image)
        return encoded.tobytes() if ok else None

    def vision_snapshot(self, *, require_object=False):
        depth = np.full(self.mask.shape, 500, np.uint16)
        depth[239, 319] = 0
        depth[240, 320] = 4200
        return (self.perception(), {k: self.sensor_frame(k) for k in ("rgb", "mask")},
                cv2.imencode(".png", depth)[1].tobytes())

    def perception(self):
        transform = np.eye(4)
        transform[:3, 3] = [0.696, 0.0, -0.386]
        return {
            "detected": True,
            "pixel": {"u": 320, "v": 240},
            "depth_m": 0.5,
            "camera_point_m": [0.0, 0.0, 0.5],
            "base_point_m": [0.696, 0.0, 0.114],
            "grasp_pose": {"position": [.485, 0, .072], "quaternion": [.5]*4, "closure": .42,
                           "pregrasp_offset": [0., 0., .12], "lift_height": .12},
            "camera_to_base": transform.tolist(),
            "intrinsics": {"fx": 500.0, "fy": 500.0, "cx": 320.0, "cy": 240.0},
            "config": {"h_min": 35, "h_max": 90, "s_min": 80, "v_min": 40},
        }


class FakeRepository:
    def list(self, kind):
        self.last_kind = kind
        return []


class CodeLabTest(unittest.TestCase):
    def test_instructor_python_examples_are_valid_and_not_shipped_in_the_browser(self):
        script = (Path(__file__).parents[1] / "frontend" / "code_lab.js").read_text(encoding="utf-8")
        self.assertNotIn("2468", script)
        self.assertNotIn("solution:", script)
        self.assertEqual(set(PYTHON_REFERENCES), SOLUTIONS.keys() - {"mask-quality"})
        for task_id, example in PYTHON_REFERENCES.items():
            with self.subTest(task_id=task_id):
                result = run_task(None, task_id, example)
                self.assertTrue(result["ok"], result)

    def test_all_reference_solutions_pass(self):
        for task_id, source in SOLUTIONS.items():
            with self.subTest(task_id=task_id):
                result = run_task(None, task_id, source)
                self.assertTrue(result["ok"], result)

    def test_forbidden_import_is_rejected(self):
        source = "import os\n\ndef robust_depth(samples):\n    return 0.6\n"
        result = run_task(None, "robust-depth", source)
        self.assertFalse(result["ok"])
        self.assertIn("Only cv2 and numpy", result["message"])

    def test_complete_pipeline_builds_an_accepted_target(self):
        result = run_pipeline(
            FakeSimulator(),
            FakeRepository(),
            {"sources": SOLUTIONS, "offset": [0.0, 0.0, 0.0], "destination": [0.0, 0.1, 0.0]},
        )
        self.assertEqual(result["reason"], "accepted")
        np.testing.assert_allclose(result["grasp"], [.485, 0, .072])
        np.testing.assert_allclose(result["place"], [.485, .1, .072])
        self.assertEqual(result["closure"], .42)
        self.assertEqual(result["quaternion"], [.5]*4)
        self.assertEqual(result["depth_samples"], 81)
        self.assertEqual(result["perception"]["depth_m"], .5)

    def test_six_student_exercises_use_the_supplied_mask(self):
        sources = {key: value for key, value in SOLUTIONS.items() if key != "mask-quality"}
        simulator = FakeSimulator()
        simulator.rgb[:] = 0  # Only the supplied mask can locate this object.
        result = run_pipeline(simulator, FakeRepository(), {"sources": sources})
        self.assertEqual(result["reason"], "accepted")
        self.assertEqual(result["completed_tasks"], dict.fromkeys(sources, True))
        self.assertEqual(result["perception"]["pixel"], {"u": 319, "v": 239})

    def test_pipeline_requires_a_box_fit_and_preserves_overhead_orientation(self):
        sim = FakeSimulator()
        frame = sim.perception()
        sim.perception = lambda: frame
        body = {"sources": SOLUTIONS, "offset": [.001, 0., 0.], "destination": [0., -.15, 0.]}
        frame["grasp_pose"] = None
        with self.assertRaisesRegex(ValueError, "upright box"):
            run_pipeline(sim, FakeRepository(), body)
        q = [0., 2**-.5, 2**-.5, 0.]
        frame["grasp_pose"] = {"position": [.55, 0., .264], "quaternion": q, "closure": .42,
                               "pregrasp_offset": [0., 0., .12], "lift_height": .12}
        result = run_pipeline(sim, FakeRepository(), body)
        np.testing.assert_allclose(result["grasp"], [.551, 0., .264])
        self.assertEqual(result["quaternion"], q)
        np.testing.assert_allclose(result["pregrasp"], result["lift"])
        np.testing.assert_allclose(result["retreat"], result["transfer"])

    def test_front_approach_is_separate_from_lift_and_transfer(self):
        sim = FakeSimulator()
        frame = sim.perception()
        frame["grasp_pose"].update(position=[.535, .100, .072], pregrasp_offset=[-.100, 0, 0])
        sim.perception = lambda: frame
        result = run_pipeline(sim, FakeRepository(), {"sources": SOLUTIONS})
        np.testing.assert_allclose(result["pregrasp"], [.435, .100, .072])
        np.testing.assert_allclose(result["grasp"], [.535, .100, .072])
        np.testing.assert_allclose(result["lift"], [.535, .100, .192])
        np.testing.assert_allclose(result["transfer"], [.535, -.050, .192])
        np.testing.assert_allclose(result["place"], [.535, -.050, .072])
        np.testing.assert_allclose(result["retreat"], [.435, -.050, .072])

    def test_uncalibrated_live_transform_is_not_replaced_by_an_identity_matrix(self):
        sim = FakeSimulator()
        sim.perception = lambda: {"camera_point_m": [.08, .1, 1.06]}
        result = run_task(sim, "transform", SOLUTIONS["transform"], include_visual=True)
        self.assertTrue(result["ok"])
        self.assertNotIn("visual", result)
        self.assertIn("Camera calibration is required to calculate robot coordinates.", result["visual_error"])

    def test_depth_display_uses_sensor_neighbours(self):
        result = run_task(FakeSimulator(), "robust-depth", SOLUTIONS["robust-depth"], include_visual=True)
        self.assertEqual(result["visual"]["samples"], [.5, .5, 4.2, .5, .5])
        self.assertEqual(result["visual"]["output"], .5)

    def test_windows_worker_does_not_require_resource(self):
        from simulation.kinova_webapp.app.code_lab_worker import _apply_limits
        with patch("sys.platform", "win32"), patch.dict("sys.modules", {"resource": None}):
            _apply_limits()


class TrialTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.repo = Repository(Path(directory.name) / "tp2.json")
        self.sim = FakeSimulator()
        self.state = {"motion_active": False, "object_grasped": False, "scene_revision": 1,
                      "object": {"enabled": True, "position": [.5, 0, .07], "z": .07},
                      "tcp": {"position": [.4, 0, .6]}}
        self.sim.state = lambda: self.state
        self.sim.set_vision_preview = lambda target: setattr(self, "preview", target)
        self.trial = VisionTrial(self.sim, self.repo)
        self.body = {"sources": SOLUTIONS, "offset": [0., 0., 0.], "destination": [0., .1, 0.]}

    def build(self):
        target = self.trial.build(self.body)
        self.assertIs(self.preview, target)
        return {**self.body, "id": target["id"]}

    def test_stale_settings_scene_and_zones(self):
        request = self.build()
        with self.assertRaisesRegex(ValueError, "fresh target"):
            self.trial.prepare({**request, "destination": [0., -.1, 0.]})
        self.state["scene_revision"] += 1
        with self.assertRaisesRegex(ValueError, "scene changed"):
            self.trial.prepare(request)
        request = self.build()
        self.repo.create("zones", {"name":"Wall", "min":[.1, .2, 0], "max":[.2, .3, 1]})
        with self.assertRaisesRegex(ValueError, "scene changed"):
            self.trial.prepare(request)
        self.assertEqual(self.repo.list("actions"), [])

    def test_flat_table_clear_but_thin_wall_blocks_transfer(self):
        self.repo.create("zones", {"name":"Table", "min":[0, -.5, -.1], "max":[1, .5, 0]})
        self.build()
        self.repo.create("zones", {"name":"Wall", "min":[.45, .05, 0], "max":[.55, .055, .8]})
        with self.assertRaisesRegex(ValueError, "Wall"):
            self.build()

    def test_saved_attempts_preserved_and_success_requires_real_lift_and_release(self):
        first = self.trial.prepare(self.build())
        second = self.trial.prepare(self.build())
        self.assertEqual(len(Repository(self.repo.path).list("actions")), 18)
        self.assertEqual(len(second["steps"]), 9)
        close = self.repo.get("actions", second["action_ids"][3])
        self.assertEqual(close["gripper"], .42)
        self.assertFalse(self.trial.begin(first))
        payload = {"plan_id": self.preview["id"], "sequence_id": second["id"]}
        self.assertTrue(self.trial.begin(second))
        self.assertIsNone(self.preview)
        self.assertEqual(self.trial.plan["id"], payload["plan_id"])
        self.trial.finish(self.state)
        self.assertFalse(self.trial.result["verified"])
        with self.assertRaises(ValueError):
            self.trial.verified_record(payload)
        self.trial.begin(second)
        self.trial.observe({"object_grasped": True, "object": {"z": .17}})
        self.trial.finish({**self.state, "object": {"enabled": True, "position": [.5, .1, .07]}})
        self.assertTrue(self.trial.verified_record(payload)["verification"]["verified"])
        with self.assertRaises(ValueError):
            self.trial.verified_record({**payload, "sequence_id": first["id"]})


if __name__ == "__main__":
    unittest.main()
