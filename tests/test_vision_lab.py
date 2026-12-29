"""Exercise the guided S2 flow with real simulated RGB-D images and motion guards."""
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import mujoco
import numpy as np

from simulation.kinova_webapp.app.repository import HOME_ACTION_ID, Repository
from simulation.kinova_webapp.app.server import KinovaServer
from simulation.kinova_webapp.app.simulator import Simulator
from simulation.kinova_webapp.app.vision_task import VisionTrial


class VisionLabTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.repo = Repository(Path(directory.name) / "lab.json")
        self.sim = Simulator(self.repo, autostart=False, mode="s2")
        self.addCleanup(self.sim.close)
        self.trial = VisionTrial(self.sim, self.repo)
        self.lab = self.trial.lab
        self.sim.set_object_enabled(True)
        self.sim.calibration_restore()
        self.sim._render_sensor_locked()
        self.frame = self.lab.exercise({"stage": "capture"})
        self.info = self.frame["info"]
        self.request = {"sample": self.frame["sample"], "offset": [0, 0, 0], "destination": [0, -.15, 0]}

    def exercise(self, stage, **kwargs):
        return self.lab.exercise({"sample": self.frame["sample"], "stage": stage, "check": True, **kwargs})

    def correction(self):
        body = {"sample": self.frame["sample"], "stage": "calibration"}
        return self.lab.instructor_example(body)["answer"]["correction_mm"]

    def locate(self):
        self.exercise("calibration", correction_mm=self.correction())
        box = self.info["bounding_box"]
        self.exercise("detection", u=box["x"] + box["width"]/2, v=box["y"] + box["height"]/2)
        pixel = self.info["pixel"]
        return self.exercise("localisation", pixel=[pixel["u"], pixel["v"]])

    def pose(self, pose, check=True, **values):
        body = {"sample": self.frame["sample"], "stage": "manipulation", "pose": pose}
        if not values:
            values = self.lab.instructor_example(body)["answer"]
        return self.lab.exercise({**body, **values, "check": check})

    def run_pick(self, token):
        # Drive the same server worker and kinematic servo as a live student run,
        # without sleeping or starting another camera thread.
        with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
            server = KinovaServer(("127.0.0.1", 0), self.repo, self.sim)
        server.trial = self.trial
        actions = self.trial.manipulation_actions({"sample": self.frame["sample"], "run_token": token})
        clock = SimpleNamespace(monotonic=time.monotonic, sleep=self.sim._step_kinematic_servo)
        with patch("simulation.kinova_webapp.app.server.time", clock):
            server.start_sequence({"id": "test", "action_ids": [HOME_ACTION_ID, *range(len(actions))]},
                                  lab_actions=actions)
            server._sequence_thread.join(timeout=8)
        self.assertEqual(server.sequence_status()["status"], "completed", server.sequence_status())
        self.assertTrue(self.sim.state()["object_grasped"])
        self.assertGreater(self.sim.state()["object"]["z"] - self.lab.initial_box[2], .04)

    def test_instructor_examples_use_the_frozen_sample_without_marking_progress(self):
        def notes(stage, **params):
            return self.lab.instructor_example({"sample": self.frame["sample"], "stage": stage, **params})["reference"]

        before = self.sim.data.qpos.copy()
        box = self.info["bounding_box"]
        self.assertIn(f'= {box["x"] + box["width"]/2:g} px', notes("detection"))
        self.assertIn(f'= {box["y"] + box["height"]/2:g} px', notes("detection"))
        centre = self.info["pixel"]
        pixel = [centre["u"] + 1, centre["v"]]
        point = self.lab._measure(pixel)
        self.assertIn(f"Pixel ({pixel[0]}, {pixel[1]})", notes("localisation", pixel=pixel))
        self.assertIn(str([round(x * 1000) for x in point["base"]]), notes("localisation", pixel=pixel))
        self.assertIn("100 mm", notes("manipulation"))
        self.assertIn("Release → Retreat", notes("application"))
        self.assertFalse(self.lab.answers)
        self.assertIsNone(self.trial.plan)
        self.assertIsNone(self.sim._lab_preview)
        np.testing.assert_array_equal(self.sim.data.qpos, before)
        with self.assertRaisesRegex(ValueError, "four Vision Lab"):
            self.trial.build(self.request)

    def test_filled_answers_pass_only_after_the_normal_checks(self):
        def answer(stage, **params):
            body = {"sample": self.frame["sample"], "stage": stage, **params}
            return self.lab.instructor_example(body)["answer"]

        centre = self.info["pixel"]
        self.assertEqual(answer("localisation", pixel=[-1, -1]), {"pixel": [centre["u"], centre["v"]]})
        selected = [centre["u"] + 1, centre["v"]]
        self.assertEqual(answer("localisation", pixel=selected), {"pixel": selected})
        for i, stage in enumerate(("calibration", "detection", "localisation")):
            values = answer(stage)
            self.assertEqual(len(self.lab.answers), i)
            self.exercise(stage, **values)
            self.assertEqual(len(self.lab.answers), i + 1)
        for i, pose in enumerate(("pregrasp", "grasp", "lift"), 1):
            result = self.pose(pose)
            self.assertEqual(len(result["checked"]), i)
            self.assertEqual(len(result["passed"]), 3)
            self.assertEqual(bool(result["run_token"]), i == 3)
        self.assertEqual(answer("application"), {"x": 0, "y": -150})
        self.assertFalse(self.sim.state()["motion_active"])
        self.assertIsNone(self.trial.plan)
        self.assertIsNone(self.trial.result)

    def test_alignment_is_hidden_stable_and_uses_a_strict_3d_distance(self):
        answer = self.correction()
        self.assertEqual(len(answer), 3)
        self.assertTrue(all(0 < abs(v) <= 100 for v in answer))
        self.assertEqual(set(self.frame), {"sample", "rgb", "info"})
        first = self.exercise("calibration", correction_mm=[0, 0, 0], check=False)
        self.assertEqual(set(first), {"error_mm", "correction_mm", "passed"})
        self.assertAlmostEqual(first["error_mm"], np.linalg.norm(answer), places=5)
        self.assertEqual(answer, self.correction())
        for delta in ([2, 0, 0], [0, -2, 0], [0, 0, 2], [1.5, 1.5, 0]):
            correction = np.add(answer, delta).tolist()
            preview = self.exercise("calibration", correction_mm=correction, check=False)
            overlay = self.sim._lab_preview
            displayed = 1000 * (overlay["point"] - overlay["reference_point"])
            np.testing.assert_allclose(displayed, delta, atol=1e-6)
            self.assertAlmostEqual(preview["error_mm"], np.linalg.norm(displayed))
            with self.assertRaisesRegex(ValueError, "apart in 3D"):
                self.exercise("calibration", correction_mm=correction)
            self.assertFalse(self.lab.answers)
        passed = self.exercise("calibration", correction_mm=np.add(answer, [1, 1, 1]).tolist())
        self.assertEqual(passed["passed"], ["calibration"])
        self.assertAlmostEqual(passed["error_mm"], np.sqrt(3))

    def test_alignment_views_distinguish_sideways_and_depth_errors(self):
        def views(delta):
            image = np.zeros((480, 640, 3), dtype=np.uint8)
            self.sim._draw_alignment_views(image, np.array(delta, dtype=float))
            return image[:, :123], image[:, 123:]

        top, side = views([0, 0, 0])
        for delta, changed in (([30, 0, 0], (True, True)), ([0, 30, 0], (True, False)),
                               ([0, 0, 30], (False, True))):
            xy, xz = views(delta)
            self.assertEqual((not np.array_equal(xy, top), not np.array_equal(xz, side)), changed)

    def test_alignment_requires_three_bounded_numeric_corrections(self):
        for values in (None, {}, [0, 0], [0, 0, 0, 0], [True, 1, 1], [1, -101, 2], [0, 0, float("nan")]):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.exercise("calibration", correction_mm=values)
        with self.assertRaises(ValueError):
            self.exercise("calibration", shift=0)
        self.assertFalse(self.lab.answers)

    def test_alignment_accounts_for_applied_student_calibration(self):
        matrix = np.asarray(self.info["camera_to_base"])
        matrix[:3, 3] += [.0014, -.0006, .0003]
        self.sim._calibration_estimate = matrix
        self.assertTrue(self.sim.calibration_validate()["validation"]["accepted"])
        self.sim.calibration_apply()
        self.sim._render_sensor_locked()
        self.frame = self.lab.exercise({"stage": "capture"})
        result = self.exercise("calibration", correction_mm=self.correction())
        self.assertAlmostEqual(result["error_mm"], np.linalg.norm([.4, .4, .3]), places=5)
        np.testing.assert_allclose(self.sim.perception()["camera_to_base"], matrix)

    def test_calibration_gate_and_preview_never_change_calibration(self):
        before = self.sim.perception()["camera_to_base"]
        corrected = self.correction()
        # A purely depth-wise offset can project to the same pixel. Use a
        # known horizontal displacement for this rendering comparison.
        displaced = [corrected[0] + 40, *corrected[1:]]
        self.exercise("calibration", correction_mm=displaced, check=False)
        self.assertEqual(self.sim.perception()["camera_to_base"], before)
        self.sim.frame(show_camera=True, lab=True)
        self.sim._render_locked()
        self.assertIsNone(self.sim._frame_error)
        shifted = self.sim.frame(show_camera=True, lab=True)
        self.exercise("calibration", correction_mm=corrected, check=False)
        self.sim._render_locked()
        self.assertNotEqual(shifted, self.sim.frame(show_camera=True, lab=True))
        with self.assertRaisesRegex(ValueError, "apart in 3D"):
            self.exercise("calibration", correction_mm=[0, 0, 0])
        self.assertFalse(self.lab.answers)
        with self.assertRaisesRegex(ValueError, "previous exercise"):
            self.exercise("detection", u=0, v=0)
        with self.assertRaisesRegex(ValueError, "four Vision Lab"):
            self.trial.build(self.request)
        self.sim.calibration_reset()
        with self.assertRaisesRegex(ValueError, "scene changed"):
            self.exercise("calibration", correction_mm=corrected)
        with self.assertRaisesRegex(ValueError, "calibration is required"):
            self.lab.exercise({"stage": "capture"})

    def test_detection_and_localisation_use_one_frozen_image(self):
        self.exercise("calibration", correction_mm=self.correction())
        with self.assertRaisesRegex(ValueError, "left and right"):
            self.exercise("detection", u=10, v=10)
        point = self.locate()
        with self.assertRaisesRegex(ValueError, "outside the box"):
            self.exercise("localisation", pixel=[0, 0])
        u, v = point["pixel"]
        k = self.info["intrinsics"]
        z = round(float(self.sim._sensor_depth[v, u]), 3)
        expected = [(u-k["cx"])*z/k["fx"], (v-k["cy"])*z/k["fy"], z]
        np.testing.assert_allclose(point["camera"], expected)
        np.testing.assert_allclose(point["base"], (np.array(self.info["camera_to_base"]) @ [*expected, 1])[:3])
        self.lab.exercise({"stage": "capture"})
        with self.assertRaisesRegex(ValueError, "expired"):
            self.exercise("localisation", pixel=[u, v])

    def test_preview_uses_real_robot_geometry_and_isolated_workspace(self):
        self.locate()
        before = self.sim.data.qpos.copy()
        self.sim.frame(show_camera=True)
        self.sim.frame(show_camera=True, lab=True)
        self.sim._render_locked()
        normal = self.sim.frame(show_camera=True)
        self.assertIsNotNone(normal)
        rgb = self.sim.sensor_frame("rgb")
        views = set()
        for pose in ("pregrasp", "grasp", "lift"):
            self.pose(pose, check=False)
            self.sim._render_locked()
            self.assertIsNone(self.sim._frame_error)
            views.add(self.sim.frame(show_camera=True, lab=True))
            self.assertEqual(self.sim.frame(show_camera=True), normal)
            self.assertEqual(self.sim.sensor_frame("rgb"), rgb)
            self.pose(pose)
        self.assertEqual(len(views), 3)
        self.assertNotIn("manipulation", self.lab.answers)
        np.testing.assert_array_equal(self.sim.data.qpos, before)

    def test_manipulation_enforces_order_and_rechecks_edits_before_motion(self):
        self.locate()
        before = self.sim.data.qpos.copy()
        with self.assertRaisesRegex(ValueError, "previous pose"):
            self.pose("grasp")
        with self.assertRaisesRegex(ValueError, "previous pose"):
            self.pose("lift")
        with self.assertRaisesRegex(ValueError, "position"):
            self.pose("pregrasp", approach=100, lift=120)
        with self.assertRaisesRegex(ValueError, "Increase Y"):
            self.pose("pregrasp", position_mm=[435, 0, 72])
        self.pose("pregrasp")
        for invalid in ([535, 100], [535, True, 72], [535, 100, float("nan")], [850, 0, 72]):
            with self.assertRaises(ValueError):
                self.pose("grasp", position_mm=invalid)
        draft = self.pose("grasp", position_mm=[455, 100, 72], check=False)
        self.assertEqual(draft["guidance"], [1, 0, 0])
        self.assertEqual(self.sim._lab_preview["pose"], "grasp")
        self.assertEqual(list(self.lab.poses), ["pregrasp"])
        with self.assertRaisesRegex(ValueError, "Increase X"):
            self.pose("grasp", position_mm=[455, 100, 72])
        self.pose("grasp")
        token = self.pose("lift")["run_token"]
        self.assertEqual(self.pose("pregrasp")["checked"], ["pregrasp"])
        with self.assertRaisesRegex(ValueError, "three poses"):
            self.trial.manipulation_actions({"sample": self.frame["sample"], "run_token": token})
        self.assertNotIn("manipulation", self.lab.answers)
        np.testing.assert_array_equal(self.sim.data.qpos, before)

    def test_manipulation_restores_the_captured_box_not_the_default(self):
        self.sim.set_object_pose([.56, -.09, .07175], [.707, 0, 0, .707])
        self.sim._render_sensor_locked()
        self.frame = self.lab.exercise({"stage": "capture"})
        self.info = self.frame["info"]
        self.locate()
        self.pose("pregrasp")
        self.pose("grasp")
        self.run_pick(self.pose("lift")["run_token"])
        self.lab.reset_manipulation(self.frame["sample"])
        np.testing.assert_allclose(self.sim.state()["object"]["position"], [.56, -.09, .07175])
        self.assertEqual(self.repo.list("actions"), [])
        self.assertEqual(self.repo.list("sequences"), [])
        self.sim.reset_object()
        with self.assertRaisesRegex(ValueError, "scene changed"):
            self.lab.reset_manipulation(self.frame["sample"])

    def test_application_shows_only_a_shadowless_goal_and_optional_path(self):
        sim = self.sim
        target = dict(id="plan", start=sim.state()["tcp"]["position"], quaternion=[.5]*4, closure=.42,
                      pregrasp=[.435,.1,.072], grasp=[.535,.1,.072], lift=[.535,.1,.192],
                      transfer=[.535,-.05,.192], place=[.535,-.05,.072], retreat=[.435,-.05,.072],
                      objectStart=[.70,.1,.07175], objectGoal=[.70,-.05,.07175])
        before = sim.data.qpos.copy()
        sim.frame(show_camera=True)
        sim._render_locked()
        normal, rgb = sim.frame(show_camera=True), sim.sensor_frame("rgb")
        sim.set_vision_preview(target)
        self.assertEqual(sim.state()["vision_preview_id"], "plan")
        for view in ("poses", "trajectory"):
            sim.frame(show_camera=True, preview=view)
        sim._render_locked()
        self.assertIsNone(sim.state()["frame_error"])
        poses = sim.frame(show_camera=True, preview="poses")
        path = sim.frame(show_camera=True, preview="trajectory")
        self.assertNotEqual(poses, normal)
        self.assertNotEqual(poses, path)
        self.assertEqual(sim.frame(show_camera=True), normal)
        self.assertEqual(sim.sensor_frame("rgb"), rgb)
        scene = sim._renderer.scene
        sim._renderer.update_scene(sim.data)
        start = scene.ngeom
        sim._append_vision_preview_locked(trajectory=False)
        self.assertEqual(scene.ngeom, start + 1)
        self.assertEqual(scene.geoms[start].type, mujoco.mjtGeom.mjGEOM_BOX)
        self.assertEqual(scene.geoms[start].category, mujoco.mjtCatBit.mjCAT_DECOR)
        scene.ngeom = start
        sim._append_vision_preview_locked(trajectory=True)
        added = scene.geoms[start:scene.ngeom]
        self.assertEqual(len(added), 7)
        self.assertTrue(all(g.category == mujoco.mjtCatBit.mjCAT_DECOR for g in added))
        box, = [g for g in added if g.type == mujoco.mjtGeom.mjGEOM_BOX]
        self.assertTrue(0 < box.rgba[3] < 1)
        self.assertGreater(box.rgba[0], box.rgba[1])
        np.testing.assert_allclose(box.pos, target["objectGoal"])
        np.testing.assert_allclose(box.size, sim.model.geom_size[sim._object_geom])
        np.testing.assert_allclose(box.mat.ravel(), sim.data.geom_xmat[sim._object_geom], atol=1e-6)
        self.assertEqual(sum(g.type == mujoco.mjtGeom.mjGEOM_CAPSULE for g in added), 6)
        self.assertFalse(any(g.type == mujoco.mjtGeom.mjGEOM_SPHERE for g in added))
        sim.set_vision_preview(None)
        self.assertIsNone(sim.state()["vision_preview_id"])
        self.assertNotEqual(sim.frame(show_camera=True, preview="trajectory"), path)
        sim._render_locked()
        self.assertEqual(sim.frame(show_camera=True, preview="poses"), sim.frame(show_camera=True, preview="trajectory"))
        np.testing.assert_array_equal(sim.data.qpos, before)

    def test_application_uses_new_measurement_and_checked_distances(self):
        self.locate()
        self.pose("pregrasp", position_mm=[440, 100, 72])
        self.pose("grasp")
        with self.assertRaisesRegex(ValueError, "more than 40"):
            self.pose("lift", lift=40)
        result = self.pose("lift", lift=145)
        with self.assertRaisesRegex(ValueError, "four Vision Lab"):
            self.trial.build(self.request)
        self.run_pick(result["run_token"])
        reset = self.lab.reset_manipulation(self.frame["sample"])
        self.assertEqual(len(reset["passed"]), 4)
        self.assertTrue(self.sim.state()["at_home"])
        self.assertFalse(self.sim.state()["object_grasped"])
        self.sim.set_object_pose([.56, -.09, .07175], [.707, 0, 0, .707])
        with self.assertRaisesRegex(ValueError, "scene changed"):
            self.pose("grasp")
        self.sim._render_sensor_locked()
        target = self.trial.build(self.request)
        self.assertEqual(set(target["completed_tasks"]), {"calibration", "detection", "localisation", "manipulation"})
        np.testing.assert_allclose(target["grasp"], [.56, -.09, .264], atol=.0011)
        np.testing.assert_allclose(np.subtract(target["pregrasp"], target["grasp"]), [0, 0, .095])
        np.testing.assert_allclose(np.subtract(target["lift"], target["grasp"]), [0, 0, .145])
        np.testing.assert_allclose(np.subtract(target["place"], target["grasp"]), [0, -.15, 0])
        self.assertEqual(self.repo.list("actions"), [])
        sequence = self.trial.prepare({**self.request, "id": target["id"]})
        self.assertEqual(len(sequence["steps"]), 9)
        self.assertFalse(self.sim.state()["motion_active"])

    def test_pick_path_rejects_an_obstacle_with_no_motion(self):
        self.locate()
        before = self.sim.data.qpos.copy()
        self.repo.create("zones", {"name": "Obstacle", "shape": "sphere",
                                  "center": [.54, .1, .14], "radius": .02})
        self.sim._zone_volumes_locked()
        self.sim._render_sensor_locked()
        self.frame = self.lab.exercise({"stage": "capture"})
        self.locate()
        with self.assertRaisesRegex(ValueError, "Obstacle"):
            for pose in ("pregrasp", "grasp", "lift"):
                self.pose(pose)
        self.assertNotIn("manipulation", self.lab.answers)
        np.testing.assert_array_equal(self.sim.data.qpos, before)
