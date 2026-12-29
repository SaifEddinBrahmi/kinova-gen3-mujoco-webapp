import tempfile
import unittest
from pathlib import Path
from http import HTTPStatus
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import mujoco
import numpy as np

from simulation.kinova_webapp.app.repository import Repository, segment_intersects_zone, zone_envelope
from simulation.kinova_webapp.app.server import ApiHandler
from simulation.kinova_webapp.app.simulator import (
    DEFAULT_PERCEPTION_CONFIG,
    HOME,
    MODEL_PATH,
    MotionRejected,
    PHYSICAL_CALIBRATION_ROUTE,
    Simulator,
    _matrix_to_quaternion,
    _quaternion_to_matrix,
)


class SimulatorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory()
        cls.repository = Repository(Path(cls.temporary.name) / "store.json")
        cls.simulator = Simulator(cls.repository, autostart=False)

    @classmethod
    def tearDownClass(cls):
        cls.simulator.close()
        cls.temporary.cleanup()

    def setUp(self):
        self.simulator.set_object_enabled(False)
        if self.simulator.calibration_state()["samples"]:
            self.simulator.calibration_reset()
            self.simulator.calibration_leave()
        self.simulator.reset()

    def test_exact_model_and_named_joint_binding(self):
        self.assertTrue(MODEL_PATH.is_file())
        self.assertEqual(self.simulator.model_path, MODEL_PATH.resolve())
        state = self.simulator.state()
        np.testing.assert_allclose(state["joints"], HOME, atol=1e-9)
        self.assertEqual(len(state["joint_velocities"]), 7)
        self.assertEqual(len(state["tcp"]["position"]), 3)

    def test_base_axes_key_rotates_while_origin_stays_anchored(self):
        simulator = self.simulator
        camera = mujoco.MjvGLCamera()
        camera.pos[:] = simulator.data.xpos[simulator._base_body] + [0, 0, 1]
        camera.forward[:] = [0, 0, -1]
        camera.up[:] = [0, 1, 0]
        camera.frustum_near = 0.1
        camera.frustum_bottom = -0.05
        camera.frustum_top = 0.05

        upright = np.zeros((480, 640, 3), dtype=np.uint8)
        simulator._draw_base_axes_locked(upright, camera)
        np.testing.assert_array_equal(upright[240, 320], [240, 244, 245])
        self.assertGreater(upright[59, 76, 2], upright[59, 76, 1])
        self.assertGreater(upright[42, 59, 1], upright[42, 59, 2])

        camera.up[:] = [1, 0, 0]
        rotated = np.zeros_like(upright)
        simulator._draw_base_axes_locked(rotated, camera)
        self.assertFalse(np.array_equal(upright[:110, :110], rotated[:110, :110]))
        np.testing.assert_array_equal(upright[110:], rotated[110:])

    def test_cylinder_preview_and_saved_zone_render_radius_and_height_independently(self):
        simulator = self.simulator
        scene = mujoco.MjvScene(simulator.model, maxgeom=10)
        zone = {
            "name": "Cylinder dimensions",
            "shape": "cylinder",
            "center": {"x": 0.6, "y": 0.0, "z": 0.3},
            "radius": 0.13,
            "height": 0.42,
        }
        saved = self.repository.create("zones", zone)
        try:
            with patch.object(simulator, "_renderer", SimpleNamespace(scene=scene)):
                for radius, height in ((0.13, 0.42), (0.13, 0.70), (0.24, 0.70)):
                    with self.subTest(radius=radius, height=height):
                        self.repository.set_preview_zone({**zone, "radius": radius, "height": height})
                        scene.ngeom = 0
                        simulator._append_zone_geometries_locked()
                        self.assertEqual(scene.ngeom, 2)
                        original, preview = scene.geoms[:2]
                        self.assertEqual(preview.type, mujoco.mjtGeom.mjGEOM_CYLINDER)
                        np.testing.assert_allclose(original.size, [0.13, 0.13, 0.21])
                        np.testing.assert_allclose(preview.size, [radius, radius, height / 2])
        finally:
            self.repository.clear_preview_zone()
            self.repository.delete("zones", saved["id"])

    def test_sphere_and_legacy_box_keep_their_rendered_dimensions(self):
        simulator = self.simulator
        scene = mujoco.MjvScene(simulator.model, maxgeom=10)
        zones = [
            {"shape": "box", "min": [0.2, 0.1, 0.0], "max": [0.6, 0.3, 0.8]},
            {"shape": "sphere", "center": {"x": 0.4, "y": 0.2, "z": 0.4}, "radius": 0.13},
        ]
        with patch.object(simulator, "_renderer", SimpleNamespace(scene=scene)):
            with patch.object(self.repository, "display_zones", return_value=zones):
                simulator._append_zone_geometries_locked()
        self.assertEqual(scene.ngeom, 2)
        box, sphere = scene.geoms[:2]
        self.assertEqual(box.type, mujoco.mjtGeom.mjGEOM_BOX)
        self.assertEqual(sphere.type, mujoco.mjtGeom.mjGEOM_SPHERE)
        np.testing.assert_allclose(box.pos, [0.4, 0.2, 0.4])
        np.testing.assert_allclose(sphere.pos, box.pos)
        np.testing.assert_allclose(box.size, [0.2, 0.1, 0.4])
        np.testing.assert_allclose(sphere.size, [0.13, 0.13, 0.13])

    def test_zone_api_previews_tcp_overlap_but_blocks_activation_and_active_edits(self):
        simulator = self.simulator
        handler = object.__new__(ApiHandler)
        handler.server = SimpleNamespace(simulator=simulator, repository=self.repository)
        handler._json = Mock()
        handler._error = Mock()
        handler._body = Mock()
        tcp = simulator.state()["tcp"]["position"]
        xyz = lambda values: dict(zip(("x", "y", "z"), values))
        draft = {"name": "Tool overlap", "shape": "sphere", "center": xyz(tcp), "radius": 0.03}
        saved = []

        def request(method, path, body):
            handler._json.reset_mock()
            handler._error.reset_mock()
            handler._body.return_value = body
            handler._route(method, path)

        try:
            request("POST", "/api/zones/preview", draft)
            status, preview = handler._json.call_args.args
            self.assertEqual(status, HTTPStatus.OK)
            self.assertIn("tool center point", preview["warning"])
            self.assertIsNone(self.repository.first_path_violation([tcp]))

            request("POST", "/api/zones", draft)
            self.assertEqual(handler._error.call_args.args[0], HTTPStatus.BAD_REQUEST)
            request("POST", "/api/zones", {**draft, "enabled": False})
            saved.append(handler._json.call_args.args[1])
            unsafe = f"/api/zones/{saved[-1]['id']}"
            request("PATCH", unsafe, {"enabled": True})
            self.assertIn("tool center point", handler._error.call_args.args[1])
            self.assertFalse(self.repository.get("zones", saved[-1]["id"])["enabled"])

            table = {
                "name": "TP1 table", "shape": "box", "center": xyz([0.5, 0, 0]),
                "size": xyz([1.0, 0.625, 0.04]), "enabled": False,
            }
            request("POST", "/api/zones", table)
            saved.append(handler._json.call_args.args[1])
            safe = f"/api/zones/{saved[-1]['id']}"
            request("PATCH", safe, {"enabled": True})
            self.assertTrue(handler._json.call_args.args[1]["enabled"])
            self.assertIn("may overlap", handler._json.call_args.args[1]["warning"])
            request("PUT", safe, {**draft, "enabled": True})
            self.assertEqual(handler._error.call_args.args[0], HTTPStatus.BAD_REQUEST)
            self.assertEqual(self.repository.get("zones", saved[-1]["id"])["shape"], "box")
        finally:
            self.repository.clear_preview_zone()
            for item in saved:
                self.repository.delete("zones", item["id"])

    def test_zone_cannot_activate_in_pending_tcp_path(self):
        simulator = self.simulator
        goal = HOME.copy()
        goal[0] += 0.4
        state = simulator.set_joint_targets(goal)
        tcp_target = state["tcp_target"]["position"]
        zone = {
            "name": "Target overlap", "shape": "sphere", "center": tcp_target,
            "radius": 0.015, "enabled": True,
        }
        self.assertGreater(np.linalg.norm(np.asarray(state["tcp"]["position"]) - tcp_target), 0.015)
        with simulator.zone_activation_guard() as validate:
            with self.assertRaisesRegex(MotionRejected, "moving through"):
                self.repository.create("zones", zone, validate_candidate=validate)
        self.assertEqual(self.repository.list("zones"), [])

    def test_tcp_slows_before_entering_envelopes_and_uses_lowest_limit(self):
        simulator = self.simulator
        middle, goal = HOME.copy(), HOME.copy()
        middle[0] += 0.4
        goal[0] += 0.8
        with simulator._lock:
            center = simulator._tcp_pose_for_joints_locked(middle)[0] + [0, 0, 0.065]
        draft = {"name": "Slow shell", "shape": "sphere", "center": center.tolist(), "radius": 0.02}
        zones = []
        periods = []
        try:
            for speed in (0.05, 0.03):
                zones.append(self.repository.create(
                    "zones", {**draft, "envelope": {"thickness_m": 0.10, "speed_mps": speed}},
                ))
            outer = zone_envelope(zones[0])
            state = simulator.set_joint_targets(goal)
            # The fingertips enter earlier and travel faster than the TCP.
            # Allow the planned traversal time plus one second of servo margin.
            duration = simulator.motion_time_remaining()
            self.assertLess(duration, 20)
            for _ in range(int(duration / .02) + 50):
                previous = state["tcp"]["position"]
                with simulator._lock:
                    simulator._step_kinematic_servo(0.02)
                state = simulator.state()
                limit = state["envelope_limit_mps"]
                periods.append((limit, state["tcp_speed_mps"]))
                if segment_intersects_zone(previous, state["tcp"]["position"], outer):
                    self.assertEqual(limit, 0.03)
                    self.assertLessEqual(state["tcp_speed_mps"], 0.0300001)
                if np.allclose(state["joints"], goal, atol=1e-8, rtol=0.0):
                    break
            else:
                self.fail("the slowed movement did not finish")
            first = next(i for i, (limit, _) in enumerate(periods) if limit is not None)
            last = max(i for i, (limit, _) in enumerate(periods) if limit is not None)
            self.assertGreater(max(speed for _, speed in periods[:first]), 0.05)
            # Entry is preceded by braking, not a jump from cruise speed
            # to 3 cm/s on the first frame that touches the shell.
            self.assertLess(periods[first-1][1], .034)
            self.assertGreater(max(speed for _, speed in periods[last + 1:]), 0.05)
        finally:
            for zone in zones:
                self.repository.delete("zones", zone["id"])

    def test_joint_target_limits_and_pd_control(self):
        target = HOME.copy()
        target[0] += 0.1
        state = self.simulator.set_joint_targets(target)
        np.testing.assert_allclose(state["joint_targets"], target)
        with self.simulator._lock:
            self.simulator._apply_control()
            # At the first acceleration-limited tick the bias torque can
            # exceed the small command. Check the motion component itself.
            joint = self.simulator._actuators[0]
            torque = self.simulator.data.ctrl[joint] * self.simulator.model.actuator_gear[joint, 0]
            self.assertGreater(torque - self.simulator.data.qfrc_bias[self.simulator._dofs[0]], 0)
        invalid = HOME.copy()
        invalid[1] = 9
        with self.assertRaises(MotionRejected):
            self.simulator.set_joint_targets(invalid)

    def test_joint_commands_preserve_other_joint_targets(self):
        first = HOME.copy()
        first[0] += 0.1
        self.simulator.set_joint_targets(first)
        state = self.simulator.jog_joint(1, 0.05)
        self.assertAlmostEqual(state["joint_targets"][0], first[0])
        self.assertAlmostEqual(state["joint_targets"][1], first[1] + 0.05)

    def test_go_home_uses_a_motion_target(self):
        away = HOME.copy()
        away[0] += 0.1
        self.simulator.set_joint_targets(away)
        state = self.simulator.go_home()
        np.testing.assert_allclose(state["joint_targets"], HOME)

    def test_stop_reset_and_gripper(self):
        self.assertTrue(self.simulator.stop()["stopped"])
        self.assertFalse(self.simulator.reset()["stopped"])
        self.assertEqual(self.simulator.set_gripper(0.75)["gripper_target"], 0.75)
        with self.simulator._lock:
            self.simulator._step_kinematic_servo(0.1)
        state = self.simulator.state()
        self.assertAlmostEqual(state["gripper"], 0.025)
        self.assertLess(state["gripper"], state["gripper_target"])
        with self.assertRaises(MotionRejected):
            self.simulator.set_gripper(1.1)

    def test_teaching_object_is_inactive_on_startup_in_both_modes(self):
        for mode in ("s1", "s2"):
            with self.subTest(mode=mode):
                expected = [.65, 0, .07175] if mode == "s1" else [.70, .10, .07175]
                simulator = Simulator(self.repository, autostart=False, mode=mode)
                try:
                    self.assertFalse(simulator.state()["object"]["enabled"])
                    self.assertFalse(simulator.reset()["object"]["enabled"])
                    self.assertFalse(np.any(simulator.model.geom_rgba[simulator._object_geoms, 3]))
                    self.assertFalse(np.any(simulator.model.geom_contype[simulator._object_geoms]))
                    self.assertFalse(np.any(simulator.model.geom_conaffinity[simulator._object_geoms]))
                    obj = simulator.set_object_enabled(True)["object"]
                    self.assertTrue(obj["enabled"])
                    np.testing.assert_allclose(obj["position"], expected)
                    simulator.set_object_pose([.60, .12, .08], [1, 0, 0, 0])
                    np.testing.assert_allclose(simulator.reset_object()["object"]["position"], expected)
                    simulator.set_object_pose([.60, .12, .08], [1, 0, 0, 0])
                    obj = simulator.reset()["object"]
                    self.assertTrue(obj["enabled"])
                    np.testing.assert_allclose(obj["position"], expected)
                finally:
                    simulator.close()

    def test_mode_switch_preserves_a_placed_box_but_updates_the_default(self):
        with Simulator(autostart=False, mode="s1") as sim:
            sim.set_mode("s2")
            np.testing.assert_allclose(sim.set_object_enabled(True)["object"]["position"], [.70, .10, .07175])
            sim.set_object_pose([.60, .12, .08], [1, 0, 0, 0])
            np.testing.assert_allclose(sim.set_mode("s1")["object"]["position"], [.60, .12, .08])
            np.testing.assert_allclose(sim.reset_object()["object"]["position"], [.65, 0, .07175])

    def test_gripper_mimic_joints_remain_symmetric(self):
        self.simulator.set_gripper(0.5)
        with self.simulator._lock:
            for _ in range(20):
                self.simulator._step_kinematic_servo(0.1)
            positions = self.simulator.data.qpos[
                self.simulator._gripper_qposes
            ].copy()
        np.testing.assert_allclose(
            positions,
            self.simulator._gripper_signs * 0.4,
            atol=1e-9,
        )

    def test_centered_grasp_lifts_and_releases_object(self):
        self.simulator.set_object_enabled(True)
        rotation = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)
        quaternion = _matrix_to_quaternion(rotation)
        # A diagonal shortcut from Home hits the side of the offset box.
        with self.assertRaisesRegex(MotionRejected, "Gripper collision"):
            self.simulator.set_cartesian_target([.535, .100, .072], quaternion)
        for x in (.435, .535):
            self.simulator.set_cartesian_target([x, .100, .072], quaternion)
            for _ in range(500):
                self.simulator._step_kinematic_servo(.025)
                if not self.simulator._path:
                    break
            self.assertFalse(self.simulator.state()["motion_active"])
            self.assertIsNone(self.simulator.state()["error"])
            np.testing.assert_allclose(self.simulator.state()["tcp"]["position"], [x, .100, .072], atol=.0005)
        np.testing.assert_allclose(self.simulator.state()["object"]["position"][:2],
                                   [.70, .10], atol=1e-6)
        self.assertAlmostEqual(self.simulator.set_gripper(1.0)["gripper_target"], .42, places=3)
        with self.simulator._lock:
            for _ in range(20):
                self.simulator._step_kinematic_servo(0.2)
            self.assertTrue(self.simulator._object_grasped)
            self.assertLess(
                float(self.simulator.data.qpos[self.simulator._gripper_qpos]),
                0.8,
            )
            initial_z = float(
                self.simulator.data.qpos[self.simulator._object_qpos + 2]
            )
        self.simulator.set_cartesian_target([.535, .100, .192], quaternion)
        with self.simulator._lock:
            for _ in range(100):
                self.simulator._step_kinematic_servo(0.05)
            lifted_z = float(
                self.simulator.data.qpos[self.simulator._object_qpos + 2]
            )
        self.assertGreater(lifted_z, initial_z + 0.08)
        self.simulator.set_gripper(0.0)
        with self.simulator._lock:
            for _ in range(20):
                self.simulator._step_kinematic_servo(0.1)
            self.assertFalse(self.simulator._object_grasped)

    def test_external_qp_mirror_latches_and_releases_object(self):
        self.simulator.set_object_enabled(True)
        self.simulator.set_object_pose([.65, 0., .07175], [.707, 0., 0., .707])
        rotation = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)
        quaternion = _matrix_to_quaternion(rotation)

        self.simulator.set_cartesian_target([0.506, 0.0, 0.07175], quaternion)
        with self.simulator._lock:
            self.simulator._target = self.simulator._goal.copy()
            self.simulator.data.qpos[self.simulator._qpos] = self.simulator._target
            import mujoco

            mujoco.mj_forward(self.simulator.model, self.simulator.data)
        grasp_pose = self.simulator.state()
        self.simulator.sync_from_external(
            grasp_pose["joints"], 0.35, object_grasped=True, render=False
        )
        self.assertTrue(self.simulator.state()["object_grasped"])

        self.simulator.set_cartesian_target([0.506, 0.0, 0.17175], quaternion)
        with self.simulator._lock:
            self.simulator._target = self.simulator._goal.copy()
            self.simulator.data.qpos[self.simulator._qpos] = self.simulator._target
            mujoco.mj_forward(self.simulator.model, self.simulator.data)
        lift_pose = self.simulator.state()
        self.simulator.sync_from_external(
            lift_pose["joints"], 0.35, object_grasped=True, render=False
        )
        self.assertGreater(self.simulator.state()["object"]["z"], 0.15)

        self.simulator.sync_from_external(
            lift_pose["joints"], 0.0, object_grasped=False, render=False
        )
        self.assertFalse(self.simulator.state()["object_grasped"])

    def test_object_pose_can_be_changed_and_restored(self):
        self.simulator.set_object_enabled(True)
        state = self.simulator.set_object_pose(
            [0.60, 0.10, 0.10],
            [1.0, 0.0, 0.0, 0.0],
        )
        np.testing.assert_allclose(state["object"]["position"], [0.60, 0.10, 0.10])
        restored = self.simulator.reset_object()
        np.testing.assert_allclose(
            restored["object"]["position"], [0.70, 0.10, 0.07175], atol=1e-6
        )
        with self.assertRaises(MotionRejected):
            self.simulator.set_object_pose([1.2, 0.0, 0.1], [1, 0, 0, 0])

    def test_object_toggle_preserves_pose_and_removes_geometry_and_contacts(self):
        simulator = self.simulator
        simulator.set_object_enabled(True)
        position = [0.60, 0.10, 0.07]
        quaternion = [1.0, 0.0, 0.0, 0.0]
        simulator.set_object_pose(position, quaternion)

        model, data = simulator.model, simulator.data
        scene = mujoco.MjvScene(model, maxgeom=1000)
        geom_type = mujoco.mjtObj.mjOBJ_GEOM

        def object_is_visible():
            mujoco.mjv_updateScene(
                model, data, mujoco.MjvOption(), None, mujoco.MjvCamera(),
                mujoco.mjtCatBit.mjCAT_ALL, scene,
            )
            return any(
                geom.objtype == geom_type and geom.objid in simulator._object_geoms
                for geom in scene.geoms[:scene.ngeom]
            )

        def object_has_contact():
            return any(simulator._object_geom in contact.geom for contact in data.contact)

        self.assertTrue(object_is_visible())
        self.assertTrue(object_has_contact())
        self.assertFalse(simulator.set_object_enabled(False)["object"]["enabled"])
        self.assertFalse(object_is_visible())
        self.assertFalse(object_has_contact())
        with self.assertRaises(MotionRejected):
            simulator.set_object_pose(position, quaternion)
        for _ in range(10):
            simulator._step_kinematic_servo(model.opt.timestep)
        state = simulator.set_object_enabled(True)
        self.assertTrue(state["object"]["enabled"])
        np.testing.assert_allclose(state["object"]["position"], position)
        np.testing.assert_allclose(state["object"]["quaternion"], quaternion)
        self.assertTrue(object_is_visible())
        self.assertTrue(object_has_contact())

    def test_gripper_only_action_preserves_arm_target(self):
        before = self.simulator.state()["joint_targets"]
        result = self.simulator.execute_action(
            {"name": "Close", "type": "gripper", "gripper": 0.35}
        )
        self.assertEqual(result["gripper_target"], 0.35)
        np.testing.assert_allclose(result["joint_targets"], before)

    def test_speed_scale_is_bounded_and_reported(self):
        state = self.simulator.set_speed_scale(0.4)
        self.assertAlmostEqual(state["speed_scale"], 0.4)
        estimate = state["full_scale_speed_estimate_mps"]
        self.assertGreater(estimate, 0)
        self.assertEqual(state["tcp_speed_mps"], 0)
        self.assertAlmostEqual(self.simulator.set_speed_scale(0.5)["full_scale_speed_estimate_mps"], estimate)
        with self.assertRaises(MotionRejected):
            self.simulator.set_speed_scale(0.05)
        with self.assertRaises(MotionRejected):
            self.simulator.set_speed_scale(1.1)

    def test_motion_time_accounts_for_slow_speed_and_continuous_joint_wrap(self):
        simulator = self.simulator
        try:
            target = HOME.copy()
            target[0] += np.deg2rad(350)
            simulator.set_speed_scale(0.1)
            state = simulator.set_joint_targets(target)
            self.assertAlmostEqual(state["joint_targets"][0] - HOME[0], np.deg2rad(-10))
            predicted = simulator.motion_time_remaining()
            self.assertGreater(predicted, np.deg2rad(10) / 0.07)  # includes the two ramps
            ticks = 0
            while simulator._path is not None and ticks < 1000:
                simulator._step_kinematic_servo(.01)
                ticks += 1
            self.assertAlmostEqual(ticks * .01, predicted, delta=.01)
            target[0] = HOME[0] + np.deg2rad(60)
            simulator.set_joint_targets(target)
            slow_time = simulator.motion_time_remaining()
            self.assertGreater(slow_time, 8)
            simulator.set_speed_scale(0.5)
            self.assertLess(simulator.motion_time_remaining(), slow_time / 3)
        finally:
            simulator.set_speed_scale(0.5)

    def test_camera_zoom_is_bounded_and_resettable(self):
        initial = self.simulator.state()["camera_distance"]
        zoomed = self.simulator.zoom_camera(-0.15)["camera_distance"]
        self.assertAlmostEqual(zoomed, initial - 0.15)
        self.assertGreaterEqual(self.simulator.zoom_camera(-100)["camera_distance"], 0.65)
        self.assertLessEqual(self.simulator.zoom_camera(100)["camera_distance"], 3.0)
        self.assertAlmostEqual(
            self.simulator.zoom_camera(reset=True)["camera_distance"], initial
        )
        with self.assertRaises(MotionRejected):
            self.simulator.zoom_camera(float("nan"))

    def test_workspace_camera_can_orbit_pan_and_reset(self):
        initial = self.simulator.state()["workspace_camera"]
        moved = self.simulator.move_camera(
            azimuth=12.0, elevation=5.0, pan_x=0.04, pan_y=0.03
        )["workspace_camera"]
        self.assertAlmostEqual(moved["azimuth"], initial["azimuth"] + 12.0)
        self.assertAlmostEqual(moved["elevation"], initial["elevation"] + 5.0)
        self.assertNotEqual(moved["lookat"], initial["lookat"])
        reset = self.simulator.zoom_camera(reset=True)["workspace_camera"]
        self.assertEqual(reset["lookat"], initial["lookat"])
        self.assertAlmostEqual(reset["azimuth"], initial["azimuth"])
        self.assertAlmostEqual(reset["elevation"], initial["elevation"])
        with self.assertRaises(MotionRejected):
            self.simulator.move_camera(azimuth=float("nan"))

    def test_virtual_charuco_calibration_workflow(self):
        route = self.simulator.calibration_start()["route"]
        self.assertEqual((route["minimum"], route["target"], route["total"]), (15, 20, 28))
        state = self.simulator.calibration_next()
        for number in range(1, 24):
            self.assertEqual(state["route"]["candidate"]["number"], number)
            self.simulator.calibration_move()
            with self.simulator._lock:
                self.simulator.data.qpos[self.simulator._qpos] = self.simulator._goal
                self.simulator._path = None
                mujoco.mj_forward(self.simulator.model, self.simulator.data)
            if number in (5, 9, 16):
                with self.assertRaisesRegex(MotionRejected, "Skip pose"):
                    self.simulator.calibration_capture()
                failed = self.simulator.calibration_state()
                self.assertEqual(failed["status"], "detection_failed")
                self.assertLess(failed["detection"]["corners"], failed["board"]["minimum_corners"])
                self.assertFalse(failed["readiness"]["capture_ready"])
                self.assertEqual(failed["samples"], state["samples"])
                state = self.simulator.calibration_next(skip=True)
                continue
            captured = self.simulator.calibration_capture()
            self.assertIsNone(captured["route"]["candidate"]["outline"])
            accepted = len(captured["samples"])
            if accepted < route["target"]:
                self.assertIsNone(captured["home"])
            if accepted == 14:
                with self.assertRaisesRegex(MotionRejected, "at least 15"):
                    self.simulator.calibration_compute()
            if accepted == 15:
                self.assertIsNotNone(self.simulator.calibration_compute()["estimate"])
                self.assertEqual(self.simulator.calibration_state()["home"], "returning")
                for _ in range(500):
                    self.simulator._step_kinematic_servo(.02)
                    self.simulator._update_calibration_motion_status_locked()
                    if self.simulator._path is None:
                        break
            if accepted < route["target"]:
                state = self.simulator.calibration_next()

        self.assertEqual(captured["route"]["skipped"], [4, 8, 15])
        self.assertEqual(captured["home"], "returning")
        np.testing.assert_allclose(self.simulator.state()["joint_targets"], HOME, atol=1e-8)
        with self.assertRaisesRegex(MotionRejected, "Target reached"):
            self.simulator.calibration_next()
        for _ in range(500):
            self.simulator._step_kinematic_servo(.02)
            self.simulator._update_calibration_motion_status_locked()
            if self.simulator._path is None:
                break
        self.assertEqual(self.simulator.calibration_state()["home"], "reached")
        np.testing.assert_allclose(self.simulator.state()["joints"], HOME, atol=1e-8)

        state = self.simulator.calibration_compute()
        self.assertEqual(len(state["samples"]), 20)
        self.assertEqual(
            state["route"]["candidate"]["label"],
            PHYSICAL_CALIBRATION_ROUTE[19][0],
        )
        self.assertGreaterEqual(state["samples"][0]["markers"], 4)
        self.assertGreaterEqual(state["samples"][0]["corners"], 4)
        self.assertLess(state["samples"][0]["reprojection_error_px"], 1.0)
        validated = self.simulator.calibration_validate()
        self.assertTrue(validated["validation"]["accepted"])
        self.assertEqual(validated["active_source"], "none")
        self.assertIsNone(validated["reference"])
        self.assertLess(validated["validation"]["translation_error_mm"], 2.0)
        self.assertLess(validated["validation"]["rotation_error_deg"], .5)
        self.assertTrue(self.simulator.calibration_image(0).startswith(b"\xff\xd8"))
        self.assertEqual(self.simulator.calibration_apply()["active_source"], "student")
        left = self.simulator.calibration_leave()
        self.assertFalse(left["board"]["attached"])
        self.assertEqual(left["active_source"], "student")
        reset = self.simulator.reset()["calibration"]
        self.assertEqual(reset["active_source"], "student")
        self.assertEqual(reset["estimate"], validated["estimate"])
        self.assertEqual(len(reset["samples"]), 20)
        self.assertEqual(self.simulator.calibration_restore()["active_source"], "reference")

    def test_calibration_skips_use_fallbacks_and_stop_at_end_of_route(self):
        sim = self.simulator
        sim.calibration_start()
        with self.assertRaisesRegex(MotionRejected, "uncaptured"):
            sim.calibration_next(skip=True)
        sim.calibration_next()
        sim.calibration_move()
        sim.data.qpos[sim._qpos] = sim._goal
        sim._path = None
        mujoco.mj_forward(sim.model, sim.data)
        saved = sim.calibration_capture()["samples"]
        with self.assertRaisesRegex(MotionRejected, "uncaptured"):
            sim.calibration_next(skip=True)
        state = sim.calibration_next()
        source_index = 1
        for number in range(2, 29):
            candidate = state["route"]["candidate"]
            self.assertEqual(candidate["number"], number)
            if number in (5, 9, 16):
                self.assertIsNone(candidate["source_suggestion_index"])
            else:
                self.assertEqual(candidate["source_suggestion_index"], source_index)
                self.assertEqual(candidate["label"], PHYSICAL_CALIBRATION_ROUTE[source_index][0])
                source_index += 1
            self.assertEqual(candidate["fallback"], number > 23)
            state = sim.calibration_next(skip=True)
        self.assertTrue(state["route"]["exhausted"])
        self.assertIsNone(state["route"]["candidate"])
        self.assertEqual(state["samples"], saved)
        self.assertEqual(state["route"]["skipped"], list(range(1, 28)))
        self.assertEqual(sim.calibration_next()["route"]["candidate"]["number"], 2)
        self.assertEqual(sim.calibration_reset()["route"]["skipped"], [])
        sim.calibration_leave()

    def test_standalone_camera_rejects_bad_views_and_recovers_on_the_next_pose(self):
        missing = Path(self.temporary.name) / "no-camera-override.calib"
        with Simulator(autostart=False, calibration_path=missing) as sim:
            sim.calibration_start()
            state = sim.calibration_next()
            for number in (5, 9, 16):
                while state["route"]["candidate"]["number"] < number:
                    state = sim.calibration_next(skip=True)
                for expected in ("detection_failed", "ready_to_capture"):
                    sim.calibration_move()
                    for _ in range(1000):
                        sim._step_kinematic_servo(.02)
                        if sim._path is None:
                            break
                    self.assertIsNone(sim._path)
                    sim._sensor_last_render_at = 0
                    sim.refresh_frame()
                    sim._update_calibration_motion_status_locked()
                    state = sim.calibration_state()
                    self.assertEqual(state["status"], expected)
                    self.assertEqual(state["readiness"]["capture_ready"], expected == "ready_to_capture")
                    state = sim.calibration_next(skip=True)

    def test_calibration_retry_reuses_pose_without_counting_a_bad_image(self):
        sim = self.simulator
        sim.calibration_start()
        sim.calibration_next()
        sim.calibration_move()
        sim.data.qpos[sim._qpos] = sim._goal
        sim._path = None
        mujoco.mj_forward(sim.model, sim.data)
        with patch.object(sim, "_detect_charuco_board_locked", side_effect=MotionRejected("bad frame")):
            with self.assertRaisesRegex(MotionRejected, "Skip pose"):
                sim.calibration_capture()
        state = sim.calibration_state()
        self.assertEqual(state["status"], "detection_failed")
        self.assertEqual(state["samples"], [])
        self.assertIsNone(sim._sensor_qpos)
        retried = sim.calibration_capture()
        self.assertEqual([s["index"] for s in retried["samples"]], [0])
        self.assertEqual(retried["route"]["skipped"], [])
        sim.calibration_leave()

    def test_calibration_next_pose_updates_the_visible_candidate(self):
        self.simulator.calibration_start()
        first = self.simulator.calibration_next()
        second = self.simulator.calibration_next()
        self.assertEqual(first["route"]["current"], 0)
        self.assertEqual(second["route"]["current"], 1)
        self.assertEqual(second["status"], "candidate")
        self.assertEqual(len(first["route"]["candidate"]["outline"]), 4)
        self.assertNotEqual(first["route"]["candidate"]["outline"], second["route"]["candidate"]["outline"])
        self.assertIsNone(self.simulator.calibration_leave()["route"]["candidate"]["outline"])
        self.assertNotEqual(
            first["route"]["candidate"]["joints_deg"],
            second["route"]["candidate"]["joints_deg"],
        )

    def test_calibration_pose_cannot_be_captured_twice(self):
        import mujoco

        self.simulator.calibration_start()
        self.simulator.calibration_next()
        self.simulator.calibration_move()
        with self.simulator._lock:
            joints, _, _ = self.simulator._calibration_route_pose_locked(0)
            self.simulator.data.qpos[self.simulator._qpos] = joints
            mujoco.mj_forward(self.simulator.model, self.simulator.data)

        captured = self.simulator.calibration_capture()
        self.assertTrue(captured["readiness"]["already_captured"])
        self.assertFalse(captured["readiness"]["capture_ready"])
        with self.assertRaisesRegex(MotionRejected, "already captured"):
            self.simulator.calibration_capture()

    def test_calibration_targets_are_visible_but_not_part_of_the_observation(self):
        sim = self.simulator
        sim.calibration_start()
        sim.calibration_next()
        sim.refresh_frame()
        raw = sim.sensor_frame("rgb")
        original = sim._sensor_rgb.copy()

        def colour_count(jpeg, lower, upper):
            image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            return cv2.countNonZero(cv2.inRange(image, lower, upper))

        orange = (0, 100, 210), (55, 190, 255)
        green = (45, 205, 30), (115, 255, 115)
        for markers in (False, True):
            self.assertGreater(colour_count(sim.calibration_display_frame(markers=markers), *orange), 1500)
        self.assertGreater(colour_count(sim.frame(), *orange), 250)
        self.assertEqual(raw, sim.sensor_frame("rgb"))
        np.testing.assert_array_equal(original, sim._sensor_rgb)

        sim.calibration_move()
        sim.data.qpos[sim._qpos] = sim._goal
        sim._path = None
        mujoco.mj_forward(sim.model, sim.data)
        sim._sensor_last_render_at = 0
        sim.refresh_frame()
        self.assertGreater(colour_count(sim.calibration_display_frame(), *green), 1500)
        self.assertGreater(colour_count(sim.frame(), *green), 250)
        sim.calibration_capture()
        self.assertEqual(sim.calibration_display_frame(), sim.sensor_frame("rgb"))
        self.assertEqual(sim.calibration_image(0), sim._calibration_overlay_frame)
        sim.calibration_leave()

    def test_optional_return_waits_for_home_before_next_pose(self):
        sim = self.simulator
        sim.calibration_start()
        sim.calibration_next()
        sim.calibration_move()
        sim.data.qpos[sim._qpos] = sim._goal
        mujoco.mj_forward(sim.model, sim.data)
        sim._path = None
        with self.assertRaisesRegex(MotionRejected, "return_home"):
            sim.calibration_capture(return_home="false")
        state = sim.calibration_capture(return_home=True)
        self.assertEqual(state["home"], "returning")
        with self.assertRaisesRegex(MotionRejected, "reaches Home"):
            sim.calibration_next()
        with self.assertRaisesRegex(MotionRejected, "reaches Home"):
            sim.calibration_move()
        sim.stop()
        sim._update_calibration_motion_status_locked()
        self.assertEqual(sim.calibration_state()["home"], "interrupted")
        with self.assertRaisesRegex(MotionRejected, "Return home"):
            sim.calibration_next()
        sim.go_home()
        for _ in range(500):
            sim._step_kinematic_servo(.02)
            sim._update_calibration_motion_status_locked()
            if sim._path is None:
                break
        self.assertEqual(sim.calibration_state()["home"], "reached")
        next_pose = sim.calibration_next()
        self.assertEqual(next_pose["route"]["current"], 1)
        self.assertIsNone(next_pose["home"])
        self.assertEqual(len(next_pose["samples"]), 1)
        sim.calibration_leave()

    def test_blocked_home_preserves_captures_and_does_not_retry_motion(self):
        sim = self.simulator
        sim.calibration_start()
        sim.calibration_next()
        sim.calibration_move()
        sim.data.qpos[sim._qpos] = sim._goal
        mujoco.mj_forward(sim.model, sim.data)
        sim._path = None
        captured = sim.calibration_capture()
        before = sim.data.qpos.copy()
        with patch.object(sim, "go_home", side_effect=MotionRejected("path intersects protection zone")) as home:
            sim._finish_collection_locked()
            sim._update_calibration_motion_status_locked()
            home.assert_called_once()
        state = sim.calibration_state()
        self.assertEqual(state["home"], "blocked")
        self.assertEqual(state["samples"], captured["samples"])
        self.assertIsNone(sim._path)
        np.testing.assert_array_equal(before, sim.data.qpos)
        sim.calibration_leave()

    def test_camera_has_no_stand_and_is_separate_from_sensor_images(self):
        sim = self.simulator
        sim.calibration_leave()
        for name in ("d435_stand_base", "d435_stand_post"):
            self.assertEqual(mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, name), -1)
        sim.frame(show_camera=False)
        sim.frame(show_camera=True)
        sim.refresh_frame()
        self.assertIsNone(sim._frame_error)
        camera_frame = sim.frame(show_camera=True)
        self.assertNotEqual(sim.frame(), camera_frame)
        # Toggling axes should not briefly switch to the camera-free image.
        self.assertEqual(sim.frame(show_camera=True, base_axes=True), camera_frame)
        sim.refresh_frame()
        self.assertNotEqual(sim.frame(show_camera=True, base_axes=True), camera_frame)
        self.assertEqual(sim.model.geom("d435_body").group[0], 5)
        self.assertEqual(mujoco.MjvOption().geomgroup[5], 0)

    def test_perception_camera_uses_active_calibration(self):
        calibration = Path(__file__).with_name("fixtures") / "eye_to_hand.calib"
        with Simulator(autostart=False, calibration_path=calibration) as simulator:
            camera = simulator.state()["perception_camera"]
            self.assertEqual(camera["model"], "Intel RealSense D435")
            self.assertTrue(camera["calibration_loaded"])
            np.testing.assert_allclose(camera["position"], [1.125, -0.05, 1.025])
            np.testing.assert_allclose(camera["quaternion_wxyz"], [1, 0, 0, 0])

    def test_virtual_camera_defaults_to_the_model_without_calibration_file(self):
        calibration = Path(self.temporary.name) / "not-installed.calib"
        with Simulator(autostart=False, calibration_path=calibration) as simulator:
            camera = simulator.state()["perception_camera"]
            self.assertFalse(camera["calibration_loaded"])
            model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
            camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "d435_camera_link")
            np.testing.assert_allclose(camera["position"], model.body_pos[camera_id])
            np.testing.assert_allclose(camera["quaternion_wxyz"], model.body_quat[camera_id])

    def test_classroom_modes_gate_vision_without_changing_motion(self):
        initial_targets = self.simulator.state()["joint_targets"]
        s1 = self.simulator.set_mode("s1")
        self.assertEqual(s1["mode"], "s1")
        self.assertFalse(s1["perception_enabled"])
        self.assertEqual(s1["joint_targets"], initial_targets)
        self.assertFalse(self.simulator.perception()["enabled"])
        self.assertIsNone(self.simulator.sensor_frame("rgb"))
        with self.assertRaises(MotionRejected):
            self.simulator.set_perception_config({"h_min": 60})

        s2 = self.simulator.set_mode("s2")
        self.assertEqual(s2["mode"], "s2")
        self.assertTrue(s2["perception_enabled"])
        self.assertTrue(self.simulator.perception()["enabled"])

    def test_invalid_classroom_mode_is_rejected(self):
        with self.assertRaises(ValueError):
            self.simulator.set_mode("camera-only")

    def test_opencv_segmentation_deprojects_to_camera_and_base_frames(self):
        rgb = np.zeros((100, 120, 3), dtype=np.uint8)
        rgb[30:70, 50:80] = [25, 165, 145]
        depth = np.full((100, 120), 0.8, dtype=np.float32)
        result, mask, overlay = self.simulator._detect_object(
            rgb,
            depth,
            np.zeros(3),
            np.array([0.0, 0.0, 1.0]),
            np.array([0.0, -1.0, 0.0]),
            dict(DEFAULT_PERCEPTION_CONFIG),
            90.0,
        )
        self.assertTrue(result["detected"])
        self.assertAlmostEqual(result["pixel"]["u"], 64, delta=1)
        self.assertAlmostEqual(result["pixel"]["v"], 49, delta=1)
        self.assertAlmostEqual(result["depth_m"], 0.8, places=5)
        np.testing.assert_allclose(
            result["camera_point_m"], result["base_point_m"], atol=1e-9
        )
        self.assertGreater(np.count_nonzero(mask), 1000)
        self.assertEqual(overlay.shape, rgb.shape)

    def test_s2_robot_coordinates_require_applied_calibration_even_for_snapshots(self):
        with Simulator(autostart=False, mode="s2") as sim:
            sim.set_object_enabled(True)
            sim._render_sensor_locked()
            robot_fields = {"camera_to_base", "camera_pose", "base_point_m", "grasp_pose", "object_center_m"}
            self.assertEqual(sim.calibration_state()["active_source"], "none")
            self.assertIsNone(sim.calibration_state()["reference"])
            rgb, info = sim.detection_frame()
            self.assertEqual(rgb, sim.sensor_frame("rgb"))
            self.assertEqual(info["contour"], sim.vision_snapshot()[0]["contour"])
            bounds = cv2.boundingRect(np.asarray(info["contour"], dtype=np.int32))
            self.assertEqual(info["bounding_box"], dict(zip(("x", "y", "width", "height"), bounds)))
            for frame in [sim.perception(), sim.vision_snapshot()[0]]:
                self.assertTrue(frame["detected"])
                self.assertIn("pixel", frame)
                self.assertIn("camera_point_m", frame)
                self.assertTrue(robot_fields.isdisjoint(frame))
            with self.assertRaisesRegex(MotionRejected, "Camera calibration is required to calculate robot coordinates"):
                sim.vision_snapshot(require_object=True)
            with self.assertRaisesRegex(MotionRejected, "validate"):
                sim.calibration_apply()
            sim.calibration_restore()
            sim._render_sensor_locked()
            self.assertTrue(robot_fields.issubset(sim.vision_snapshot(require_object=True)[0]))
            self.assertEqual(sim.go_home()["calibration"]["active_source"], "reference")
            self.assertEqual(sim.reset()["calibration"]["active_source"], "reference")
            sim._render_sensor_locked()
            sim.calibration_reset()
            self.assertTrue(robot_fields.isdisjoint(sim.perception()))
            sim.calibration_leave()
            sim._render_sensor_locked()
            self.assertTrue(robot_fields.isdisjoint(sim.vision_snapshot()[0]))

    def test_rgbd_grasp_matches_demo_and_switches_to_overhead_near_base(self):
        with Simulator(autostart=False, mode="s2") as sim:
            sim.calibration_restore()
            sim.set_object_enabled(True)
            sim._render_sensor_locked()
            default = sim.perception()["grasp_pose"]
            np.testing.assert_allclose(default["position"], [.535, .1, .072], atol=.0011)
            self.assertEqual(default["pregrasp_offset"], [-.1, 0, 0])
            self.assertEqual(default["lift_height"], .12)
            for x, y, expected, roll in ((.65, 0, [.485, 0, .072], 90),
                                         (.55, -.1, [.55, -.1, .264], 180)):
                sim.set_object_pose([x, y, .07175], [.707, 0, 0, .707])
                sim._render_sensor_locked()
                pose = sim.perception()["grasp_pose"]
                np.testing.assert_allclose(pose["position"], expected, atol=.0011)
                self.assertEqual(pose["rpy_deg"], [roll, 0, 90])
                self.assertEqual(pose["pregrasp_offset"], [0, 0, .12])
                self.assertEqual(pose["closure"], .42)
            sim.set_object_pose([.65, 0, .07175], [1, 0, 0, 0])
            sim._render_sensor_locked()
            self.assertTrue(sim.perception()["detected"])
            self.assertIsNone(sim.perception()["grasp_pose"])

    def test_perception_threshold_configuration_is_bounded(self):
        configured = self.simulator.set_perception_config(
            {"h_min": 60, "h_max": 105, "min_area": 500}
        )
        self.assertEqual(configured["config"]["h_min"], 60)
        self.assertEqual(configured["config"]["min_area"], 500)
        restored = self.simulator.reset_perception_config()
        self.assertEqual(restored["config"], DEFAULT_PERCEPTION_CONFIG)
        with self.assertRaises(MotionRejected):
            self.simulator.set_perception_config({"h_min": 120, "h_max": 80})
        with self.assertRaises(MotionRejected):
            self.simulator.set_perception_config({"s_min": 300})

    def test_cartesian_jog_and_quaternion_conversion(self):
        state = self.simulator.state()
        initial_target = np.asarray(state["tcp_target"]["position"])
        rotation = _quaternion_to_matrix(np.asarray(state["tcp"]["quaternion"]))
        round_trip = _matrix_to_quaternion(rotation)
        self.assertAlmostEqual(abs(float(np.dot(round_trip, state["tcp"]["quaternion"]))), 1.0, places=6)
        result = self.simulator.jog_cartesian([0.002, 0, 0])
        self.assertEqual(len(result["joint_targets"]), 7)
        np.testing.assert_allclose(
            result["tcp_target"]["position"],
            initial_target + np.array([0.002, 0.0, 0.0]),
            atol=1e-12,
        )
        rotated = self.simulator.jog_cartesian_axis("yaw", 0.5)
        self.assertEqual(len(rotated["tcp"]["quaternion"]), 4)
        np.testing.assert_allclose(
            rotated["tcp_target"]["position"],
            result["tcp_target"]["position"],
            atol=1e-12,
        )

    def test_enabled_zone_rejects_planned_path(self):
        position = self.simulator.state()["tcp"]["position"]
        self.repository.create(
            "zones",
            {
                "name": "TCP keep-out",
                "min": [value - 0.01 for value in position],
                "max": [value + 0.01 for value in position],
            },
        )
        try:
            with self.assertRaisesRegex(MotionRejected, "TCP keep-out"):
                self.simulator.jog_cartesian([0.02, 0, 0])
        finally:
            zone = self.repository.list("zones")[0]
            self.repository.delete("zones", zone["id"])


if __name__ == "__main__":
    unittest.main()
