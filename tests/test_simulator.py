import tempfile
import unittest
from pathlib import Path

import numpy as np

from simulation.kinova_webapp.repository import Repository
from simulation.kinova_webapp.simulator import (
    HOME,
    MODEL_PATH,
    MotionRejected,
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
        self.simulator.reset()

    def test_exact_model_and_named_joint_binding(self):
        self.assertTrue(MODEL_PATH.is_file())
        self.assertEqual(self.simulator.model_path, MODEL_PATH.resolve())
        state = self.simulator.state()
        np.testing.assert_allclose(state["joints"], HOME, atol=1e-9)
        self.assertEqual(len(state["joint_velocities"]), 7)
        self.assertEqual(len(state["tcp"]["position"]), 3)

    def test_joint_target_limits_and_pd_control(self):
        target = HOME.copy()
        target[0] += 0.1
        state = self.simulator.set_joint_targets(target)
        np.testing.assert_allclose(state["joint_targets"], target)
        with self.simulator._lock:
            self.simulator._apply_control()
            self.assertGreater(self.simulator.data.ctrl[self.simulator._actuators[0]], 0)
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
        rotation = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)
        quaternion = _matrix_to_quaternion(rotation)
        self.simulator.set_cartesian_target([0.532, 0.0, 0.07175], quaternion)
        with self.simulator._lock:
            self.simulator._target = self.simulator._goal.copy()
            self.simulator.data.qpos[self.simulator._qpos] = self.simulator._target
            np.testing.assert_allclose(
                self.simulator.data.qpos[
                    self.simulator._object_qpos : self.simulator._object_qpos + 2
                ],
                [0.65, 0.0],
                atol=1e-6,
            )
            import mujoco

            mujoco.mj_forward(self.simulator.model, self.simulator.data)
        self.simulator.set_gripper(0.35)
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
        self.simulator.set_cartesian_target([0.532, 0.0, 0.22175], quaternion)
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

    def test_object_pose_can_be_changed_and_restored(self):
        state = self.simulator.set_object_pose(
            [0.60, 0.10, 0.10],
            [1.0, 0.0, 0.0, 0.0],
        )
        np.testing.assert_allclose(state["object"]["position"], [0.60, 0.10, 0.10])
        restored = self.simulator.reset_object()
        np.testing.assert_allclose(
            restored["object"]["position"], [0.65, 0.0, 0.07175], atol=1e-6
        )
        with self.assertRaises(MotionRejected):
            self.simulator.set_object_pose([1.2, 0.0, 0.1], [1, 0, 0, 0])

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
        with self.assertRaises(MotionRejected):
            self.simulator.set_speed_scale(0.05)
        with self.assertRaises(MotionRejected):
            self.simulator.set_speed_scale(1.1)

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
