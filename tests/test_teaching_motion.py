"""Student-visible S1 trajectories, not just endpoint IK or a preflight result."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from simulation.kinova_webapp.app.repository import Repository
from simulation.kinova_webapp.app.simulator import HOME, MotionRejected, Simulator
from simulation.kinova_webapp.app.vision_task import VisionTrial
from simulation.kinova_webapp.tests.test_code_lab import SOLUTIONS


class TeachingMotionTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.repo = Repository(Path(directory.name) / "state.json")
        self.sim = Simulator(self.repo, autostart=False, mode="s1")
        self.addCleanup(self.sim.close)

    def settle(self, dt=.01):
        points = [self.sim._tcp_pose_locked()[0]]
        for _ in range(5000):
            self.sim._step_kinematic_servo(dt)
            points.append(self.sim._tcp_pose_locked()[0])
            if self.sim._path is None and abs(self.sim._gripper_reference-self.sim._gripper_target) < 1e-9:
                self.assertIsNone(self.sim.state()["error"])
                return np.array(points)
        self.fail("Motion did not finish")

    def test_synchronized_joints_and_reported_velocity(self):
        delta = np.deg2rad([48, -9, 0, 0, 0, 0, 0])
        self.sim.set_joint_targets(HOME + delta)
        rates = []
        previous = HOME
        while self.sim._path is not None:
            self.sim._step_kinematic_servo(.01)
            q = self.sim.data.qpos[self.sim._qpos].copy()
            np.testing.assert_allclose((q-previous)/.01, self.sim.state()["joint_velocities"], atol=1e-12)
            self.assertAlmostEqual((q[0]-HOME[0])/delta[0], (q[1]-HOME[1])/delta[1], places=9)
            rates.append((q[0]-previous[0])/.01)
            previous = q
            self.assertLess(len(rates), 1000)
        self.assertLess(rates[0], max(rates)*.05)
        self.assertLess(rates[-1], max(rates)*.05)

    def test_mixed_joint_zone_preflight_activation_and_runtime_stop(self):
        delta = np.deg2rad([48, -9, 0, 0, 0, 0, 0])
        center = self.sim._probe_pose(HOME + .5*delta)[0]
        zone = dict(name="Path sphere", shape="sphere", center=center.tolist(), radius=.012)
        blocked = self.repo.create("zones", zone)
        with self.assertRaisesRegex(MotionRejected, "Path sphere"):
            self.sim.set_joint_targets(HOME+delta)
        self.repo.delete("zones", blocked["id"])
        self.sim.set_joint_targets(HOME+delta)
        with self.sim.zone_activation_guard() as validate, self.assertRaisesRegex(MotionRejected, "moving through"):
            validate(zone)
        # Independent servo backstop, even if an external store update did
        # not pass through the normal guarded HTTP activation route.
        self.repo.create("zones", zone)
        for _ in range(100):
            self.sim._step_kinematic_servo(.05)
            self.assertGreater(np.linalg.norm(self.sim._tcp_pose_locked()[0]-center), .012)
            if self.sim._stopped:
                break
        self.assertTrue(self.sim._stopped)
        self.assertIn("Path sphere", self.sim.state()["error"])

    def test_half_turn_rotates_or_explicitly_rejects_without_partial_motion(self):
        start, r = self.sim._tcp_pose_locked()
        wrist_flip = r @ np.diag([-1., -1., 1.])
        self.sim.set_cartesian_target(start, matrix=wrist_flip)
        points = self.settle()
        self.assertLess(np.max(np.linalg.norm(points-start, axis=1)), .001)
        np.testing.assert_allclose(self.sim._tcp_pose_locked()[1], wrist_flip, atol=.001)
        self.sim.reset()
        other_flip = r @ np.diag([1., -1., -1.])
        try:
            self.sim.set_cartesian_target(start, matrix=other_flip)
        except MotionRejected:
            np.testing.assert_allclose(self.sim.state()["joint_targets"], HOME)
            self.assertFalse(self.sim.state()["motion_active"])
        else:
            self.settle()
            np.testing.assert_allclose(self.sim._tcp_pose_locked()[1], other_flip, atol=.001)

    def test_gripper_blocks_palm_and_swept_finger_collisions_before_motion(self):
        self.sim.set_object_enabled(True)
        for x in (.532, .556):
            with self.assertRaisesRegex(MotionRejected, "Gripper collision"):
                self.sim.set_cartesian_target([x, 0, .072], [.5]*4)
            self.assertFalse(self.sim.state()["motion_active"])
            np.testing.assert_allclose(self.sim.state()["joints"], HOME)
        # Clear on either side, but the open fingers sweep through the box.
        self.sim.set_object_enabled(False)
        self.sim.set_cartesian_target([.485, -.14, .072], [.5]*4)
        self.settle()
        self.sim.set_object_enabled(True)
        with self.assertRaisesRegex(MotionRejected, "finger"):
            self.sim.set_cartesian_target([.485, .14, .072], [.5]*4)
        self.assertFalse(self.sim.state()["motion_active"])

    def test_object_activated_during_motion_stops_at_last_clear_pose(self):
        self.sim.set_cartesian_target([.556, 0, .072], [.5]*4)
        self.sim._step_kinematic_servo(.02)
        self.sim.set_object_enabled(True)
        for _ in range(500):
            previous = self.sim.state()["joints"]
            self.sim._step_kinematic_servo(.025)
            if self.sim._stopped:
                break
        state = self.sim.state()
        self.assertTrue(state["stopped"])
        self.assertIn("Gripper collision", state["error"])
        self.assertEqual(state["joints"], previous)
        self.assertFalse(state["motion_active"])
        self.assertIsNone(self.sim._gripper_collision(previous, 0))

    def test_off_center_closure_and_moving_box_into_gripper_are_rejected(self):
        self.sim.set_object_enabled(True)
        self.sim.set_cartesian_target([.485, .005, .072], [.5]*4)
        self.settle()
        original = self.sim.state()
        with self.assertRaisesRegex(MotionRejected, "finger"):
            self.sim.set_gripper(1)
        with self.assertRaisesRegex(MotionRejected, "finger"):
            self.sim.execute_action(dict(type="joint", joints=HOME, gripper=.42))
        with self.assertRaisesRegex(MotionRejected, "Gripper collision"):
            self.sim.set_object_pose([.55, .005, .072], [.707, 0, 0, .707])
        self.assertEqual(self.sim.state()["object"], original["object"])
        self.assertFalse(self.sim.state()["motion_active"])
        self.assertFalse(self.sim.state()["object_grasped"])
        self.assertEqual(self.sim.state()["gripper_target"], 0)

    def test_near_contact_is_not_a_grasp_until_the_fingers_close(self):
        self.sim.set_object_enabled(True)
        self.sim.set_cartesian_target([.485, .001, .072], [.5]*4)
        self.settle()
        self.sim.set_gripper(.35)
        self.settle()
        self.assertFalse(self.sim.state()["object_grasped"])
        self.sim.set_gripper(1)
        self.settle()
        self.assertTrue(self.sim.state()["object_grasped"])
        closure = self.sim.state()["gripper"]
        self.assertLess(closure, .42)
        self.assertIsNone(self.sim._gripper_collision(self.sim.state()["joints"], closure))
        self.assertEqual(self.sim.set_gripper(1)["gripper_target"], closure)
        self.sim.set_gripper(0)
        self.settle()
        self.assertFalse(self.sim.state()["object_grasped"])

    def test_tp1_wall_and_table_and_twenty_cm_pick_place(self):
        for name, lo, hi in (("Wall", [0,.4,.02], [.9,.45,.52]), ("Table", [0,-.3125,-.02], [1,.3125,.02])):
            with self.sim.zone_activation_guard() as validate:
                self.repo.create("zones", dict(name=name, min=lo, max=hi), validate_candidate=validate)
        def move(position):
            self.sim.set_cartesian_target(position, [.5]*4)
            return self.settle()
        move([.45,-.1,.43])
        self.sim.go_home()
        self.settle()
        with self.assertRaisesRegex(MotionRejected, "Wall"):
            move([.45,.48,.43])
        self.sim.set_object_enabled(True)
        # The red platform's upper face is 20 mm above the worktable.
        height = .02 + .07175
        self.assertAlmostEqual(self.sim.state()["object"]["z"], height)
        move([.485,0,.18])
        move([.485,0,height])
        self.sim.set_gripper(.42)
        self.settle()
        self.assertTrue(self.sim.state()["object_grasped"])
        lift = move([.485,0,.22])
        np.testing.assert_allclose(lift[:,0], .485, atol=.001)
        np.testing.assert_allclose(lift[:,1], 0, atol=.001)
        transfer = move([.485,.2,.22])
        np.testing.assert_allclose(transfer[:,0], .485, atol=.001)
        np.testing.assert_allclose(transfer[:,2], .22, atol=.001)
        move([.485,.2,height])
        self.sim.set_gripper(0)
        self.settle()
        move([.485,.2,.22])
        self.assertFalse(self.sim.state()["object_grasped"])
        np.testing.assert_allclose(self.sim.state()["object"]["position"], [.65,.2,height], atol=.002)

    def test_carried_box_cannot_cross_wall_but_can_be_released_on_cylinder(self):
        self.sim.set_mode("s2")
        with self.sim.zone_activation_guard() as validate:
            self.repo.create("zones", dict(name="Platform", shape="cylinder", center=[.70,-.05,.02],
                                           height=.04, radius=.065), validate_candidate=validate)
        self.sim.set_object_enabled(True)

        def move(x, y, z):
            self.sim.set_cartesian_target([x, y, z], [.5]*4)
            self.settle(.02)

        move(.435, .1, .072)
        move(.535, .1, .072)
        self.sim.set_gripper(.42)
        self.settle(.02)
        self.assertTrue(self.sim.state()["object_grasped"])
        move(.535, .1, .192)
        # Only the far edge of the box crosses this wall, midway through transfer.
        with self.sim.zone_activation_guard() as validate:
            wall = self.repo.create("zones", dict(name="Side wall", min=[.728,.02,.15],
                                                 max=[.734,.03,.24]), validate_candidate=validate)
        with self.assertRaisesRegex(MotionRejected, "carried object.*Side wall"):
            move(.535, -.05, .192)
        self.repo.delete("zones", wall["id"])
        move(.535, -.05, .192)
        with self.assertRaisesRegex(MotionRejected, "carried object.*Platform"):
            move(.535, -.05, .072)
        self.assertFalse(self.sim.state()["motion_active"])
        move(.535, -.05, .112)
        self.sim.set_gripper(0.)
        self.settle(.02)
        move(.435, -.05, .112)
        for _ in range(300):
            self.sim._step_kinematic_servo(.01)
        self.assertFalse(self.sim.state()["object_grasped"])
        np.testing.assert_allclose(self.sim.state()["object"]["position"], [.70,-.05,.11175], atol=.001)

    def test_camera_guided_pick_and_place_onto_and_off_a_platform(self):
        self.sim.set_mode("s2")
        self.sim.calibration_restore()
        sources = {key: value for key, value in SOLUTIONS.items() if key != "mask-quality"}
        with self.sim.zone_activation_guard() as validate:
            self.repo.create("zones", dict(name="Platform", shape="cylinder", center=[.70,-.05,.02],
                                           height=.04, radius=.065), validate_candidate=validate)
        self.sim.set_object_enabled(True)
        for dy, dz in ((-.15, .04), (.15, -.04)):
            trial = VisionTrial(self.sim, self.repo)
            for _ in range(250):
                self.sim._step_kinematic_servo(.01)
            self.sim._render_sensor_locked()
            body = {"sources": sources, "offset": [0.,0.,0.], "destination": [0.,dy,0.]}
            target = trial.build(body)
            self.assertAlmostEqual(target["placement_dz"], dz)
            self.assertAlmostEqual(target["place"][2] - target["grasp"][2], dz)
            self.assertAlmostEqual(target["lift"][2], target["transfer"][2])
            sequence = trial.prepare({**body, "id": target["id"]})
            self.assertTrue(trial.begin(sequence))
            for action_id in sequence["action_ids"]:
                self.sim.execute_action(self.repo.get("actions", action_id))
                self.settle(.02)
                trial.observe(self.sim.state())
            trial.finish(self.sim.state())
            self.assertTrue(trial.result["verified"], trial.result["message"])
            self.assertAlmostEqual(self.sim.state()["object"]["z"], .07175 + max(0., dz), delta=.001)
            self.sim.go_home()
            self.settle(.02)

    def test_stop_holds_immediately_and_discards_the_remaining_path(self):
        self.sim.set_joint_targets(HOME+[1.,0,0,0,0,0,0])
        self.sim._step_kinematic_servo(.05)
        result = self.sim.stop()
        self.assertFalse(result["motion_active"])
        self.assertEqual(result["joint_velocities"], [0.]*7)
        for _ in range(5):
            self.sim._step_kinematic_servo(.05)
        np.testing.assert_allclose(self.sim.state()["joints"], result["joints"])

    def test_slowdown_setting_change_retimes_without_changing_the_path(self):
        delta = np.deg2rad([48, -9, 0, 0, 0, 0, 0])
        self.sim.set_joint_targets(HOME + delta)
        for _ in range(75):
            self.sim._step_kinematic_servo(.01)
        before = self.sim._joint_velocity[0]
        self.sim.set_speed_scale(.1)
        self.sim._step_kinematic_servo(.01)
        self.assertAlmostEqual(self.sim._joint_velocity[0], before, delta=.02)
        for _ in range(60):
            self.sim._step_kinematic_servo(.01)
        self.assertLessEqual(self.sim._joint_velocity[0], .070001)
        self.settle()
        np.testing.assert_allclose(self.sim.state()["joints"], HOME + delta)

    def test_curved_action_preflights_the_curve_not_the_endpoint_chord(self):
        start, _ = self.sim._tcp_pose_locked()
        end = start + [0, .12, 0]
        controls = [start + [0, .04, .08], start + [0, .08, .08]]
        action = dict(type="cartesian", name="Arc", position=end, bezier_controls=controls,
                      smooth=True, duration=1, quaternion=self.sim.state()["tcp"]["quaternion"])
        center = start + [0, .06, .06]
        zone = self.repo.create("zones", dict(name="Arc obstacle", shape="sphere",
                                              center=center.tolist(), radius=.005))
        with self.assertRaisesRegex(MotionRejected, "Arc obstacle"):
            self.sim.execute_action(action)
        self.repo.delete("zones", zone["id"])
        self.sim.execute_action(action)
        points = self.settle()
        self.assertLess(np.min(np.linalg.norm(points-center, axis=1)), .002)

    def test_estimated_completion_is_not_success_for_wrong_tool_orientation(self):
        self.sim.set_joint_targets(HOME + [.1,0,0,0,0,0,0])
        self.sim._tcp_goal_matrix = self.sim._tcp_goal_matrix @ np.diag([-1.,-1.,1.])
        for _ in range(500):
            self.sim._step_kinematic_servo(.01)
            if self.sim._path is None:
                break
        self.assertTrue(self.sim.state()["stopped"])
        self.assertIn("not reached", self.sim.state()["error"])
