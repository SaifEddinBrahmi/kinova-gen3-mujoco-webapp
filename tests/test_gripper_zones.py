"""Protection must follow the actual 2F-85, even with a stationary TCP."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from simulation.kinova_webapp.app.repository import Repository, point_in_zone, zone_envelope
from simulation.kinova_webapp.app.simulator import HOME, MotionRejected, Simulator


class GripperZoneTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.repo = Repository(Path(directory.name) / "state.json")
        self.sim = Simulator(self.repo, autostart=False, mode="s1")
        self.addCleanup(self.sim.close)

    def activate(self, **zone):
        with self.sim.zone_activation_guard() as validate:
            return self.repo.create("zones", {"name":"Fixture", **zone}, validate_candidate=validate)

    def test_table_is_protected_without_student_zones_in_both_modes(self):
        for mode in ("s1", "s2"):
            self.sim.set_mode(mode)
            self.sim.reset()
            self.assertEqual(self.repo.list("zones"), [])
            with self.assertRaisesRegex(MotionRejected, "Table collision"):
                self.sim.set_cartesian_target([.485, 0, .010], [.5]*4)
            self.assertFalse(self.sim.state()["motion_active"])
            np.testing.assert_allclose(self.sim.state()["joints"], HOME)
            self.sim.set_cartesian_target([.485, 0, .072], [.5]*4)
            for _ in range(500):
                self.sim._step_kinematic_servo(.025)
                if self.sim._path is None:
                    break
            self.assertIsNone(self.sim.state()["error"])
            np.testing.assert_allclose(self.sim.state()["tcp"]["position"], [.485, 0, .072], atol=.0005)

    def test_overlap_preview_and_activation_for_every_shape_in_both_modes(self):
        for mode in ("s1", "s2"):
            self.sim.set_mode(mode)
            for geom, name in self.sim._gripper_meshes.items():
                center = self.sim.data.geom_xpos[geom].copy()
                for zone in (dict(shape="sphere", center=center.tolist(), radius=.003),
                             dict(shape="cylinder", center=center.tolist(), radius=.003, height=.006),
                             dict(shape="box", min=(center-.003).tolist(), max=(center+.003).tolist())):
                    with self.subTest(mode=mode, part=name, shape=zone["shape"]):
                        self.assertFalse(point_in_zone(self.sim.state()["tcp"]["position"], zone))
                        self.assertIn("touches the gripper", self.sim.zone_overlap_warning(zone))
                        with self.assertRaisesRegex(MotionRejected, "touches the gripper"):
                            self.activate(**zone)
            self.assertFalse(self.repo.enabled_zones())

    def test_zone_and_object_edits_cannot_create_an_overlap(self):
        self.sim.set_object_enabled(True)
        for zone in (dict(shape="sphere", center=[.65,0,.07], radius=.01),
                     dict(shape="cylinder", center=[.65,0,.07], radius=.02, height=.02),
                     dict(min=[.64,-.01,.06], max=[.66,.01,.08])):
            with self.subTest(zone=zone):
                self.assertIn("overlaps the object", self.sim.zone_overlap_warning(zone))
                with self.assertRaisesRegex(MotionRejected, "overlaps the object"):
                    self.activate(**zone)
        self.assertFalse(self.repo.enabled_zones())
        self.activate(min=[.55,.1,0], max=[.75,.3,.04])
        with self.assertRaisesRegex(MotionRejected, "overlap zone: Fixture"):
            self.sim.set_object_pose([.65,.2,.072], [1,0,0,0])
        np.testing.assert_allclose(self.sim.state()["object"]["position"], [.65,0,.07175], atol=.001)
        # Vision's Random pose explicitly requests automatic seating.
        state = self.sim.set_object_pose([.65,.2,.07175], [1,0,0,0], on_surface=True)
        self.assertAlmostEqual(state["object"]["z"], .11175)

    def test_only_active_red_surface_supports_free_object(self):
        zone = self.activate(min=[.55,-.1,0], max=[.75,.1,.04],
                             envelope={"thickness_m": .1, "speed_mps": .05})
        self.sim.set_object_enabled(True)
        self.sim.set_object_pose([.65,0,.18], [1,0,0,0])
        for _ in range(300):
            self.sim._step_kinematic_servo(.01)
        self.assertAlmostEqual(self.sim.state()["object"]["z"], .11175, delta=.0001)
        previous = self.sim.state()["grasp_revision"]
        self.repo.update("zones", zone["id"], {"enabled": False})
        for _ in range(300):
            self.sim._step_kinematic_servo(.01)
        self.assertGreater(self.sim.state()["grasp_revision"], previous)
        self.assertAlmostEqual(self.sim.state()["object"]["z"], .07175, delta=.0001)

    def test_swept_finger_blocks_close_open_and_combined_action_but_not_empty_gap(self):
        # Clear at both ends; a pad crosses the 1 mm wall partway through.
        wall = dict(min=[.586,.0285,.426], max=[.59,.0295,.441])
        zone = self.activate(**wall)
        with self.assertRaisesRegex(MotionRejected, "Fixture"):
            self.sim.set_gripper(1)
        with self.assertRaisesRegex(MotionRejected, "Fixture"):
            self.sim.execute_action(dict(type="joint", joints=HOME + .001, gripper=1))
        self.assertFalse(self.sim.state()["motion_active"])
        self.repo.delete("zones", zone["id"])
        self.sim.set_gripper(1)
        with self.assertRaisesRegex(MotionRejected, "moving through"):
            self.activate(**wall)
        for _ in range(41):
            self.sim._step_kinematic_servo(.1)
        self.assertEqual(self.sim.state()["gripper"], 1.)
        self.activate(**wall)
        with self.assertRaisesRegex(MotionRejected, "Fixture"):
            self.sim.set_gripper(0)
        self.assertEqual(self.sim.state()["gripper_target"], 1.)

    def test_wrist_rotation_rejected_even_when_tcp_and_endpoints_are_clear(self):
        self.sim.set_mode("s2")
        q = HOME.copy()
        q[6] += np.pi
        zone = dict(shape="cylinder", center=[.574,-.004,.376], radius=.002, height=.006)
        np.testing.assert_allclose(self.sim._probe_pose(q)[0], self.sim.state()["tcp"]["position"], atol=1e-6)
        self.activate(**zone)
        with self.assertRaisesRegex(MotionRejected, "Fixture"):
            self.sim.set_joint_targets(q)
        self.assertFalse(self.sim.state()["motion_active"])

    def test_reset_cannot_put_open_fingers_back_inside_an_active_zone(self):
        center = self.sim.data.geom("left_finger_pad").xpos.tolist()
        self.sim.set_gripper(1)
        for _ in range(41):
            self.sim._step_kinematic_servo(.1)
        zone = self.activate(shape="sphere", center=center, radius=.002)
        with self.assertRaisesRegex(MotionRejected, "Home overlaps protection zone"):
            self.sim.reset()
        self.assertEqual(self.sim.state()["gripper"], 1.)
        self.repo.delete("zones", zone["id"])
        self.assertEqual(self.sim.reset()["gripper"], 0.)

    def test_runtime_stops_before_new_wall_during_finger_only_motion(self):
        self.sim.set_gripper(1)
        self.repo.create("zones", dict(name="Late wall", min=[.586,.0285,.426], max=[.59,.0295,.441]))
        for _ in range(41):
            self.sim._step_kinematic_servo(.1)
            if self.sim.state()["stopped"]:
                break
        state = self.sim.state()
        self.assertIn("Late wall", state["error"])
        self.assertEqual(state["gripper"], state["gripper_target"])
        self.assertGreater(state["gripper"], 0)
        self.assertLess(state["gripper"], .5)
        self.assertIsNone(self.sim.zone_overlap_warning(self.repo.enabled_zones()[0]))

    def assert_pad_speed_limited(self, zone):
        outer = zone_envelope(zone)
        limit = zone["envelope"]["speed_mps"]
        pad = self.sim.data.geom("left_finger_pad")
        previous = pad.xpos.copy()
        ticks = 0
        for _ in range(1500):
            self.sim._step_kinematic_servo(.02)
            state = self.sim.state()
            self.assertIsNone(state["error"])
            self.assertFalse(point_in_zone(state["tcp"]["position"], outer))
            speed = np.linalg.norm(pad.xpos - previous) / .02
            previous = pad.xpos.copy()
            if state["envelope_limit_mps"] is not None:
                self.assertEqual(state["envelope_limit_mps"], limit)
                self.assertLessEqual(speed, limit + 1e-8)
                ticks += 1
            if not state["motion_active"]:
                break
        else:
            self.fail("Slowed motion stalled")
        self.assertGreater(ticks, 10)

    def test_s1_finger_only_slowdown_without_tcp_motion(self):
        zone = self.activate(min=[.58,.015,.400], max=[.59,.032,.405],
                             envelope=dict(thickness_m=.022, speed_mps=.005))
        self.sim.set_gripper(1)
        self.assert_pad_speed_limited(zone)
        self.assertAlmostEqual(self.sim.state()["gripper"], 1.)
        self.sim.set_gripper(0)
        self.assert_pad_speed_limited(zone)
        self.assertAlmostEqual(self.sim.state()["gripper"], 0.)

    def test_s2_fingertip_slowdown_on_wrist_roll_without_tcp_motion(self):
        self.sim.set_mode("s2")
        zone = self.activate(shape="sphere", center=[.574,-.004,.33], radius=.005,
                             envelope=dict(thickness_m=.04, speed_mps=.012))
        q = HOME.copy()
        q[6] += np.pi / 2
        self.sim.set_joint_targets(q)
        self.assert_pad_speed_limited(zone)
        np.testing.assert_allclose(self.sim.state()["joints"], q, atol=1e-8)

    def test_s2_preview_checks_open_finger_without_moving_the_robot(self):
        self.sim.set_mode("s2")
        target = dict(quaternion=[.5]*4, closure=.42,
                      pregrasp=[.435,.1,.072], grasp=[.535,.1,.072], lift=[.535,.1,.192],
                      transfer=[.535,-.05,.192], place=[.535,-.05,.072], retreat=[.435,-.05,.072])
        self.activate(min=[0,-.4,-.05], max=[1,.4,.02])
        self.sim.set_vision_preview(target)
        self.sim.set_vision_preview(None)
        self.activate(shape="sphere", center=[.65,.155,.072], radius=.004)
        with self.assertRaisesRegex(MotionRejected, "Fixture"):
            self.sim.set_vision_preview(target)
        self.assertIsNone(self.sim._vision_preview)
        np.testing.assert_allclose(self.sim.state()["joints"], HOME)
        self.assertFalse(self.sim.state()["motion_active"])
