import unittest
import tempfile
from http import HTTPStatus
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import Mock, patch

from simulation.kinova_webapp.app.repository import HOME_ACTION_ID, Repository
from simulation.kinova_webapp.app.server import ApiHandler, KinovaServer


class ServerHelpersTests(unittest.TestCase):
    def test_slowdown_only_extends_timeout_while_the_sequence_makes_progress(self):
        for progressing in (True, False):
            with self.subTest(progressing=progressing), tempfile.TemporaryDirectory() as directory:
                repository = Repository(Path(directory) / "store.json")
                action = repository.create("actions", {"name": "Turn", "type": "joint", "joints": [1.0] * 7})
                simulator = Mock(spec=["execute_action", "state", "stop"])
                clock = SimpleNamespace(now=0.0)
                clock.monotonic = lambda: clock.now

                def sleep(_):
                    clock.now += 1.0

                def state():
                    joint = min(1.0, clock.now / 24) if progressing else 0.0
                    return {
                        "joints": [joint] * 7, "joint_targets": [1.0] * 7,
                        "gripper": 0.0, "gripper_target": 0.0, "envelope_limit_mps": 0.05,
                    }

                clock.sleep = sleep
                simulator.state.side_effect = state
                with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
                    server = KinovaServer(("127.0.0.1", 0), repository, simulator)
                with patch("simulation.kinova_webapp.app.server.time", clock):
                    server.start_sequence({"steps": [{"type": "action", "action_id": action["id"]}]})
                    server._sequence_thread.join(timeout=2)
                self.assertEqual(server.sequence_status()["status"], "completed" if progressing else "failed")
                if progressing:
                    self.assertGreater(clock.now, 8.0)
                    simulator.stop.assert_not_called()
                else:
                    simulator.stop.assert_called_once()

    def test_home_sequence_and_manual_command_lock(self):
        with tempfile.TemporaryDirectory() as directory:
            repository = Repository(Path(directory) / "store.json")
            simulator = Mock(spec=["go_home", "state", "stop"])
            simulator.state.return_value = {
                "joints": [0.0] * 7,
                "joint_targets": [0.0] * 7,
                "gripper": 0.0,
                "gripper_target": 0.0,
            }
            with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
                server = KinovaServer(("127.0.0.1", 0), repository, simulator)
            home_step = {"type": "action", "action_id": HOME_ACTION_ID}
            sequence = repository.create("sequences", {"name": "Home", "steps": [home_step]})
            server.start_sequence(repository.get("sequences", sequence["id"]))
            server._sequence_thread.join(timeout=2)
            self.assertEqual(server.sequence_status()["status"], "completed")
            self.assertEqual(server.sequence_status()["step_label"], "Home")
            simulator.go_home.assert_called_once()

            server.start_sequence({
                "steps": [{"type": "delay", "seconds": 2}, home_step],
            })
            handler = object.__new__(ApiHandler)
            handler.server = server
            handler._error = Mock()
            handler._json = Mock()
            try:
                for method, path in (
                    ("POST", "/api/home"),
                    ("POST", "/api/jog/joint"),
                    ("POST", "/api/targets/cartesian/"),
                    ("PATCH", "/api/object"),
                ):
                    handler.path = path
                    handler._dispatch(method)
                    self.assertEqual(handler._error.call_args.args[0], HTTPStatus.CONFLICT)
                    handler._error.reset_mock()
                handler.path = "/api/stop"
                handler._dispatch("POST")
                simulator.stop.assert_called_once()
                handler._json.assert_called_once()
            finally:
                server.cancel_sequence()
                server._sequence_thread.join(timeout=2)
            self.assertEqual(server.sequence_status()["status"], "cancelled")
            simulator.go_home.assert_called_once()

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

    def test_completed_tp_submission_is_saved(self):
        with tempfile.TemporaryDirectory() as directory:
            server = object.__new__(KinovaServer)
            server.submissions_dir = Path(directory)
            result = server.record_submission(
                {
                    "student": "Group 1 / Saif",
                    "challenge": "vision-guided-pick-place",
                    "sequence_completed": True,
                    "completed_tasks": {"safe-target": True},
                }
            )
            self.assertTrue(result["submitted"])
            files = list(Path(directory).glob("*.json"))
            self.assertEqual(len(files), 1)
            self.assertIn("Group_1_Saif", files[0].name)

    def test_incomplete_tp_submission_is_rejected(self):
        server = object.__new__(KinovaServer)
        with self.assertRaisesRegex(ValueError, "must be completed"):
            server.record_submission(
                {
                    "student": "Student",
                    "challenge": "vision-guided-pick-place",
                    "sequence_completed": False,
                }
            )


if __name__ == "__main__":
    unittest.main()
