import unittest
import tempfile
import time
from http import HTTPStatus
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import Mock, patch

from simulation.kinova_webapp.app.repository import HOME_ACTION_ID, Repository
from simulation.kinova_webapp.app.server import APP_ROOT, ApiHandler, KinovaServer, parse_args


class ServerHelpersTests(unittest.TestCase):
    def test_role_defaults_keep_students_separate_from_instructor_demos(self):
        student = parse_args([])
        self.assertEqual((student.role, student.port), ("student", 8101))
        self.assertEqual(student.data, APP_ROOT / "var" / "instances" / "tp2.json")
        for mode, name in (("s1", "tp1.json"), ("s2", "tp2.json")):
            student = parse_args(["--mode", mode, "--role", "student"])
            instructor = parse_args(["--mode", mode, "--role", "instructor"])
            self.assertEqual(student.data, APP_ROOT / "var" / "instances" / name)
            self.assertEqual(instructor.data, APP_ROOT / "var" / "state.json")
            self.assertEqual(instructor.port, 8090)
        custom = parse_args(["--port", "8103", "--data", "student03.json"])
        self.assertEqual((custom.role, custom.port, custom.data), ("student", 8103, Path("student03.json")))

    def test_state_and_mode_report_the_server_role(self):
        handler = object.__new__(ApiHandler)
        handler._json = Mock()
        sim = Mock()
        sim.state.side_effect = lambda: {"mode": "s2", "backend": "kinematic"}
        for role in ("student", "instructor"):
            with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
                handler.server = KinovaServer(("127.0.0.1", 0), Mock(), sim, role=role)
            for path in ("/api/state", "/api/mode"):
                handler._route("GET", path)
                status, state = handler._json.call_args.args
                self.assertEqual(status, HTTPStatus.OK)
                self.assertEqual((state["mode"], state["role"]), ("s2", role))

    def test_instructor_notes_require_the_lab_pin_on_every_request(self):
        handler = object.__new__(ApiHandler)
        sim = Mock()
        sim.state.return_value = {"perception_enabled": True}
        with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
            server = KinovaServer(("127.0.0.1", 0), Mock(), sim)
        server.lab_pin = "2468"
        handler.server = server
        handler._error = Mock()
        handler._json = Mock()
        for request in ({"stage": "calibration"}, {"task_id": "centroid"}):
            for pin in (None, 2468, "0003", "2468 ", ["2468"], "2468", ""):
                with self.subTest(request=request, pin=pin):
                    handler._json.reset_mock()
                    handler._error.reset_mock()
                    handler._body = Mock(return_value={**request, "pin": pin})
                    handler._route("POST", "/api/code-lab/instructor")
                    if pin == "2468":
                        handler._error.assert_not_called()
                        status, data = handler._json.call_args.args
                        self.assertEqual(status, HTTPStatus.OK)
                        self.assertIn("find_object_centre" if "task_id" in request else "take an image", data["reference"])
                        if "stage" in request:
                            self.assertNotIn("answer", data)
                    else:
                        handler._error.assert_called_once_with(HTTPStatus.FORBIDDEN, "Incorrect instructor PIN.")
                        handler._json.assert_not_called()
        self.assertEqual(server.trial.lab.answers, {})
        self.assertIsNone(server.trial.plan)
        sim.calibration_restore.assert_not_called()

    def test_reference_calibration_checks_the_instructor_pin_on_the_server(self):
        handler = object.__new__(ApiHandler)
        sim = Mock(spec=["calibration_restore"])
        handler.server = SimpleNamespace(simulator=sim, calibration_pin="0003")
        handler._error = Mock()
        handler._json = Mock()
        for value in (None, 3, "3", "0000", "0003 ", ["0003"]):
            with self.subTest(value=value):
                handler._body = Mock(return_value={"pin": value})
                handler._route("POST", "/api/calibration/restore")
                handler._error.assert_called_with(HTTPStatus.FORBIDDEN, "Incorrect instructor PIN.")
                sim.calibration_restore.assert_not_called()
        handler._body = Mock(return_value={"pin": "0003"})
        handler._route("POST", "/api/calibration/restore")
        sim.calibration_restore.assert_called_once_with()
        handler._json.assert_called_once_with(HTTPStatus.OK, sim.calibration_restore.return_value)

    def test_step_mode_requires_one_fresh_click_per_step_and_cancel_releases_wait(self):
        with tempfile.TemporaryDirectory() as directory:
            repository = Repository(Path(directory) / "store.json")
            simulator = Mock(spec=["go_home", "state", "stop"])
            simulator.state.return_value = {"joints":[0.]*7, "joint_targets":[0.]*7,
                                            "gripper":0., "gripper_target":0.}
            with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
                server = KinovaServer(("127.0.0.1", 0), repository, simulator)
            home = {"type":"action", "action_id":HOME_ACTION_ID}
            sequence = {"id":"demo", "steps":[home, {"type":"delay", "seconds":.01}, home]}

            def waiting(index):
                for _ in range(200):
                    state = server.sequence_status()
                    if state["status"] == "waiting" and state["current_step"] == index:
                        self.assertTrue(state["running"])
                        return state["step_token"]
                    time.sleep(.005)
                self.fail(f"Not waiting at step {index}: {state}")

            try:
                server.start_sequence(sequence, step_by_step=True)
                first = waiting(2)
                simulator.go_home.assert_called_once()
                self.assertFalse(server.next_step("other", first))
                self.assertTrue(server.next_step("demo", first))
                second = waiting(3)
                self.assertFalse(server.next_step("demo", first))
                self.assertTrue(server.next_step("demo", second))
                server._sequence_thread.join(timeout=1)
                self.assertEqual(server.sequence_status()["status"], "completed")
                self.assertEqual(simulator.go_home.call_count, 2)
                server.start_sequence(sequence, step_by_step=True)
                waiting(2)
                self.assertFalse(server.next_step("demo", first))
            finally:
                server.cancel_sequence()
                server._sequence_thread.join(timeout=1)
            self.assertEqual(server.sequence_status()["status"], "cancelled")
            self.assertEqual(simulator.go_home.call_count, 3)

    def test_failure_retains_the_exact_step_label_and_reason(self):
        with tempfile.TemporaryDirectory() as directory:
            repository = Repository(Path(directory) / "store.json")
            action = repository.create("actions", {"name":"Close", "type":"gripper", "gripper":.42})
            simulator = Mock(spec=["execute_action", "stop"])
            simulator.execute_action.side_effect = ValueError("Gripper collision")
            with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
                server = KinovaServer(("127.0.0.1", 0), repository, simulator)
            with self.assertLogs("kinova_webapp.server"):
                server.start_sequence({"steps":[{"type":"delay", "seconds":.01},
                                                {"type":"action", "action_id":action["id"]}]})
                server._sequence_thread.join(timeout=1)
            state = server.sequence_status()
            self.assertEqual((state["status"], state["current_step"], state["step_label"], state["error"]),
                             ("failed", 2, "Close", "Gripper collision"))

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
                    ("PUT", "/api/actions/a"),
                    ("POST", "/api/actions/a/copy"),
                    ("DELETE", "/api/actions/a"),
                    ("POST", "/api/sequences"),
                    ("PATCH", "/api/sequences/s"),
                    ("DELETE", "/api/sequences/s"),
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

    def test_copy_action_uses_saved_values_without_moving_the_arm(self):
        with tempfile.TemporaryDirectory() as directory:
            repository = Repository(Path(directory) / "store.json")
            source = repository.create("actions", {"name": "Turn", "type": "joint", "joints": [1.0] * 7})
            handler = object.__new__(ApiHandler)
            with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
                handler.server = KinovaServer(("127.0.0.1", 0), repository, Mock())
            handler.headers = {}
            handler._json = Mock()
            handler._error = Mock()
            handler.path = f"/api/actions/{source['id']}/copy"
            handler._dispatch("POST")
            status, copied = handler._json.call_args.args
            self.assertEqual(status, HTTPStatus.CREATED)
            self.assertEqual(copied["name"], "Turn_copy_1")
            self.assertEqual(copied["joints"], source["joints"])
            self.assertNotEqual(copied["id"], source["id"])
            handler.headers = {"Content-Length": "1"}
            handler._body = Mock(return_value={"name":"Turn", "joints":[.5]*7})
            handler._dispatch("POST")
            edited = handler._json.call_args.args[1]
            self.assertEqual(edited["name"], "Turn_copy_2")
            self.assertEqual(edited["joints"], [.5]*7)
            self.assertEqual(repository.get("actions", source["id"]), source)
            handler.path = "/api/actions/missing/copy"
            handler._dispatch("POST")
            handler._error.assert_called_once_with(HTTPStatus.NOT_FOUND, "resource not found")
            self.assertEqual(handler.server.simulator.mock_calls, [])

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
            server.sequence_status = Mock(return_value={"running": False, "status": "completed", "id": "seq"})
            server.trial = Mock()
            server.trial.verified_record.return_value = {"sequence_id": "seq", "verification": {"verified": True}}
            result = server.record_submission(
                {
                    "student": "Group 1 / Saif",
                    "challenge": "vision-guided-pick-place",
                    "sequence_completed": True,
                    "sequence_id": "seq",
                    "plan_id": "plan",
                    "completed_tasks": {"safe-target": True},
                }
            )
            self.assertTrue(result["submitted"])
            files = list(Path(directory).glob("*.json"))
            self.assertEqual(len(files), 1)
            self.assertIn("Group_1_Saif", files[0].name)
            server.trial.verified_record.assert_called_once()

    def test_unrelated_completed_sequence_cannot_be_submitted(self):
        server = object.__new__(KinovaServer)
        server.sequence_status = Mock(return_value={"running": False, "status": "completed", "id": "other"})
        with self.assertRaisesRegex(ValueError, "prepared sequence"):
            server.record_submission({"student": "Student", "challenge": "vision-guided-pick-place",
                                      "sequence_completed": True, "sequence_id": "seq"})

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
