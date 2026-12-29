"""mc_rtc-backed webapp adapter.

The adapter is intentionally small: the browser sends targets and the
existing MyFirstFSMController owns the mc_rtc tasks, constraints, and QP.
It does not import MuJoCo and never writes robot state directly.
"""

from __future__ import annotations

import threading
import time
import math
from typing import Any

try:
    from .mc_rtc_bridge import McRtcBridge, McRtcBridgeError
    from .simulator import MotionRejected, Simulator
except ImportError:  # Support `python server.py` from the app directory.
    from mc_rtc_bridge import McRtcBridge, McRtcBridgeError
    from simulator import MotionRejected, Simulator


class McRtcBackend:
    backend_name = "mc_rtc"
    # The MuJoCo gripper reports a small residual opening because of its
    # coupled finger joints and contact model. It is already operationally
    # at the requested command when this residual is below this tolerance.
    GRIPPER_TARGET_TOLERANCE = 0.03

    def __init__(self, repository: Any | None = None, *, target_frame: str = "control/kinova_with_gripper/base_link", mode: str = "s2") -> None:
        try:
            self.bridge = McRtcBridge(target_frame=target_frame)
        except McRtcBridgeError:
            raise
        self._closed = False
        self._mirror_shutdown = threading.Event()
        self._cartesian_active = False
        self._joint_jog_active = False
        # The webapp view is fed by three independent ROS telemetry topics.
        # Keep the last coherent-looking sample so a delayed startup/home
        # packet cannot make the browser mirror jump during a QP motion.
        self._mirror_joints: list[float] | None = None
        self._mirror_tcp: list[float] | None = None
        self.repository = repository
        # This is a read-only browser mirror. mc_mujoco remains the physics
        # process and MyFirstFSMController remains the QP motion authority.
        # The bundled MuJoCo model allocates a 640-pixel offscreen framebuffer.
        # Keep the browser mirror within that limit so headless rendering works
        # on the same model used by mc_mujoco.
        self._view = Simulator(
            repository, autostart=False, render_size=(640, 480), mode=mode, envelopes_supported=False,
            s2_object_xy=None,  # The external controller uses the XML object's original pose.
            require_calibration=False,  # This read-only mirror has no virtual calibration exercise.
        )
        # MuJoCo's OpenGL context must stay on one thread. HTTP requests can
        # arrive on many threads, so keep the browser mirror renderer here.
        self._mirror_thread = threading.Thread(
            target=self._render_mirror, name="kinova-mirror-render", daemon=True
        )
        self._mirror_thread.start()

    def _render_mirror(self) -> None:
        while not self._mirror_shutdown.is_set():
            self._view.refresh_frame()
            self._mirror_shutdown.wait(0.05)

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._mirror_shutdown.set()
            if self._mirror_thread.is_alive():
                self._mirror_thread.join(timeout=1.0)
            self.bridge.close()
            self._view.close()

    def _sync_view(self, state: dict[str, Any] | None = None) -> dict[str, Any]:
        state = self.bridge.state() if state is None else state
        joints = state.get("joints", [])
        controller_status = str(state.get("controller_status", ""))
        active_motion = controller_status.startswith(
            ("MOVE_PREGRASP", "OPEN", "APPROACH", "SETTLE", "CLOSE", "LIFT", "TRANSFER", "DESCEND", "RELEASE", "RETREAT", "MOVING", "REACHED")
        )
        tcp = state.get("tcp", {})
        tcp_position = list(tcp.get("position", []))
        # The QP publishes joints, TCP pose, and gripper state on separate
        # topics. During an FSM transition a stale home packet can arrive
        # between two current packets. Ignore only an implausibly large
        # backward jump in the read-only mirror; never alter the QP command.
        if len(joints) == 7:
            values = [float(value) for value in joints]
            stale_joints = (
                active_motion
                and self._mirror_joints is not None
                and max(abs(a - b) for a, b in zip(values, self._mirror_joints)) > 0.5
            )
            if not stale_joints:
                self._mirror_joints = values
            elif self._mirror_joints is not None:
                joints = list(self._mirror_joints)
                state = dict(state)
                state["joints"] = joints
        if len(tcp_position) == 3:
            values = [float(value) for value in tcp_position]
            stale_tcp = (
                active_motion
                and self._mirror_tcp is not None
                and math.dist(values, self._mirror_tcp) > 0.08
            )
            if not stale_tcp:
                self._mirror_tcp = values
            elif self._mirror_tcp is not None:
                state = dict(state)
                state["tcp"] = dict(tcp)
                state["tcp"]["position"] = list(self._mirror_tcp)
                tcp = state["tcp"]
        if len(joints) == 7 and state.get("connected"):
            carrying = controller_status.startswith(("LIFT", "TRANSFER", "DESCEND"))
            self._view.sync_from_external(
                joints, state.get("gripper"), object_grasped=carrying, render=False
            )
        return state

    def _reject_zones(self, points: list[list[float]]) -> None:
        if self.repository is None:
            return
        zone = self.repository.first_path_violation(points)
        if zone is not None:
            raise MotionRejected(f"motion enters protection zone: {zone.get('name', zone.get('id'))}")

    @staticmethod
    def _zone_tcp(state: dict[str, Any]) -> list[float] | None:
        position = state.get("tcp", {}).get("position", [])
        if state.get("connected") and len(position) == 3 and all(math.isfinite(value) for value in position):
            return position
        return None

    def zone_overlap_warning(self, zone: dict[str, Any]) -> str | None:
        return self._view.zone_overlap_warning(zone, tcp_position=self._zone_tcp(self._sync_view()))

    def zone_activation_guard(self):
        return self._view.zone_activation_guard(external_tcp=self._zone_tcp(self._sync_view()), external=True)

    def state(self) -> dict[str, Any]:
        state = self._sync_view()
        controller_status = state.get("controller_status", "Waiting for mc_rtc")
        # The pick/place FSM only publishes its status after that state is
        # selected. Telemetry is therefore the reliable startup signal.
        if controller_status == "DISCONNECTED" and state.get("connected"):
            controller_status = "READY"
        state.update(
            {
                "backend": self.backend_name,
                "controller_status": controller_status,
                "simulation_state": controller_status,
                "stopped": False,
                "frame_ready": self._view.frame() is not None,
                "frame_error": None if self._view.frame() is not None else "Browser render is not ready.",
                "joint_limits": [None] * 7,
                "joint_velocities": [0.0] * 7,
                "tcp_target": dict(state.get("tcp", {})),
                "gripper_target": state.get("gripper_target", state.get("gripper", 0.0)),
            }
        )
        tcp = state.get("tcp", {})
        position = tcp.get("position", [0.0, 0.0, 0.0])
        quaternion = tcp.get("quaternion", [1.0, 0.0, 0.0, 0.0])
        roll, pitch, yaw = self._quaternion_to_rpy(quaternion)
        tcp.update(
            {
                "x": float(position[0]),
                "y": float(position[1]),
                "z": float(position[2]),
                "roll": roll,
                "pitch": pitch,
                "yaw": yaw,
            }
        )
        state["tcp"] = tcp
        state["tcp_target"] = dict(tcp)
        mirror = self._view.state()
        state["object"] = mirror.get("object", {})
        status = str(state.get("controller_status", ""))
        state["object_grasped"] = state["object"].get("enabled", True) and status.startswith(
            ("LIFT", "TRANSFER", "DESCEND")
        )
        state["camera_distance"] = mirror.get("camera_distance")
        state["workspace_camera"] = mirror.get("workspace_camera", {})
        state["perception_camera"] = mirror.get("perception_camera", {})
        state["frame_ready"] = bool(mirror.get("frame_ready"))
        state["frame_error"] = mirror.get("frame_error")
        return state

    def frame(self, *, base_axes: bool = False, show_camera: bool = False) -> bytes | None:
        self._sync_view()
        return self._view.frame(base_axes=base_axes, show_camera=show_camera)

    def detection_frame(self):
        self._sync_view()
        return self._view.detection_frame()

    def sensor_frame(self, view: str) -> bytes | None:
        self._sync_view()
        return self._view.sensor_frame(view)

    def perception(self) -> dict[str, Any]:
        self._sync_view()
        return self._view.perception()

    def set_mode(self, mode: str) -> dict[str, Any]:
        return self._view.set_mode(mode)

    def set_perception_config(self, values: Any) -> dict[str, Any]:
        return self._view.set_perception_config(values)

    def reset_perception_config(self) -> dict[str, Any]:
        return self._view.reset_perception_config()

    def reset(self) -> dict[str, Any]:
        return self.go_home()

    def stop(self) -> dict[str, Any]:
        self.bridge.cancel()
        # The controller returns to its holding/initial path after a stop.
        # Force the next Cartesian command to perform the mode handshake again.
        self._cartesian_active = False
        self._joint_jog_active = False
        return self.state()

    def go_home(self) -> dict[str, Any]:
        self.bridge.go_home()
        # GoToCartesian exits through ReturnHome -> Initial. A later command
        # must select GoToCartesian again before publishing a target.
        self._cartesian_active = False
        self._joint_jog_active = False
        return self.state()

    def set_speed_scale(self, value: float) -> dict[str, Any]:
        raise MotionRejected("speed control is configured in the mc_rtc controller")

    def zoom_camera(self, delta: float = 0.0, *, reset: bool = False) -> dict[str, Any]:
        self._view.zoom_camera(delta, reset=reset)
        return self.state()

    def move_camera(
        self,
        *,
        azimuth: float = 0.0,
        elevation: float = 0.0,
        pan_x: float = 0.0,
        pan_y: float = 0.0,
    ) -> dict[str, Any]:
        self._view.move_camera(
            azimuth=azimuth,
            elevation=elevation,
            pan_x=pan_x,
            pan_y=pan_y,
        )
        return self.state()

    def set_object_enabled(self, enabled: bool) -> dict[str, Any]:
        self._view.set_object_enabled(enabled)
        return self.state()

    def set_object_pose(self, position: Any, quaternion: Any) -> dict[str, Any]:
        self._view.set_object_pose(position, quaternion)
        return self.state()

    def reset_object(self) -> dict[str, Any]:
        self._view.reset_object()
        return self.state()

    def jog_joint(self, joint: int, delta: float) -> dict[str, Any]:
        try:
            index = int(joint)
            step = float(delta)
        except (TypeError, ValueError) as exc:
            raise MotionRejected("joint jog requires a joint index and a finite delta") from exc
        if index < 0 or index >= 7 or not math.isfinite(step):
            raise MotionRejected("joint jog requires joint 1..7 and a finite delta")
        targets = list(self.state()["joint_targets"])
        targets[index] += step
        return self.set_joint_targets(targets)

    def set_joint_targets(self, joints: Any) -> dict[str, Any]:
        try:
            values = [float(value) for value in joints]
        except (TypeError, ValueError) as exc:
            raise MotionRejected("joint targets must contain seven finite radian values") from exc
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            raise MotionRejected("joint targets must contain seven finite radian values")
        if not self._joint_jog_active:
            self.bridge.select_joint_jog()
            self._joint_jog_active = True
            self._cartesian_active = False
        self.bridge.set_joint_targets(values)
        return self.state()

    def jog_cartesian(self, delta: Any) -> dict[str, Any]:
        raise MotionRejected("use a saved Cartesian action in mc_rtc mode")

    def jog_cartesian_axis(self, axis: str, delta: float) -> dict[str, Any]:
        current = self.state()["tcp"]["position"][:]
        if axis not in ("x", "y", "z"):
            raise MotionRejected("mc_rtc mode supports Cartesian translation only")
        current[("x", "y", "z").index(axis)] += float(delta)
        return self.set_cartesian_target(current, None)

    def _activate_cartesian(self) -> None:
        if self._cartesian_active:
            return
        self.bridge.select_cartesian()
        self._cartesian_active = True
        self._joint_jog_active = False

    def set_gripper(self, target: float) -> dict[str, Any]:
        value = float(target)
        if not 0.0 <= value <= 1.0:
            raise MotionRejected("gripper target must be between 0 and 1")
        self._activate_cartesian()
        self.bridge.set_gripper(value)
        return self.state()

    def set_cartesian_target(self, position: Any, quaternion: Any = None) -> dict[str, Any]:
        del quaternion  # The current GoToCartesian state holds its orientation.
        values = [float(value) for value in position]
        if len(values) != 3:
            raise MotionRejected("Cartesian position requires 3 values")
        current = self.state()["tcp"]["position"]
        self._reject_zones([list(current), values])
        self._activate_cartesian()
        self.bridge.set_cartesian_target(values)
        return self.state()

    def execute_action(self, action: dict[str, Any]) -> dict[str, Any]:
        action_type = action.get("type")
        if action_type == "joint":
            return self.set_joint_targets(action["joints"])
        if action_type == "cartesian":
            result = self.set_cartesian_target(action["position"], action.get("quaternion"))
            if "gripper" in action:
                result = self.set_gripper(action["gripper"])
            return result
        if action_type == "gripper":
            return self.set_gripper(action["gripper"])
        if action_type == "pick_place":
            return self.execute_pick_place(action)
        raise MotionRejected("unknown action type")

    def execute_pick_place(self, action: dict[str, Any]) -> dict[str, Any]:
        required = ("pregrasp_position", "grasp_position")
        if any(key not in action for key in required):
            raise MotionRejected("pick_place requires pregrasp_position and grasp_position")
        pregrasp = [float(value) for value in action["pregrasp_position"]]
        grasp = [float(value) for value in action["grasp_position"]]
        offset = [float(value) for value in action.get("destination_offset", [0.0, 0.15, 0.0])]
        lift = [grasp[0], grasp[1], grasp[2] + 0.10]
        transfer = [lift[i] + offset[i] for i in range(3)]
        place = [grasp[i] + offset[i] for i in range(3)]
        current = list(self.state()["tcp"]["position"])
        self._reject_zones([current, pregrasp, grasp, lift, transfer, place])
        self.bridge.select_pick_place()
        self._cartesian_active = False
        self.bridge.publish_candidate(
            action["pregrasp_position"], action.get("pregrasp_quaternion", [1, 0, 0, 0]),
            action["grasp_position"], action.get("grasp_quaternion", [1, 0, 0, 0]),
            action.get("open", 0.0), action.get("close", 0.65),
            action.get("destination_offset", [0.0, 0.15, 0.0]),
        )
        self.bridge.preview()
        self._wait_for_status("PREVIEW_READY", timeout=3.0)
        self.bridge.start()
        return self.state()

    def wait_for_completion(
        self,
        timeout: float = 90.0,
        cancel_event: threading.Event | None = None,
        completion: str = "reached",
    ) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if cancel_event and cancel_event.is_set():
                self.stop()
                return False
            state = self.bridge.state()
            if completion == "done" and state.get("done"):
                return True
            if completion == "reached" and state.get("reached"):
                return True
            if completion in ("targets", "cartesian_targets"):
                joint_errors = [
                    abs(float(actual) - float(target))
                    for actual, target in zip(state.get("joints", []), state.get("joint_targets", []))
                ]
                gripper_error = abs(
                    float(state.get("gripper", 0.0)) - float(state.get("gripper_target", 0.0))
                )
                joints_reached = max(joint_errors, default=0.0) < 0.025
                gripper_reached = gripper_error <= self.GRIPPER_TARGET_TOLERANCE
                cartesian_reached = bool(state.get("reached"))
                if ((completion == "targets" and joints_reached and gripper_reached)
                        or (completion == "cartesian_targets" and cartesian_reached and gripper_reached)):
                    return True
            if str(state.get("controller_status", "")).startswith(("ERROR", "PREVIEW_REJECTED")):
                return False
            time.sleep(0.05)
        return False

    def _wait_for_status(self, prefix: str, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.bridge.status().startswith(prefix):
                return
            if self.bridge.status().startswith(("ERROR", "PREVIEW_REJECTED")):
                raise MotionRejected(self.bridge.status())
            time.sleep(0.02)
        raise MotionRejected(f"mc_rtc controller did not report {prefix}")

    @staticmethod
    def _quaternion_to_rpy(quaternion: Any) -> tuple[float, float, float]:
        try:
            w, x, y, z = [float(value) for value in quaternion]
        except (TypeError, ValueError):
            return 0.0, 0.0, 0.0
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if norm < 1e-9:
            return 0.0, 0.0, 0.0
        w, x, y, z = w / norm, x / norm, y / norm, z / norm
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        pitch_value = 2.0 * (w * y - z * x)
        pitch = math.asin(max(-1.0, min(1.0, pitch_value)))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return roll, pitch, yaw

    @staticmethod
    def _validate_sequence_actions(actions: list[dict[str, Any]]) -> None:
        """Reject programs that would silently switch FSM modes mid-run.

        The isolated mc_rtc controller has one continuous mode for Cartesian
        and gripper actions and a separate atomic mode for pick-and-place.
        Switching between those modes currently requires ReturnHome. It must
        be an explicit program boundary, never an unexpected step in a saved
        sequence.
        """
        action_types = [str(action.get("type", "")) for action in actions]
        unknown = sorted(set(action_types) - {"joint", "cartesian", "gripper", "pick_place"})
        if unknown:
            raise MotionRejected(f"unknown action type in sequence: {', '.join(unknown)}")
        if "pick_place" in action_types and any(kind != "pick_place" for kind in action_types):
            raise MotionRejected(
                "pick-and-place must be the only motion action in an mc_rtc sequence; "
                "edit it as one atomic action to avoid a hidden return-home"
            )
        families = {
            "joint" if kind == "joint" else "cartesian"
            for kind in action_types
            if kind in {"joint", "cartesian", "gripper"}
        }
        if len(families) > 1:
            raise MotionRejected(
                "mc_rtc sequences cannot mix joint and Cartesian actions; "
                "the mode change would require an explicit home boundary"
            )

    def execute_sequence(self, sequence: dict[str, Any], repository: Any, cancel_event: threading.Event,
                         *, before_step=None) -> None:
        steps = sequence.get("steps") or [
            {"type": "action", "action_id": action_id}
            for action_id in sequence.get("action_ids", [])
        ]
        resolved_steps: list[tuple[dict[str, Any], dict[str, Any] | None]] = []
        motion_actions: list[dict[str, Any]] = []
        for step in steps:
            if step.get("type") == "delay":
                resolved_steps.append((step, None))
                continue
            action = repository.get("actions", step["action_id"])
            resolved_steps.append((step, action))
            motion_actions.append(action)
        self._validate_sequence_actions(motion_actions)

        for index, (step, action) in enumerate(resolved_steps, start=1):
            label = f"Wait {float(step['seconds']):g} s" if action is None else action["name"]
            if (before_step and not before_step(index, label)) or cancel_event.is_set():
                self.stop()
                return
            if step.get("type") == "delay":
                if cancel_event.wait(float(step["seconds"])):
                    self.stop()
                    return
                continue
            assert action is not None
            self.execute_action(action)
            action_type = action.get("type")
            if action_type in ("joint", "gripper", "cartesian", "pick_place"):
                if action_type == "pick_place":
                    completion = "done"
                elif action_type == "cartesian":
                    completion = "cartesian_targets" if "gripper" in action else "reached"
                else:
                    completion = "targets"
                # The saved duration is a teaching preference. The actual
                # completion time is determined by the mc_rtc QP and the
                # distance to the target, so never abort a normal action
                # merely because its editor duration was set to 2--5 s.
                completion_timeout = max(
                    float(action.get("duration", 90.0)) + 6.0,
                    30.0,
                )
                if not self.wait_for_completion(
                    completion_timeout, cancel_event, completion
                ):
                    action_name = action.get("name", step["action_id"])
                    raise MotionRejected(
                        f"action '{action_name}' did not report completion"
                    )
