"""MuJoCo-backed Kinova Gen3 simulation engine."""

from __future__ import annotations

import math
import os
import threading
import time
from pathlib import Path
from typing import Any, Callable, Iterable

os.environ.setdefault("MUJOCO_GL", "egl")

import cv2
import mujoco
import numpy as np

try:  # Support both `python server.py` and package-style test imports.
    from .repository import Repository
except ImportError:
    from repository import Repository


REPO_ROOT = Path(__file__).resolve().parents[2]
MODEL_PATH = REPO_ROOT / "src/mc_mujoco/robots/kinova_default/xml/gen3_7dof_tp_sim.xml"
JOINT_NAMES = tuple(f"joint_{index}" for index in range(1, 8))
GRIPPER_JOINTS = (
    ("robotiq_85_left_knuckle_joint", 1.0),
    ("robotiq_85_right_knuckle_joint", -1.0),
    ("robotiq_85_left_inner_knuckle_joint", 1.0),
    ("robotiq_85_right_inner_knuckle_joint", -1.0),
    ("robotiq_85_left_finger_tip_joint", -1.0),
    ("robotiq_85_right_finger_tip_joint", 1.0),
)
# Measured physical home posture shown by the Kinova console. Joint 4 is stored
# as the nearest signed equivalent of the console's 229.78-degree value.
HOME_DEGREES = np.array([0.818, 14.870, 180.217, -130.220, 1.249, 55.086, 89.215])
HOME = np.radians(HOME_DEGREES)

# The teaching object is 52.1 mm wide along the Robotiq closing direction.
# The model pad geometry is calibrated against that object: 0.35 is the
# object-sized grasp, while 0 and 1 remain fully open and fully closed.
GRASP_TARGET = 0.35
RELEASE_TARGET = 0.20


class MotionRejected(ValueError):
    """Raised when a requested motion is invalid or enters a protection zone."""


class Simulator:
    """Own MuJoCo state on one background loop and expose lock-safe commands."""

    def __init__(
        self,
        repository: Repository | None = None,
        *,
        model_path: str | Path = MODEL_PATH,
        autostart: bool = True,
        render_size: tuple[int, int] = (640, 480),
    ):
        self.repository = repository
        self.model_path = Path(model_path).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.model_path))
        table_geom = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "tp_table_top"
        )
        if table_geom >= 0:
            # The shared model keeps contact geometry in hidden group 3. Show only
            # the table in this teaching view, without exposing robot collision meshes.
            self.model.geom_group[table_geom] = 1
        self.data = mujoco.MjData(self.model)
        self._lock = threading.RLock()
        self._shutdown = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_step_at: float | None = None
        self._renderer: mujoco.Renderer | None = None
        self._frame: bytes | None = None
        self._frame_error: str | None = None
        self._render_disabled = False
        self.render_size = render_size
        self._camera_default_distance = 1.65
        self._camera_distance = self._camera_default_distance
        self._camera_min_distance = 0.65
        self._camera_max_distance = 3.0
        self._joint_ids = np.array([self._id(mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINT_NAMES])
        self._qpos = self.model.jnt_qposadr[self._joint_ids].copy()
        self._dofs = self.model.jnt_dofadr[self._joint_ids].copy()
        self._actuators = np.array(
            [self._id(mujoco.mjtObj.mjOBJ_ACTUATOR, f"{n}_motor") for n in JOINT_NAMES]
        )
        self._tcp_body = self._id(mujoco.mjtObj.mjOBJ_BODY, "end_effector_link")
        self._gripper_actuator = self._id(
            mujoco.mjtObj.mjOBJ_ACTUATOR, "robotiq_85_left_knuckle_joint_motor"
        )
        self._gripper_joint = self._id(
            mujoco.mjtObj.mjOBJ_JOINT, "robotiq_85_left_knuckle_joint"
        )
        self._gripper_qpos = int(self.model.jnt_qposadr[self._gripper_joint])
        self._gripper_joint_ids = np.array(
            [self._id(mujoco.mjtObj.mjOBJ_JOINT, name) for name, _ in GRIPPER_JOINTS]
        )
        self._gripper_qposes = self.model.jnt_qposadr[self._gripper_joint_ids].copy()
        self._gripper_dofs = self.model.jnt_dofadr[self._gripper_joint_ids].copy()
        self._gripper_signs = np.array([sign for _, sign in GRIPPER_JOINTS])
        self._object_body = self._id(mujoco.mjtObj.mjOBJ_BODY, "tp_object")
        self._object_geom = self._id(mujoco.mjtObj.mjOBJ_GEOM, "tp_object_collision")
        self._finger_pad_geoms = {
            self._id(mujoco.mjtObj.mjOBJ_GEOM, "left_finger_pad"),
            self._id(mujoco.mjtObj.mjOBJ_GEOM, "right_finger_pad"),
        }
        self._object_joint = self._id(mujoco.mjtObj.mjOBJ_JOINT, "tp_object_free")
        self._object_qpos = int(self.model.jnt_qposadr[self._object_joint])
        self._object_dof = int(self.model.jnt_dofadr[self._object_joint])
        self._object_default_qpos = self.model.qpos0[
            self._object_qpos : self._object_qpos + 7
        ].copy()
        self._object_grasped = False
        self._grasp_relative_position = np.zeros(3)
        self._grasp_relative_matrix = np.eye(3)
        self._target = HOME.copy()
        self._goal = HOME.copy()
        self._speed_scale = 0.5
        self._joint_speed = np.array([0.70, 0.70, 0.80, 0.80, 1.0, 1.0, 1.2])
        self._gripper_target = 0.0
        self._gripper_reference = 0.0
        self._gripper_speed = 0.25
        self._stopped = False
        self._last_error: str | None = None
        self._kp = np.array([80, 80, 65, 65, 25, 25, 18], dtype=float)
        self._kd = np.array([10, 10, 8, 8, 3, 3, 2], dtype=float)
        self._initialize_home()
        if autostart:
            self.start()

    def _id(self, kind: mujoco.mjtObj, name: str) -> int:
        value = mujoco.mj_name2id(self.model, kind, name)
        if value < 0:
            raise RuntimeError(f"model is missing {name}")
        return value

    def _initialize_home(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self._qpos] = HOME
        self._target = HOME.copy()
        self._goal = HOME.copy()
        self._gripper_target = 0.0
        self._gripper_reference = 0.0
        self._object_grasped = False
        self.data.qpos[self._gripper_qposes] = 0.0
        self.data.qvel[self._gripper_dofs] = 0.0
        self._last_step_at = None
        mujoco.mj_forward(self.model, self.data)
        self._tcp_goal_position, self._tcp_goal_matrix = self._tcp_pose_locked()

    def start(self) -> None:
        with self._lock:
            if self._thread and self._thread.is_alive():
                return
            self._shutdown.clear()
            self._thread = threading.Thread(target=self._loop, name="kinova-simulator", daemon=True)
            self._thread.start()

    def close(self) -> None:
        self._shutdown.set()
        thread = self._thread
        if thread and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        with self._lock:
            if self._renderer is not None:
                self._renderer.close()
                self._renderer = None

    def __enter__(self) -> "Simulator":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _loop(self) -> None:
        render_at = 0.0
        while not self._shutdown.is_set():
            started = time.monotonic()
            with self._lock:
                if not self._stopped:
                    elapsed = (
                        float(self.model.opt.timestep)
                        if self._last_step_at is None
                        else min(max(started - self._last_step_at, 0.0), 0.05)
                    )
                    self._last_step_at = started
                    self._step_kinematic_servo(elapsed)
                if started >= render_at:
                    self._render_locked()
                    render_at = started + 1.0 / 20.0
            delay = float(self.model.opt.timestep) - (time.monotonic() - started)
            self._shutdown.wait(max(0.0, delay))

    def _advance_reference(self, elapsed: float | None = None) -> np.ndarray:
        elapsed = float(self.model.opt.timestep) if elapsed is None else elapsed
        reference_error = self._goal - self._target
        for index, joint_id in enumerate(self._joint_ids):
            if not self.model.jnt_limited[joint_id]:
                reference_error[index] = math.atan2(
                    math.sin(reference_error[index]), math.cos(reference_error[index])
                )
        maximum_step = self._joint_speed * self._speed_scale * elapsed
        step = np.clip(reference_error, -maximum_step, maximum_step)
        self._target += step
        return step / max(elapsed, 1e-6)

    def _step_kinematic_servo(self, elapsed: float) -> None:
        """Advance a smooth, exact teaching servo while MuJoCo steps the scene."""
        velocity = self._advance_reference(elapsed)
        self.data.qpos[self._qpos] = self._target
        self.data.qvel[self._dofs] = velocity
        grip_step = float(np.clip(
            self._gripper_target - self._gripper_reference,
            -self._gripper_speed * elapsed,
            self._gripper_speed * elapsed,
        ))
        self._gripper_reference += grip_step
        gripper_position = self._gripper_signs * self._gripper_reference * 0.8
        gripper_velocity = self._gripper_signs * grip_step * 0.8 / max(elapsed, 1e-6)
        self.data.qpos[self._gripper_qposes] = gripper_position
        self.data.qvel[self._gripper_dofs] = gripper_velocity
        mujoco.mj_forward(self.model, self.data)
        self._update_grasp_locked()
        mujoco.mj_step(self.model, self.data)
        # Do not let simplified arm dynamics move the commanded teaching pose.
        self.data.qpos[self._qpos] = self._target
        self.data.qvel[self._dofs] = 0.0
        self.data.qpos[self._gripper_qposes] = gripper_position
        self.data.qvel[self._gripper_dofs] = 0.0
        mujoco.mj_forward(self.model, self.data)
        if self._object_grasped:
            self._place_grasped_object_locked()
            mujoco.mj_forward(self.model, self.data)

    def _update_grasp_locked(self) -> None:
        """Latch a well-centered object and release it as the fingers open."""
        if self._object_grasped:
            if (
                self._gripper_target < RELEASE_TARGET
                and self._gripper_reference < RELEASE_TARGET
            ):
                self._object_grasped = False
            else:
                self._place_grasped_object_locked()
            return
        if (
            self._gripper_target < GRASP_TARGET
            or self._gripper_reference < GRASP_TARGET
        ):
            return
        tcp_position, tcp_matrix = self._tcp_pose_locked()
        object_position = self.data.xpos[self._object_body].copy()
        object_matrix = self.data.xmat[self._object_body].reshape(3, 3).copy()
        relative_position = tcp_matrix.T @ (object_position - tcp_position)
        # The Robotiq fingers close along local X. The object center must also
        # lie near the finger-pad depth, along positive local Z.
        if not (
            abs(relative_position[0]) <= 0.04
            and abs(relative_position[1]) <= 0.055
            and 0.08 <= relative_position[2] <= 0.17
        ):
            return
        contacted_pads = set()
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            pair = {int(contact.geom1), int(contact.geom2)}
            if self._object_geom in pair:
                contacted_pads.update(pair & self._finger_pad_geoms)
        # MuJoCo contact points depend on the simplified pad mesh and may only
        # appear at the last few millimetres of travel. The centered geometry
        # check above is the authoritative teaching grasp condition; contacts
        # are accepted when available, but are not required to force a nearly
        # closed visual pose around the object.
        tcp_local_pad_positions = []
        for geom_id in self._finger_pad_geoms:
            tcp_local_pad_positions.append(
                tcp_matrix.T @ (self.data.geom_xpos[geom_id] - tcp_position)
            )
        if len(tcp_local_pad_positions) != 2:
            return
        pad_gap = abs(tcp_local_pad_positions[0][1] - tcp_local_pad_positions[1][1])
        object_width = 0.0521
        pad_depth = 0.018
        if pad_gap > object_width + (2.0 * pad_depth) + 0.004:
            return
        self._grasp_relative_position = relative_position
        self._grasp_relative_matrix = tcp_matrix.T @ object_matrix
        self._object_grasped = True
        self._place_grasped_object_locked()

    def _place_grasped_object_locked(self) -> None:
        tcp_position, tcp_matrix = self._tcp_pose_locked()
        object_position = tcp_position + tcp_matrix @ self._grasp_relative_position
        object_matrix = tcp_matrix @ self._grasp_relative_matrix
        self.data.qpos[self._object_qpos : self._object_qpos + 3] = object_position
        self.data.qpos[self._object_qpos + 3 : self._object_qpos + 7] = (
            _matrix_to_quaternion(object_matrix)
        )
        self.data.qvel[self._object_dof : self._object_dof + 6] = 0.0

    def _apply_control(self) -> None:
        """Torque-controller helper retained for model-level tests and experiments."""
        self._advance_reference()
        q = self.data.qpos[self._qpos]
        dq = self.data.qvel[self._dofs]
        error = self._target - q
        for index, joint_id in enumerate(self._joint_ids):
            if not self.model.jnt_limited[joint_id]:
                error[index] = math.atan2(math.sin(error[index]), math.cos(error[index]))
        torque = self._kp * error - self._kd * dq + self.data.qfrc_bias[self._dofs]
        for index, actuator in enumerate(self._actuators):
            gear = float(self.model.actuator_gear[actuator, 0])
            lo, hi = self.model.actuator_forcerange[actuator]
            self.data.ctrl[actuator] = np.clip(torque[index] / gear, lo, hi)
        grip_q = float(self.data.qpos[self._gripper_qpos])
        lo, hi = self.model.actuator_forcerange[self._gripper_actuator]
        self.data.ctrl[self._gripper_actuator] = np.clip(
            2.5 * (self._gripper_target * 0.8 - grip_q), lo, hi
        )

    def _render_locked(self) -> None:
        if self._render_disabled:
            return
        try:
            width, height = self.render_size
            if self._renderer is None:
                self._renderer = mujoco.Renderer(self.model, height=height, width=width)
            camera = mujoco.MjvCamera()
            camera.type = mujoco.mjtCamera.mjCAMERA_FREE
            camera.lookat[:] = (0.30, 0.0, 0.30)
            camera.distance = self._camera_distance
            camera.azimuth, camera.elevation = 135.0, -20.0
            self._renderer.update_scene(self.data, camera=camera)
            self._append_zone_geometries_locked()
            rgb = self._renderer.render()
            ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 82])
            if ok:
                self._frame = encoded.tobytes()
                self._frame_error = None
        except Exception as exc:  # Rendering may be unavailable on a headless host.
            self._frame_error = str(exc)
            self._render_disabled = True
            if self._renderer is not None:
                self._renderer.close()
                self._renderer = None

    def _append_zone_geometries_locked(self) -> None:
        if self.repository is None or self._renderer is None:
            return
        scene = self._renderer.scene
        for zone in self.repository.enabled_zones():
            if scene.ngeom >= scene.maxgeom:
                break
            low = np.asarray(zone["min"], dtype=float)
            high = np.asarray(zone["max"], dtype=float)
            size = (high - low) / 2.0
            position = (high + low) / 2.0
            mujoco.mjv_initGeom(
                scene.geoms[scene.ngeom],
                mujoco.mjtGeom.mjGEOM_BOX,
                size,
                position,
                np.eye(3).reshape(9),
                np.array([0.75, 0.12, 0.12, 0.28], dtype=np.float32),
            )
            scene.ngeom += 1

    def state(self) -> dict[str, Any]:
        with self._lock:
            position, matrix = self._tcp_pose_locked()
            target_position = self._tcp_goal_position.copy()
            target_matrix = self._tcp_goal_matrix.copy()
            q = self.data.qpos[self._qpos].copy()
            roll, pitch, yaw = _matrix_to_euler(matrix)
            target_roll, target_pitch, target_yaw = _matrix_to_euler(target_matrix)
            object_position = self.data.xpos[self._object_body].copy()
            object_matrix = self.data.xmat[self._object_body].reshape(3, 3).copy()
            object_roll, object_pitch, object_yaw = _matrix_to_euler(object_matrix)
            return {
                "time": float(self.data.time),
                "stopped": self._stopped,
                "simulation_state": "Stopped" if self._stopped else "Running",
                "joints": q.tolist(),
                "joint_targets": self._goal.tolist(),
                "controller_targets": self._target.tolist(),
                "joint_velocities": self.data.qvel[self._dofs].tolist(),
                "joint_limits": [
                    [
                        math.degrees(float(self.model.jnt_range[joint_id, 0])),
                        math.degrees(float(self.model.jnt_range[joint_id, 1])),
                    ]
                    if self.model.jnt_limited[joint_id]
                    else None
                    for joint_id in self._joint_ids
                ],
                "tcp": {
                    "position": position.tolist(),
                    "quaternion": _matrix_to_quaternion(matrix).tolist(),
                    "x": float(position[0]),
                    "y": float(position[1]),
                    "z": float(position[2]),
                    "roll": math.degrees(roll),
                    "pitch": math.degrees(pitch),
                    "yaw": math.degrees(yaw),
                },
                "tcp_target": {
                    "position": target_position.tolist(),
                    "quaternion": _matrix_to_quaternion(target_matrix).tolist(),
                    "x": float(target_position[0]),
                    "y": float(target_position[1]),
                    "z": float(target_position[2]),
                    "roll": math.degrees(target_roll),
                    "pitch": math.degrees(target_pitch),
                    "yaw": math.degrees(target_yaw),
                },
                "gripper": self._gripper_reference,
                "gripper_target": self._gripper_target,
                "object_grasped": self._object_grasped,
                "object": {
                    "position": object_position.tolist(),
                    "quaternion": _matrix_to_quaternion(object_matrix).tolist(),
                    "x": float(object_position[0]),
                    "y": float(object_position[1]),
                    "z": float(object_position[2]),
                    "roll": math.degrees(object_roll),
                    "pitch": math.degrees(object_pitch),
                    "yaw": math.degrees(object_yaw),
                },
                "speed_scale": self._speed_scale,
                "camera_distance": self._camera_distance,
                "frame_ready": self._frame is not None,
                "frame_error": self._frame_error,
                "error": self._last_error,
            }

    def frame(self) -> bytes | None:
        with self._lock:
            return self._frame

    def reset(self) -> dict[str, Any]:
        with self._lock:
            self._initialize_home()
            self._stopped = False
            self._last_error = None
        return self.state()

    def go_home(self) -> dict[str, Any]:
        """Command the configured home posture through the normal motion path."""
        return self.set_joint_targets(HOME)

    def stop(self) -> dict[str, Any]:
        with self._lock:
            current = self.data.qpos[self._qpos].copy()
            self._goal = current.copy()
            self._target = current
            self._tcp_goal_position, self._tcp_goal_matrix = self._tcp_pose_locked()
            self._gripper_target = self._gripper_reference
            self._stopped = True
            self._last_step_at = None
            self.data.ctrl[:] = 0
        return self.state()

    def set_speed_scale(self, value: float) -> dict[str, Any]:
        scale = float(value)
        if not 0.1 <= scale <= 1.0:
            raise MotionRejected("speed scale must be between 0.1 and 1.0")
        with self._lock:
            self._speed_scale = scale
        return self.state()

    def zoom_camera(self, delta: float = 0.0, *, reset: bool = False) -> dict[str, Any]:
        amount = float(delta)
        if not math.isfinite(amount):
            raise MotionRejected("camera zoom delta must be finite")
        with self._lock:
            if reset:
                self._camera_distance = self._camera_default_distance
            else:
                self._camera_distance = float(np.clip(
                    self._camera_distance + amount,
                    self._camera_min_distance,
                    self._camera_max_distance,
                ))
            self._render_disabled = False
        return self.state()

    def set_gripper(self, target: float) -> dict[str, Any]:
        value = float(target)
        if not 0.0 <= value <= 1.0:
            raise MotionRejected("gripper target must be between 0 and 1")
        with self._lock:
            self._gripper_target = value
            self._stopped = False
        return self.state()

    def set_object_pose(
        self,
        position: Iterable[float],
        quaternion: Iterable[float],
    ) -> dict[str, Any]:
        target_position = _vector(position, 3, "object position")
        target_quaternion = _vector(quaternion, 4, "object quaternion")
        norm = float(np.linalg.norm(target_quaternion))
        if norm < 1e-9:
            raise MotionRejected("object quaternion cannot be zero")
        target_quaternion /= norm
        if not (-0.10 <= target_position[0] <= 1.05):
            raise MotionRejected("object X must remain on the table")
        if not (-0.50 <= target_position[1] <= 0.50):
            raise MotionRejected("object Y must remain on the table")
        if not (0.03 <= target_position[2] <= 1.0):
            raise MotionRejected("object Z must be between 0.03 and 1.0 m")
        with self._lock:
            if self._object_grasped:
                raise MotionRejected("open the gripper before moving the object manually")
            self.data.qpos[self._object_qpos : self._object_qpos + 3] = target_position
            self.data.qpos[self._object_qpos + 3 : self._object_qpos + 7] = target_quaternion
            self.data.qvel[self._object_dof : self._object_dof + 6] = 0.0
            mujoco.mj_forward(self.model, self.data)
        return self.state()

    def reset_object(self) -> dict[str, Any]:
        with self._lock:
            self._object_grasped = False
            self.data.qpos[
                self._object_qpos : self._object_qpos + 7
            ] = self._object_default_qpos
            self.data.qvel[self._object_dof : self._object_dof + 6] = 0.0
            mujoco.mj_forward(self.model, self.data)
        return self.state()

    def jog_joint(self, joint: int, delta: float) -> dict[str, Any]:
        index = int(joint)
        if not 0 <= index < 7:
            raise MotionRejected("joint must be an index from 0 to 6")
        with self._lock:
            target = self._goal.copy()
            target[index] += float(delta)
        return self.set_joint_targets(target)

    def set_joint_targets(self, joints: Iterable[float]) -> dict[str, Any]:
        target = _vector(joints, 7, "joints")
        with self._lock:
            target = self._clamp_joints(target)
            current = self.data.qpos[self._qpos].copy()
            path = self._joint_path_positions_locked(current, target)
            self._reject_zones(path)
            self._goal = target
            self._tcp_goal_position, self._tcp_goal_matrix = (
                self._tcp_pose_for_joints_locked(target)
            )
            self._stopped = False
            self._last_error = None
        return self.state()

    def jog_cartesian(self, delta: Iterable[float]) -> dict[str, Any]:
        offset = _vector(delta, 3, "delta")
        with self._lock:
            position = self._tcp_goal_position.copy()
            matrix = self._tcp_goal_matrix.copy()
        return self.set_cartesian_target(position + offset, matrix=matrix)

    def jog_cartesian_axis(self, axis: str, delta: float) -> dict[str, Any]:
        if axis in ("x", "y", "z"):
            offset = np.zeros(3)
            offset[("x", "y", "z").index(axis)] = float(delta)
            return self.jog_cartesian(offset)
        if axis not in ("roll", "pitch", "yaw"):
            raise MotionRejected("axis must be x, y, z, roll, pitch or yaw")
        angle = math.radians(float(delta))
        vector = np.zeros(3)
        vector[("roll", "pitch", "yaw").index(axis)] = angle
        rotation_quaternion = np.empty(4)
        mujoco.mju_euler2Quat(rotation_quaternion, vector, "xyz")
        delta_matrix = _quaternion_to_matrix(rotation_quaternion)
        with self._lock:
            position = self._tcp_goal_position.copy()
            matrix = self._tcp_goal_matrix.copy()
        return self.set_cartesian_target(position, matrix=delta_matrix @ matrix)

    def set_cartesian_target(
        self,
        position: Iterable[float],
        quaternion: Iterable[float] | None = None,
        *,
        matrix: np.ndarray | None = None,
    ) -> dict[str, Any]:
        desired_position = _vector(position, 3, "position")
        desired_matrix = matrix
        if quaternion is not None:
            desired_matrix = _quaternion_to_matrix(_vector(quaternion, 4, "quaternion"))
        with self._lock:
            current_position, _ = self._tcp_pose_locked()
            if desired_matrix is None:
                desired_matrix = self._tcp_goal_matrix.copy()
            self._reject_zones([current_position, desired_position])
            target = self._solve_ik_locked(
                desired_position, desired_matrix
            )
            path = self._joint_path_positions_locked(self.data.qpos[self._qpos].copy(), target)
            self._reject_zones(path)
            self._goal = target
            self._tcp_goal_position = desired_position.copy()
            self._tcp_goal_matrix = desired_matrix.copy()
            self._stopped = False
            self._last_error = None
        return self.state()

    def execute_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if action.get("type") == "joint":
            result = self.set_joint_targets(action["joints"])
        elif action.get("type") == "cartesian":
            result = self.set_cartesian_target(action["position"], action.get("quaternion"))
        elif action.get("type") == "gripper":
            return self.set_gripper(action["gripper"])
        else:
            raise MotionRejected("unknown action type")
        if "gripper" in action:
            result = self.set_gripper(action["gripper"])
        return result

    def follow_cartesian_curve(
        self,
        position: Iterable[float],
        quaternion: Iterable[float],
        *,
        duration: float,
        bezier_controls: Iterable[Iterable[float]] | None = None,
        cancel_event: threading.Event | None = None,
        period: float = 0.04,
    ) -> bool:
        """Stream a minimum-jerk Cartesian curve instead of stopping at waypoints."""
        end_position = _vector(position, 3, "position")
        end_quaternion = _normalized_quaternion(quaternion)
        with self._lock:
            start_position, start_matrix = self._tcp_pose_locked()
            start_quaternion = _matrix_to_quaternion(start_matrix)

        controls = None
        if bezier_controls is not None:
            controls = [
                _vector(point, 3, "Bezier control point")
                for point in bezier_controls
            ]
            if len(controls) != 2:
                raise MotionRejected("a Cartesian Bezier curve requires two control points")

        sample_count = max(2, int(math.ceil(float(duration) / period)))
        started = time.monotonic()
        for index in range(1, sample_count + 1):
            if cancel_event is not None and cancel_event.is_set():
                return False
            phase = index / sample_count
            progress = phase**3 * (10.0 + phase * (-15.0 + 6.0 * phase))
            if controls is None:
                sample_position = (
                    start_position + progress * (end_position - start_position)
                )
            else:
                inverse = 1.0 - progress
                sample_position = (
                    inverse**3 * start_position
                    + 3.0 * inverse**2 * progress * controls[0]
                    + 3.0 * inverse * progress**2 * controls[1]
                    + progress**3 * end_position
                )
            sample_quaternion = _slerp_quaternion(
                start_quaternion, end_quaternion, progress
            )
            self.set_cartesian_target(sample_position, sample_quaternion)
            deadline = started + index * float(duration) / sample_count
            wait = max(0.0, deadline - time.monotonic())
            if cancel_event is not None:
                if cancel_event.wait(wait):
                    return False
            elif wait:
                time.sleep(wait)
        return True

    def _tcp_pose_locked(self) -> tuple[np.ndarray, np.ndarray]:
        return self.data.xpos[self._tcp_body].copy(), self.data.xmat[self._tcp_body].reshape(3, 3).copy()

    def _tcp_pose_for_joints_locked(
        self, joints: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        saved = self.data.qpos[self._qpos].copy()
        try:
            self.data.qpos[self._qpos] = joints
            mujoco.mj_forward(self.model, self.data)
            return self._tcp_pose_locked()
        finally:
            self.data.qpos[self._qpos] = saved
            mujoco.mj_forward(self.model, self.data)

    def _clamp_joints(self, target: np.ndarray) -> np.ndarray:
        value = target.copy()
        for i, joint_id in enumerate(self._joint_ids):
            if self.model.jnt_limited[joint_id]:
                lo, hi = self.model.jnt_range[joint_id]
                if value[i] < lo or value[i] > hi:
                    raise MotionRejected(f"{JOINT_NAMES[i]} target is outside [{lo:.3f}, {hi:.3f}]")
        return value

    def _joint_path_positions_locked(self, start: np.ndarray, end: np.ndarray) -> list[np.ndarray]:
        saved = self.data.qpos[self._qpos].copy()
        distance = float(np.max(np.abs(end - start)))
        count = max(2, int(math.ceil(distance / 0.05)) + 1)
        positions = []
        try:
            for fraction in np.linspace(0.0, 1.0, count):
                self.data.qpos[self._qpos] = start + fraction * (end - start)
                mujoco.mj_forward(self.model, self.data)
                positions.append(self.data.xpos[self._tcp_body].copy())
        finally:
            self.data.qpos[self._qpos] = saved
            mujoco.mj_forward(self.model, self.data)
        return positions

    def _solve_ik_locked(self, position: np.ndarray, rotation: np.ndarray) -> np.ndarray:
        saved = self.data.qpos[self._qpos].copy()
        q = saved.copy()
        jac_pos = np.zeros((3, self.model.nv))
        jac_rot = np.zeros((3, self.model.nv))
        try:
            for _ in range(120):
                self.data.qpos[self._qpos] = q
                mujoco.mj_forward(self.model, self.data)
                actual_p, actual_r = self._tcp_pose_locked()
                pos_error = position - actual_p
                rot_error = 0.5 * (
                    np.cross(actual_r[:, 0], rotation[:, 0])
                    + np.cross(actual_r[:, 1], rotation[:, 1])
                    + np.cross(actual_r[:, 2], rotation[:, 2])
                )
                error = np.concatenate((pos_error, rot_error))
                if np.linalg.norm(pos_error) < 1e-3 and np.linalg.norm(rot_error) < 5e-3:
                    return self._clamp_joints(q)
                mujoco.mj_jacBody(self.model, self.data, jac_pos, jac_rot, self._tcp_body)
                jacobian = np.vstack((jac_pos[:, self._dofs], jac_rot[:, self._dofs]))
                damping = 0.04
                step = jacobian.T @ np.linalg.solve(
                    jacobian @ jacobian.T + damping * damping * np.eye(6), error
                )
                q += np.clip(step, -0.12, 0.12)
                for i, joint_id in enumerate(self._joint_ids):
                    if self.model.jnt_limited[joint_id]:
                        q[i] = np.clip(q[i], *self.model.jnt_range[joint_id])
            raise MotionRejected("Cartesian target is unreachable")
        finally:
            self.data.qpos[self._qpos] = saved
            mujoco.mj_forward(self.model, self.data)

    def _reject_zones(self, points: Iterable[Iterable[float]]) -> None:
        if self.repository is None:
            return
        zone = self.repository.first_path_violation(points)
        if zone is not None:
            name = zone.get("name", zone.get("id", "unnamed"))
            self._last_error = f"path intersects protection zone: {name}"
            raise MotionRejected(self._last_error)


def _vector(values: Iterable[float], length: int, name: str) -> np.ndarray:
    try:
        result = np.asarray(list(values), dtype=float)
    except (TypeError, ValueError) as exc:
        raise MotionRejected(f"{name} must contain {length} numbers") from exc
    if result.shape != (length,) or not np.isfinite(result).all():
        raise MotionRejected(f"{name} must contain {length} finite numbers")
    return result


def _quaternion_to_matrix(quaternion: np.ndarray) -> np.ndarray:
    norm = np.linalg.norm(quaternion)
    if norm < 1e-9:
        raise MotionRejected("quaternion cannot be zero")
    w, x, y, z = quaternion / norm
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def _normalized_quaternion(quaternion: Iterable[float]) -> np.ndarray:
    value = _vector(quaternion, 4, "quaternion")
    norm = float(np.linalg.norm(value))
    if norm < 1e-9:
        raise MotionRejected("quaternion cannot be zero")
    return value / norm


def _slerp_quaternion(start: np.ndarray, end: np.ndarray, progress: float) -> np.ndarray:
    """Interpolate unit quaternions along their shortest rotational arc."""
    first = _normalized_quaternion(start)
    second = _normalized_quaternion(end)
    dot = float(np.dot(first, second))
    if dot < 0.0:
        second = -second
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    if dot > 0.9995:
        return _normalized_quaternion(first + progress * (second - first))
    angle = math.acos(dot)
    scale = math.sin(angle)
    return (
        math.sin((1.0 - progress) * angle) / scale * first
        + math.sin(progress * angle) / scale * second
    )


def _matrix_to_quaternion(matrix: np.ndarray) -> np.ndarray:
    quaternion = np.empty(4)
    mujoco.mju_mat2Quat(quaternion, np.asarray(matrix, dtype=float).reshape(9))
    return quaternion


def _matrix_to_euler(matrix: np.ndarray) -> tuple[float, float, float]:
    pitch = math.asin(float(np.clip(-matrix[2, 0], -1.0, 1.0)))
    if abs(math.cos(pitch)) > 1e-7:
        roll = math.atan2(float(matrix[2, 1]), float(matrix[2, 2]))
        yaw = math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))
    else:
        roll = math.atan2(float(-matrix[1, 2]), float(matrix[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw
