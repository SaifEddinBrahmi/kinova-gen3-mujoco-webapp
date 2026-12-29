"""MuJoCo-backed Kinova Gen3 simulation engine."""

from __future__ import annotations

import math
import os
import sys
import threading
import time
from contextlib import contextmanager
from itertools import product
from pathlib import Path
from typing import Any, Callable, Iterable

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import cv2
import mujoco
import numpy as np
import yaml

try:  # Support both `python server.py` and package-style test imports.
    from .gripper_zones import GripperSweep, ZoneSurfaces, ZoneVolume
    from .trajectory import TeachingPath
    from .repository import Repository, point_in_zone, zone_envelope, zone_overlaps_bounds
except ImportError:
    from gripper_zones import GripperSweep, ZoneSurfaces, ZoneVolume
    from trajectory import TeachingPath
    from repository import Repository, point_in_zone, zone_envelope, zone_overlaps_bounds


APP_ROOT = Path(__file__).resolve().parent.parent
MODEL_ASSETS = APP_ROOT / "assets" / "kinova_gen3"
MODEL_PATH = MODEL_ASSETS / "xml" / "gen3_7dof_tp_sim.xml"


def _default_calibration_path() -> Path | None:
    if configured := os.environ.get("KINOVA_SIM_CALIBRATION"):
        return Path(configured).expanduser().resolve()
    # Keep the existing override in the full workspace; a standalone copy
    # uses the virtual camera pose from the bundled XML.
    if APP_ROOT.parent.name == "simulation":
        return APP_ROOT.parent.parent / "calibration/charuco/results/kinova_realsense_eye_on_base.calib"
    return None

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
# The visible Robotiq fingertips have a 52.2 mm gap at 42% closure.
GRASP_TARGET = 0.42
EXTERNAL_GRASP_DISTANCE = 0.16
TP2_OBJECT_XY = (.700, .100)
TP2_LIFT = .120

DEFAULT_PERCEPTION_CONFIG = {
    "h_min": 65,
    "h_max": 100,
    "s_min": 60,
    "v_min": 35,
    "min_area": 250,
}
# Keep the virtual lesson close to the physical tracker threshold. One shared
# edge view is more oblique in the simulated D435 image, so the planar
# iterative-PnP fallback accepts four non-collinear corners for that view. Normal views still
# provide 15--19 corners.
VIRTUAL_CHARUCO_MIN_CORNERS = 4
VIRTUAL_CHARUCO_DETECTION_SCALE = 2
CALIBRATION_JOINT_TOLERANCE = math.radians(2.5)
CALIBRATION_SENSOR_TOLERANCE = math.radians(1.0)
SENSOR_VIEWS = ("rgb", "depth", "mask", "detection")
SIMULATION_MODES = {
    "s1": {
        "title": "S1 · Robot Motion and Programming",
        "description": "Joint, Cartesian, gripper, sequence, object, and safety-zone exercises.",
        "perception_enabled": False,
    },
    "s2": {
        "title": "S2 · Vision-Guided Manipulation",
        "description": "S1 exercises plus the calibrated virtual D435 and perception tasks.",
        "perception_enabled": True,
    },
}

CALIBRATION_MINIMUM = 15
CALIBRATION_TARGET = 20

# Mirror the physical controller's 20 primary views and five fallback views.
# Each candidate uses a TCP translation and RPY offset from Home.
PHYSICAL_CALIBRATION_ROUTE = (
    ("01_roll+10", 0, (0.005, 0.000, 0.000), (10.0, 0.0, 0.0)),
    ("02_pitch+5_safe", 1, (0.000, 0.003, 0.000), (0.0, 5.0, 0.0)),
    ("03_pitch-5_safe", 2, (0.000, -0.003, 0.000), (0.0, -5.0, 0.0)),
    ("04_yaw+5_safe", 3, (0.000, 0.000, 0.003), (0.0, 0.0, 5.0)),
    ("05_pitch+10", 4, (0.000, 0.005, 0.000), (0.0, 10.0, 0.0)),
    ("06_pitch-10", 5, (0.000, -0.005, 0.000), (0.0, -10.0, 0.0)),
    ("07_pitch+15_safe", 6, (0.000, 0.005, 0.000), (0.0, 15.0, 0.0)),
    ("08_pitch-15_safe", 7, (0.000, -0.005, 0.000), (0.0, -15.0, 0.0)),
    ("09_yaw+10", 8, (0.000, 0.000, 0.005), (0.0, 0.0, 10.0)),
    ("10_yaw-10", 9, (0.000, 0.000, -0.005), (0.0, 0.0, -10.0)),
    ("11_yaw+15_safe", 10, (0.000, 0.000, 0.005), (0.0, 0.0, 15.0)),
    ("12_yaw-15_safe", 11, (0.000, 0.000, -0.005), (0.0, 0.0, -15.0)),
    ("13_roll+pitch+", 12, (0.005, 0.005, 0.000), (10.0, 10.0, 0.0)),
    ("14_roll-pitch+", 13, (-0.005, 0.005, 0.000), (-10.0, 10.0, 0.0)),
    ("15_roll+pitch-", 14, (0.005, -0.005, 0.000), (10.0, -10.0, 0.0)),
    ("16_roll-pitch-", 15, (-0.005, -0.005, 0.000), (-10.0, -10.0, 0.0)),
    ("17_pitch+yaw+", 16, (0.000, 0.005, 0.005), (0.0, 10.0, 10.0)),
    ("18_pitch-yaw-", 17, (0.000, -0.005, -0.005), (0.0, -10.0, -10.0)),
    ("19_roll+yaw-", 18, (0.005, 0.000, -0.005), (10.0, 0.0, -10.0)),
    ("20_roll-yaw+", 19, (-0.005, 0.000, 0.005), (-10.0, 0.0, 10.0)),
    ("21_pitch+yaw-", 20, (0.000, 0.005, -0.005), (0.0, 10.0, -10.0)),
    ("22_pitch-yaw+", 21, (0.000, -0.005, 0.005), (0.0, -10.0, 10.0)),
    ("23_roll+yaw+", 22, (0.005, 0.000, 0.005), (10.0, 0.0, 10.0)),
    ("24_roll-yaw-", 23, (-0.005, 0.000, -0.005), (-10.0, 0.0, -10.0)),
    ("25_roll+pitch+yaw+", 24, (0.003, 0.003, 0.003), (7.0, 7.0, 7.0)),
)


def _teaching_calibration_route():
    # One-based lesson numbers. These extra views have no physical controller
    # index. Only the image detector decides whether a view is usable.
    route = list(PHYSICAL_CALIBRATION_ROUTE)
    route.insert(5 - 1, ("05_pitch-50", None, (0., 0., 0.), (0., -50., 0.)))
    route.insert(9 - 1, ("09_raise", None, (-.120, 0., .180), (0., 0., 0.)))
    route.insert(16 - 1, ("16_yaw-77", None, (0., 0., -.060), (0., 0., -77.)))
    return tuple(route)


TEACHING_CALIBRATION_ROUTE = _teaching_calibration_route()


def _load_eye_to_hand_pose(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Load base-to-camera_link translation and MuJoCo wxyz quaternion."""
    with path.open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    transform = document["transform"]
    translation = transform["translation"]
    rotation = transform["rotation"]
    position = np.array(
        [translation["x"], translation["y"], translation["z"]], dtype=float
    )
    quaternion = np.array(
        [rotation["w"], rotation["x"], rotation["y"], rotation["z"]],
        dtype=float,
    )
    norm = float(np.linalg.norm(quaternion))
    if norm < 1e-9 or not np.all(np.isfinite(position)):
        raise ValueError("eye-to-hand calibration contains an invalid transform")
    return position, quaternion / norm


def _teaching_grasp(mask, depth, detection, half_size, surfaces=()):
    """Fit the upright teaching box from the D435, without its simulated pose."""
    v, u = np.nonzero(mask)
    z = depth[v, u]
    k = detection["intrinsics"]
    transform = np.asarray(detection["camera_to_base"])
    camera = np.column_stack(((u-k["cx"])*z/k["fx"], (v-k["cy"])*z/k["fy"], z))
    cloud = camera @ transform[:3, :3].T + transform[:3, 3]
    # In the lesson the narrow face is along base Y. Fit the top plane at
    # table height or above a flat support, using the RGB-D points for XYZ.
    # Both D435 setups look towards -X. The near face fixes X much more
    # accurately than the RGB centroid, which can lie on different faces.
    hy, hx, hz = half_size
    for level in sorted({0., *(s.top for s in surfaces if s.top > 0)}, reverse=True):
        box = cloud[(cloud[:, 2] > level + .01) & (cloud[:, 2] < level + 2*hz + .003)]
        top = box[np.abs(box[:, 2] - level - 2*hz) < .003]
        if len(top) < 30 or np.any(np.abs(np.ptp(top[:, :2], axis=0) - [2*hx, 2*hy]) > .005):
            continue
        if not level or any(s.top == level and s.flat_top_at(np.mean(top[:, :2], axis=0)) for s in surfaces):
            break
    else:
        return None
    x = np.percentile(box[:, 0], 95) - hx
    y = (top[:, 1].min() + top[:, 1].max()) / 2
    z = np.median(top[:, 2]) - hz
    # Use the same whole millimetres as the manual Pose editor. A horizontal
    # approach too close to the base would exceed the wrist joint limit.
    x, y, z = np.round([x, y, z], 3)
    overhead = x < .60
    # Leave about 120 mm between the wrist origin and the near face:
    # the remaining ~39 mm of finger length can grip without hitting the knuckles.
    position = [x, y, z + .192] if overhead else [x - .165, y, z]
    # A 100 mm horizontal run-in needs the wrist to stay at X >= 435 mm.
    # Closer random poses keep their vertical approach and retreat.
    pregrasp_offset = [-.100, 0., 0.] if x >= .700 else [0., 0., TP2_LIFT]
    return {
        "box_center_m": [float(x), float(y), float(z)],
        "position": np.round(position, 3).tolist(),
        "pregrasp_offset": pregrasp_offset,
        "lift_height": TP2_LIFT,
        "rpy_deg": [180 if overhead else 90, 0, 90],
        "quaternion": [0., math.sqrt(.5), math.sqrt(.5), 0.] if overhead else [.5]*4,
        "closure": GRASP_TARGET,
    }


class MotionRejected(ValueError):
    """Raised when a requested motion is invalid or enters a protection zone."""


class Simulator:
    """Own MuJoCo state on one background loop and expose lock-safe commands."""

    def __init__(
        self,
        repository: Repository | None = None,
        *,
        model_path: str | Path = MODEL_PATH,
        calibration_path: str | Path | None = None,
        autostart: bool = True,
        render_size: tuple[int, int] = (640, 480),
        mode: str = "s2",
        envelopes_supported: bool = True,
        s2_object_xy: tuple[float, float] | None = TP2_OBJECT_XY,
        require_calibration: bool = True,
    ):
        self.repository = repository
        self._s2_object_xy = s2_object_xy
        self._envelopes_supported = envelopes_supported
        self.model_path = Path(model_path).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.model_path))
        self._mode = self._validate_mode(mode)
        self._perception_enabled = SIMULATION_MODES[self._mode]["perception_enabled"]
        self._camera_visuals = mujoco.MjvOption()
        self._camera_visuals.geomgroup[5] = 1
        self._charuco_geom_ids = self._find_charuco_geoms()
        self._charuco_board_body = self._id(
            mujoco.mjtObj.mjOBJ_BODY, "charuco_board"
        )
        self._charuco_geom_alpha = {
            geom_id: float(self.model.geom_rgba[geom_id, 3])
            for geom_id in self._charuco_geom_ids
        }
        # The board belongs to the calibration lesson only. Keep it out of the
        # normal S2 workcell until the student opens that section.
        self._set_charuco_visibility(False)
        self._calibration_path = Path(calibration_path).resolve() if calibration_path is not None else _default_calibration_path()
        self._calibration_loaded = False
        self._camera_link_position = np.zeros(3)
        self._camera_link_quaternion = np.array([1.0, 0.0, 0.0, 0.0])
        camera_body = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "d435_camera_link"
        )
        if camera_body >= 0:
            self._camera_link_position = self.model.body_pos[camera_body].copy()
            self._camera_link_quaternion = self.model.body_quat[camera_body].copy()
            if self._calibration_path is not None and self._calibration_path.is_file():
                try:
                    position, quaternion = _load_eye_to_hand_pose(
                        self._calibration_path
                    )
                    self.model.body_pos[camera_body] = position
                    self.model.body_quat[camera_body] = quaternion
                    self._camera_link_position = position
                    self._camera_link_quaternion = quaternion
                    self._calibration_loaded = True
                except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
                    # Keep the XML fallback pose so the teaching simulator is
                    # still usable when a calibration file is incomplete.
                    pass
        table_geom = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "tp_table_top"
        )
        self._table_volume = None
        if table_geom >= 0:
            # The physical worktop is a world-aligned box, independent of
            # any optional red zones students draw in the workspace.
            center, half = self.model.geom_pos[table_geom], self.model.geom_size[table_geom]
            self._table_volume = ZoneVolume({"name": "Worktable", "min": center - half, "max": center + half})
            # The shared model keeps contact geometry in hidden group 3. Show only
            # the table in this teaching view, without exposing robot collision meshes.
            self.model.geom_group[table_geom] = 1
        self.data = mujoco.MjData(self.model)
        self._probe = mujoco.MjData(self.model)
        self._lock = threading.RLock()
        self._shutdown = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_step_at: float | None = None
        self._renderer: mujoco.Renderer | None = None
        # Cache by view, not by the last browser's active tab.
        self._workspace_frames: dict[tuple[bool, str, bool], bytes] = {}
        self._workspace_requests: dict[tuple[bool, str, bool], float] = {}
        self._lab_preview = None
        self._frame_error: str | None = None
        self._render_disabled = False
        self.render_size = render_size
        self._sensor_renderer: mujoco.Renderer | None = None
        self._sensor_frames: dict[str, bytes | None] = {
            view: None for view in SENSOR_VIEWS
        }
        self._calibration_overlay_frame: bytes | None = None
        self._calibration_markers_bgr: np.ndarray | None = None
        self._calibration_detection: dict[str, Any] = {
            "markers": 0,
            "corners": 0,
            "ready": False,
        }
        # Keep the latest raw RGB image. Calibration must run the ChArUco
        # detector on the image, not on a fabricated board pose.
        self._sensor_rgb: np.ndarray | None = None
        self._sensor_depth = None
        self._vision_preview = None
        self._vision_framing = None
        self._scene_revision = 0
        self._grasp_revision = 0
        self._sensor_revision = -1
        self._sensor_qpos: np.ndarray | None = None
        self._sensor_error: str | None = None
        self._sensor_last_render_at = 0.0
        self._sensor_period = 0.10
        self._sensor_size = (640, 480)
        self._sensor_camera_id = self._id(
            mujoco.mjtObj.mjOBJ_CAMERA, "d435_color"
        )
        self._sensor_fovy = float(self.model.cam_fovy[self._sensor_camera_id])
        self._perception_config = dict(DEFAULT_PERCEPTION_CONFIG)
        self._perception: dict[str, Any] = {
            "ready": False,
            "detected": False,
            "error": "sensor frame is not ready",
            "config": dict(self._perception_config),
        }
        self._calibration_reference_matrix = np.eye(4)
        self._calibration_reference_ready = False
        self._calibration_active_matrix: np.ndarray | None = None
        # A reference exists for grading even when no transform is in use.
        self._calibration_source = "none" if require_calibration else "reference"
        self._calibration_route_index: int | None = None
        self._calibration_route_cache: list[dict[str, Any]] | None = None
        self._calibration_skipped: set[int] = set()
        self._calibration_samples: list[dict[str, Any]] = []
        self._calibration_status = "ready"
        self._calibration_home = None
        self._calibration_estimate: np.ndarray | None = None
        self._calibration_validation: dict[str, Any] | None = None
        self._calibration_images: list[bytes] = []
        self._calibration_points: list[tuple[np.ndarray, np.ndarray]] = []
        self._calibration_board_name = "ChArUco 7 x 5 · DICT_5X5_1000"
        self._calibration_board_corners = 24
        self._charuco_board = cv2.aruco.CharucoBoard(
            (7, 5),
            0.035,
            0.026,
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000),
        )
        self._charuco_detector = cv2.aruco.CharucoDetector(self._charuco_board)
        # OpenCV's board frame starts at the upper-left corner, with +Y down.
        # Build the same fixed board-to-tool transform from the MuJoCo model so
        # rendering and calibration computation cannot drift apart.
        self._calibration_ee_to_board = self._board_transform_from_model()
        self._camera_default_lookat = np.array([0.48, 0.0, 0.46], dtype=float)
        self._camera_default_azimuth = 135.0
        self._camera_default_elevation = -22.0
        self._camera_default_distance = 2.10
        self._camera_lookat = self._camera_default_lookat.copy()
        self._camera_azimuth = self._camera_default_azimuth
        self._camera_elevation = self._camera_default_elevation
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
        self._base_body = self._id(mujoco.mjtObj.mjOBJ_BODY, "base_link")
        # Bound the radius of rotation about any arm joint by the sum of
        # the rigid link lengths along the chain (the Gen3 hinge origins
        # are at their body origins).
        self._arm_reach = 0.0
        link = self._tcp_body
        while link and link != self._base_body:
            self._arm_reach += np.linalg.norm(self.model.body_pos[link])
            link = int(self.model.body_parentid[link])
        # Restrict the overlap warning to visible geometry on the robot subtree.
        robot_bodies = {self._base_body}
        for body in range(self._base_body + 1, self.model.nbody):
            if self.model.body_parentid[body] in robot_bodies:
                robot_bodies.add(body)
        self._robot_visual_geoms = [
            geom for geom in range(self.model.ngeom)
            if self.model.geom_bodyid[geom] in robot_bodies and self.model.geom_group[geom] < 3
        ]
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
        self._object_geoms = np.flatnonzero(self.model.geom_bodyid == self._object_body)
        self._object_sites = np.flatnonzero(self.model.site_bodyid == self._object_body)
        self._object_geom_alpha = self.model.geom_rgba[self._object_geoms, 3].copy()
        self._object_site_alpha = self.model.site_rgba[self._object_sites, 3].copy()
        self._object_contype = self.model.geom_contype[self._object_geoms].copy()
        self._object_conaffinity = self.model.geom_conaffinity[self._object_geoms].copy()
        self._object_enabled = True
        # The simplified contact pads are inset. Check the actual visible
        # meshes, including the palm and knuckles, against the teaching box.
        self._gripper_meshes = {
            i: self.model.body(body).name.removeprefix("robotiq_85_").removesuffix("_link")
            for i, body in enumerate(self.model.geom_bodyid)
            if self.model.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH
            and self.model.body(body).name.startswith("robotiq_85_")
        }
        self._zone_probe = GripperSweep(self.model, self._joint_ids, self._gripper_joint_ids,
                                        self._gripper_signs, self._gripper_meshes, self._arm_reach)
        self._zone_surfaces = ZoneSurfaces(self.model)
        for scratch in (self._probe, self._zone_probe.data):
            scratch.mocap_pos[self._zone_surfaces.slots] = [0., 0., -100.]
        self._zone_revision = None
        self._object_joint = self._id(mujoco.mjtObj.mjOBJ_JOINT, "tp_object_free")
        self._object_qpos = int(self.model.jnt_qposadr[self._object_joint])
        self._object_dof = int(self.model.jnt_dofadr[self._object_joint])
        self._object_default_qpos = self._default_object_pose(self._mode)
        self._object_grasped = False
        self._grasp_relative_position = np.zeros(3)
        self._grasp_relative_matrix = np.eye(3)
        self._target = HOME.copy()
        self._goal = HOME.copy()
        self._speed_scale = 0.5
        self._joint_speed = np.array([0.70, 0.70, 0.80, 0.80, 1.0, 1.0, 1.2])
        self._full_speed_joint_corners = np.asarray(list(product((-1, 1), repeat=len(self._joint_speed)))) * self._joint_speed
        self._gripper_target = 0.0
        self._gripper_reference = 0.0
        self._gripper_speed = 0.25
        self._stopped = False
        self._last_error: str | None = None
        self._kp = np.array([80, 80, 65, 65, 25, 25, 18], dtype=float)
        self._kd = np.array([10, 10, 8, 8, 3, 3, 2], dtype=float)
        self._set_object_enabled_locked(False)
        self._initialize_home()
        if autostart:
            self.start()

    @staticmethod
    def _validate_mode(mode: str) -> str:
        value = str(mode or "s2").strip().lower()
        if value not in SIMULATION_MODES:
            raise ValueError(f"simulation mode must be one of: {', '.join(SIMULATION_MODES)}")
        return value

    def _find_charuco_geoms(self) -> tuple[int, ...]:
        ids = []
        for index in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, index) or ""
            if name.startswith("charuco_board"):
                ids.append(index)
        return tuple(ids)

    def _set_charuco_visibility(self, visible: bool) -> None:
        if getattr(self, "_calibration_board_attached", False) != visible:
            self._sensor_last_render_at = 0.0
            self._sensor_qpos = None
            self._sensor_rgb = None
            self._calibration_markers_bgr = None
            self._scene_changed()
        self._calibration_board_attached = visible
        for geom_id in self._charuco_geom_ids:
            self.model.geom_rgba[geom_id, 3] = (
                self._charuco_geom_alpha[geom_id] if visible else 0.0
            )

    def _default_object_pose(self, mode):
        pose = self.model.qpos0[self._object_qpos:self._object_qpos + 7].copy()
        if mode == "s2" and self._s2_object_xy is not None:
            pose[:2] = self._s2_object_xy
        return pose

    def set_mode(self, mode: str) -> dict[str, Any]:
        value = self._validate_mode(mode)
        with self._lock:
            if value == self._mode:
                return self.state()
            # Switch an unused default, but never teleport an active or
            # manually positioned box when changing classroom mode.
            default = self._default_object_pose(value)
            if not self._object_enabled and np.allclose(self._inactive_object_pose, self._object_default_qpos):
                self._inactive_object_pose = default.copy()
                self.data.qpos[self._object_qpos:self._object_qpos + 7] = default
                mujoco.mj_forward(self.model, self.data)
            self._object_default_qpos = default
            self._scene_changed()
            self._mode = value
            self._perception_enabled = SIMULATION_MODES[value]["perception_enabled"]
            self._workspace_requests.clear()
            self._workspace_frames.clear()
            self._set_charuco_visibility(False)
            self._sensor_last_render_at = 0.0
            self._sensor_frames = {view: None for view in SENSOR_VIEWS}
            if not self._perception_enabled:
                self._perception = {
                    "ready": False,
                    "detected": False,
                    "error": "Vision is disabled in S1 mode",
                    "config": dict(self._perception_config),
                }
            else:
                self._perception = {
                    "ready": False,
                    "detected": False,
                    "error": "sensor frame is not ready",
                    "config": dict(self._perception_config),
                }
            return self.state()

    def _id(self, kind: mujoco.mjtObj, name: str) -> int:
        value = mujoco.mj_name2id(self.model, kind, name)
        if value < 0:
            raise RuntimeError(f"model is missing {name}")
        return value

    def _board_transform_from_model(self) -> np.ndarray:
        """Return the OpenCV board frame expressed in the tool frame."""
        body_rotation_flat = np.empty(9, dtype=float)
        mujoco.mju_quat2Mat(body_rotation_flat, self.model.body_quat[self._charuco_board_body])
        body_rotation = body_rotation_flat.reshape(3, 3)
        # The rendered 280 x 200 mm surface uses this upper-left corner as the
        # ChArUco origin. Its local z is the visible board normal.
        # The printed pattern is 245 x 175 mm and is centred on an A4 page.
        # OpenCV's board origin is the upper-left pattern corner, not the page
        # corner, so the offset is half the pattern size from the page centre.
        board_origin = np.array([-0.1225, 0.0875, 0.0032], dtype=float)
        board_frame_rotation = body_rotation @ np.diag([1.0, -1.0, -1.0])
        transform = np.eye(4)
        transform[:3, :3] = board_frame_rotation
        transform[:3, 3] = self.model.body_pos[self._charuco_board_body] + body_rotation @ board_origin
        return transform

    def _initialize_home(self, object_pose=None) -> None:
        initial = self._object_default_qpos if object_pose is None else object_pose
        if self._object_enabled:
            initial = self._supported_pose_locked(initial)
            if object_pose is not None:
                part = self._gripper_collision(HOME, 0., object_pose=initial)
                if part:
                    raise MotionRejected(self._collision_message(part))
        mujoco.mj_resetData(self.model, self.data)
        self._zone_surfaces.bound = None
        self.data.qpos[self._object_qpos:self._object_qpos + 7] = initial
        self._sync_surfaces_locked()
        if not self._object_enabled:
            self._inactive_object_pose = self._object_default_qpos.copy()
        self.data.qpos[self._qpos] = HOME
        self._target = HOME.copy()
        self._tcp_speed_mps = 0.0
        self._envelope_limit_mps = None
        self._goal = HOME.copy()
        self._path: TeachingPath | None = None
        self._joint_velocity = np.zeros(7)
        self._motion_label = ""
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
            if self._sensor_renderer is not None:
                self._sensor_renderer.close()
                self._sensor_renderer = None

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
                self._update_calibration_motion_status_locked()
            delay = float(self.model.opt.timestep) - (time.monotonic() - started)
            self._shutdown.wait(max(0.0, delay))

    def _zone_volumes_locked(self):
        revision = self.repository.zone_revision if self.repository else 0
        if self._zone_revision != revision:
            if self._zone_revision is not None and self._object_enabled and self._envelopes_supported:
                # Removing or lowering a support can move the object even
                # with the arm idle. Discard the old frozen grasp suggestion.
                self._grasp_revision += 1
                self._sensor_revision = -1
            zones = self.repository.enabled_zones() if self.repository else []
            self._zone_volumes = ZoneVolume.active(zones, self._envelopes_supported)
            self._solids = [v for v in self._zone_volumes if v.limit is None] if self._envelopes_supported else []
            if self._table_volume is not None:
                self._zone_volumes.insert(0, self._table_volume)
            self._zone_revision = revision
        return self._zone_volumes

    def _sync_surfaces_locked(self):
        self._zone_volumes_locked()
        self._zone_surfaces.sync(self.data, self._solids if self._object_enabled else (),
                                 self.data.qpos[self._object_qpos:self._object_qpos+3])

    def _supported_pose_locked(self, pose):
        """Seat the default or random pose on a platform rather than inside it."""
        self._zone_volumes_locked()
        pose = pose.copy()
        rotation = _quaternion_to_matrix(pose[3:])
        half_z = np.abs(rotation[2]) @ self._zone_probe.box_half
        for zone in sorted(self._solids, key=lambda v: v.top):
            if (zone.flat_top_at(pose[:2]) and pose[2] - half_z < zone.top
                    and pose[2] + half_z > zone.center[2] - zone.half[2]):
                pose[2] = zone.top + half_z
                if pose[2] > 1.0:
                    raise MotionRejected(f"Zone {zone.name} is too high to support the object here.")
        self._check_object_zones_locked(pose)
        return pose

    def _check_object_zones_locked(self, pose):
        self._zone_volumes_locked()
        for zone in self._solids:
            if self._zone_probe.object_gap(pose[:3], _quaternion_to_matrix(pose[3:]), zone) < -self._zone_probe.CONTACT:
                raise MotionRejected(f"Object would overlap zone: {zone.name}. Place it above the surface.")

    def _carried_hit_locked(self, q0, q1, volumes):
        if self._object_grasped:
            grasp = self._grasp_relative_position, self._grasp_relative_matrix
            return self._zone_probe.carried_hit(q0, q1, grasp, volumes, self._probe_pose)
        return None

    def _payload_reason(self, blocked):
        name = "the worktable" if blocked is self._table_volume else f"zone: {blocked.name}"
        return f"The carried object would enter {name}. Lift it higher or adjust the placement."

    def _blocked_reason(self, blocked):
        if blocked is self._table_volume:
            return "Table collision: the gripper would hit the worktable. Raise the pose or change the approach."
        return f"path intersects protection zone: {blocked.name}"

    def _advance_reference(self, elapsed: float | None = None):
        """Advance the arm and jaws together, including finger-only commands."""
        elapsed = float(self.model.opt.timestep) if elapsed is None else elapsed
        self._envelope_limit_mps = None
        path = self._path
        remaining = self._gripper_target - self._gripper_reference
        if elapsed <= 0 or (path is None and not remaining):
            return np.zeros(7), 0.
        if path is not None and self._schedule_key != self._timing_key():
            self._retime_locked(path)
        volumes = self._zone_volumes_locked()
        requested = float(np.clip(remaining, -self._gripper_speed * elapsed, self._gripper_speed * elapsed))
        advance = elapsed
        for _ in range(12):
            grip_step = requested * (advance / elapsed)
            target = self._target
            if path is not None:
                position, rate = path.sample(path.clock + advance)
                target = path.joints_at(position) if position < path.end else self._goal.copy()
            if not volumes:
                break
            # Include every crossed knot, also after a slow render. The jaws
            # may reach their target before or after any of these arm spans.
            joints = [self._target]
            if path is not None:
                joints.extend(path.q[path.segment(path.position)+1:path.segment(position)+1])
            joints.append(target)
            cap = math.inf
            jaw = self._zone_probe.jaw_travel * abs(grip_step)
            length = jaw
            for q0, q1 in zip(joints, joints[1:]):
                payload_hit = self._carried_hit_locked(q0, q1, volumes)
                if payload_hit is not None:
                    self._hold_locked()
                    self._last_error = self._payload_reason(payload_hit)
                    return np.zeros(7), 0.
                blocked, limit, travel = self._zone_probe.check(
                    q0, q1, self._gripper_reference, self._gripper_reference + grip_step, volumes)
                if blocked is not None:
                    self._hold_locked()
                    self._last_error = self._blocked_reason(blocked)
                    return np.zeros(7), 0.
                if limit is not None:
                    cap = min(cap, limit)
                length += travel - jaw  # count jaw travel only once per tick
            self._envelope_limit_mps = None if cap == math.inf else cap
            if length <= cap * elapsed:
                break
            advance *= .98 * cap * elapsed / length
        else:
            return np.zeros(7), 0.
        velocity = (target - self._target) / elapsed
        self._target = target
        if path is not None:
            path.clock += advance
            path.position, path.rate = position, rate
            if position >= path.end:
                self._path = None
        return velocity, grip_step

    def _timing_key(self):
        return (self._speed_scale, self.repository.zone_revision if self.repository else 0,
                self._gripper_target)

    def _retime_locked(self, path, *, preflight=False):
        key = self._timing_key()
        volumes = self._zone_volumes_locked()
        # A newly activated restriction has passed the activation guard.
        # Keep a separate runtime stop for out-of-band repository changes.
        if not preflight:
            volumes = [v for v in volumes if v.limit is not None]
        caps = np.ones(len(path.ds))
        if volumes:
            jaw = self._zone_probe.jaw_travel * abs(self._gripper_target - self._gripper_reference)
            for i in range(path.segment(path.position), len(path.ds)):
                if preflight:
                    payload_hit = self._carried_hit_locked(path.q[i], path.q[i+1], volumes)
                    if payload_hit is not None:
                        self._last_error = self._payload_reason(payload_hit)
                        raise MotionRejected(self._last_error)
                blocked, limit, travel = self._zone_probe.check(
                    path.q[i], path.q[i+1], self._gripper_reference, self._gripper_target, volumes)
                if blocked is not None:
                    self._last_error = self._blocked_reason(blocked)
                    raise MotionRejected(self._last_error)
                if limit is not None:
                    # Brake ahead of contact. The servo budgets concurrent
                    # finger motion separately, once per tick, not per knot.
                    caps[i] = min(1., .99 * limit * path.ds[i] / max(travel - jaw, 1e-12))
        path.retime(self._speed_scale, caps)
        self._schedule_key = key

    def _probe_pose(self, joints):
        self._probe.qpos[self._qpos] = joints
        mujoco.mj_kinematics(self.model, self._probe)
        return self._probe.xpos[self._tcp_body].copy(), self._probe.xmat[self._tcp_body].reshape(3, 3).copy()

    def _install_path_locked(self, joints, label, minimum_duration=0.0, fractions=None):
        if self._object_enabled and not self._object_grasped:
            for q0, q1 in zip(joints, joints[1:]):
                for q in ((q0 + q1) / 2, q1):
                    part = self._gripper_collision(q, self._gripper_reference)
                    if part:
                        self._last_error = self._collision_message(part)
                        raise MotionRejected(self._last_error)
        path = TeachingPath(joints, self._joint_speed, minimum_duration, fractions)
        self._retime_locked(path, preflight=True)
        self._target = joints[0].copy()
        self._goal = joints[-1].copy()
        self._path = path if np.any(np.abs(np.diff(joints, axis=0)) > 1e-12) else None
        self._motion_label = label
        self._last_error = None
        self._stopped = False

    def _pending_zone_hit_locked(self, volumes, closure):
        """Check the remaining arm path and both directions of jaw motion."""
        if not volumes:
            return None
        path = self._path
        joints = [self._target]
        if path is not None:
            joints.extend(path.q[path.segment(path.position)+1:])
        else:
            joints.append(self._target)
        for q0, q1 in zip(joints, joints[1:]):
            payload_hit = self._carried_hit_locked(q0, q1, volumes)
            if payload_hit is not None:
                return payload_hit
            blocked, _, _ = self._zone_probe.check(q0, q1, self._gripper_reference, closure, volumes)
            if blocked is not None:
                return blocked
        return None

    @staticmethod
    def _collision_message(part):
        name = "palm" if part == "base" else part.replace("finger_tip", "fingertip").replace("_", " ")
        return (f"Gripper collision: the {name} would enter the box. "
                "Check the approach, pose and gripper opening.")

    def _gripper_collision(self, joints, closure, *, object_pose=None):
        """Probe a proposed configuration without advancing the live scene."""
        probe = self._probe
        probe.qpos[:] = self.data.qpos
        probe.qpos[self._qpos] = joints
        probe.qpos[self._gripper_qposes] = self._gripper_signs * closure * .8
        if object_pose is not None:
            probe.qpos[self._object_qpos:self._object_qpos+7] = object_pose
        mujoco.mj_fwdPosition(self.model, probe)
        if np.linalg.norm(probe.xpos[self._tcp_body] - probe.xpos[self._object_body]) > .30:
            return None
        for geom, name in self._gripper_meshes.items():
            distance = mujoco.mj_geomDistance(self.model, probe, geom, self._object_geom, .01, None)
            if distance < -1e-5:
                return name
        return None

    def _check_object_pose_locked(self, pose):
        part = self._gripper_collision(self.data.qpos[self._qpos], self._gripper_reference,
                                       object_pose=pose)
        if part:
            raise MotionRejected(self._collision_message(part))

    def _between_pads_locked(self):
        """Require the narrow faces to overlap both pads, not just one corner."""
        tcp, rotation = self._tcp_pose_locked()
        center = rotation.T @ (self.data.xpos[self._object_body] - tcp)
        axes = rotation.T @ self.data.xmat[self._object_body].reshape(3, 3)
        half = np.abs(axes) @ self.model.geom_size[self._object_geom]
        # Local X closes the jaws. The pads end at Z=159 mm; leave at
        # least 15 mm of purchase beyond the near face and keep clear of the palm.
        return (abs(center[0]) <= .0015 and half[0] <= .0265
                and abs(center[1]) <= half[1] - .015
                and .110 <= center[2] - half[2] <= .144)

    def _checked_closure_locked(self, value):
        if not 0.0 <= value <= 1.0:
            raise MotionRejected("gripper target must be between 0 and 1")
        start = self._gripper_reference
        if not self._object_enabled or value <= start:
            return value
        if self._object_grasped:
            return start
        centered = self._between_pads_locked()
        if centered:
            value = min(value, max(start, GRASP_TARGET))
        joints = self.data.qpos[self._qpos]
        previous = start
        for closure in np.linspace(start, value, math.ceil((value-start)/.02)+1)[1:]:
            part = self._gripper_collision(joints, closure)
            if part:
                if not centered or not part.endswith("finger_tip"):
                    raise MotionRejected(self._collision_message(part))
                # With millimetre-rounded measurements one finger can touch
                # first. Stop there, not a few millimetres inside the box.
                for _ in range(12):
                    mid = (previous + closure) / 2
                    if self._gripper_collision(joints, mid):
                        closure = mid
                    else:
                        previous = mid
                return float(previous)
            previous = closure
        return value

    def _step_kinematic_servo(self, elapsed: float) -> None:
        """Advance a smooth, exact teaching servo while MuJoCo steps the scene."""
        if self._object_enabled:
            self._sync_surfaces_locked()
        tcp_before = self.data.xpos[self._tcp_body].copy()
        had_path = self._path is not None
        velocity, grip_step = self._advance_reference(elapsed)
        if self._object_enabled and not self._object_grasped and (had_path or grip_step):
            part = self._gripper_collision(self._target, self._gripper_reference + grip_step)
            if part:
                self._hold_locked()
                self._last_error = self._collision_message(part)
                return
        self._joint_velocity = velocity
        self.data.qpos[self._qpos] = self._target
        self.data.qvel[self._dofs] = velocity
        self._gripper_reference += grip_step
        gripper_position = self._gripper_signs * self._gripper_reference * 0.8
        gripper_velocity = self._gripper_signs * grip_step * 0.8 / max(elapsed, 1e-6)
        self.data.qpos[self._gripper_qposes] = gripper_position
        self.data.qvel[self._gripper_dofs] = gripper_velocity
        mujoco.mj_forward(self.model, self.data)
        self._update_grasp_locked(grip_step)
        mujoco.mj_step(self.model, self.data)
        # Do not let simplified arm dynamics move the commanded teaching pose.
        self.data.qpos[self._qpos] = self._target
        self.data.qvel[self._dofs] = 0.0
        self.data.qpos[self._gripper_qposes] = gripper_position
        self.data.qvel[self._gripper_dofs] = 0.0
        if not self._object_enabled:
            self.data.qpos[self._object_qpos : self._object_qpos + 7] = self._inactive_object_pose
            self.data.qvel[self._object_dof : self._object_dof + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self._tcp_speed_mps = float(np.linalg.norm(self.data.xpos[self._tcp_body] - tcp_before)) / max(elapsed, 1e-6)
        if self._object_grasped:
            self._place_grasped_object_locked()
            mujoco.mj_forward(self.model, self.data)
        if had_path and self._path is None and not self._stopped:
            position, rotation = self._tcp_pose_locked()
            if (np.linalg.norm(position - self._tcp_goal_position) > .0005
                    or np.trace(rotation @ self._tcp_goal_matrix.T) < 1+2*math.cos(.002)):
                self._hold_locked()
                self._last_error = "Motion stopped: the requested final tool pose was not reached."

    def _update_grasp_locked(self, grip_step) -> None:
        """Only a closing command with two-sided contact can pick up a box."""
        if not self._object_enabled:
            return
        if self._object_grasped:
            if grip_step < 0:
                self._object_grasped = False
                # Invalidate frozen grasp suggestions without invalidating
                # the Code Lab exercise that intentionally moved this box.
                self._grasp_revision += 1
                self._sensor_revision = -1
            else:
                self._place_grasped_object_locked()
            return
        if (grip_step <= 0 or self._gripper_reference < self._gripper_target
                or self._gripper_reference < .38
                or not self._between_pads_locked()):
            return
        gaps = [mujoco.mj_geomDistance(self.model, self.data, geom, self._object_geom, .01, None)
                for geom, name in self._gripper_meshes.items() if name.endswith("finger_tip")]
        if len(gaps) != 2 or min(gaps) > .0001 or max(gaps) > .0032:
            return
        tcp, rotation = self._tcp_pose_locked()
        self._grasp_relative_position = rotation.T @ (self.data.xpos[self._object_body] - tcp)
        self._grasp_relative_matrix = rotation.T @ self.data.xmat[self._object_body].reshape(3, 3)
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
            camera.azimuth = self._camera_azimuth
            now = time.monotonic()
            # Use this frame's detection for both the D435 and workspace outlines.
            if self._perception_enabled and now - self._sensor_last_render_at >= self._sensor_period:
                try:
                    self._render_sensor_locked()
                    self._sensor_last_render_at = now
                except Exception as exc:
                    self._sensor_error = str(exc)
                    self._sensor_qpos = None
                    self._perception = {
                        "ready": False,
                        "detected": False,
                        "error": str(exc),
                        "config": dict(self._perception_config),
                    }
                    if self._sensor_renderer is not None:
                        self._sensor_renderer.close()
                        self._sensor_renderer = None
            elif not self._perception_enabled:
                self._sensor_frames = {view: None for view in SENSOR_VIEWS}
                self._calibration_overlay_frame = None
                self._calibration_detection = {"markers": 0, "corners": 0, "ready": False}

            requests = {key for key, until in self._workspace_requests.items() if until > now}
            # Render a second view only if two tabs are requesting different views.
            for show_camera, view in {(key[0], key[1]) for key in requests} or {(False, "")}:
                overlay = self._lab_preview if view == "lab" else None
                application = view in ("poses", "trajectory")
                if overlay and (overlay["revision"] != self._grasp_revision or
                                (self._object_grasped and "pick" in overlay)):
                    overlay = None
                camera.distance = self._camera_distance
                camera.elevation = self._camera_elevation
                camera.lookat[:] = self._camera_lookat
                if overlay and "focus" in overlay:
                    # Keep a close view of all three poses. Preserve the user's orbit,
                    # pan and zoom and leave the normal workspace camera untouched.
                    # The preview must not pan when the student drags a slider.
                    focus = overlay["focus"]
                    camera.lookat[:] += focus - self._camera_default_lookat
                    camera.distance *= .43
                elif application and self._vision_framing is not None:
                    # Preserve the same close-up when the preview gives way to the live run.
                    focus, scale = self._vision_framing
                    camera.lookat[:] += focus - self._camera_default_lookat
                    camera.distance *= scale
                    # A steeper default separates the destination from the fingers.
                    # Keep both ends of the normal orbit range accessible.
                    camera.elevation = np.interp(self._camera_elevation, [-85., self._camera_default_elevation, 85.],
                                                  [-85., -43., 85.])
                elif show_camera:
                    # Include the calibrated camera even when it is beyond the table edge.
                    camera.lookat[0] += max(0., self._camera_link_position[0] / 2 - .60)
                self._renderer.update_scene(
                    self.data, camera=camera, scene_option=self._camera_visuals if show_camera else None
                )
                self._append_zone_geometries_locked()
                if overlay and "pick" in overlay:
                    pick, pose = overlay["pick"], overlay["pose"]
                    self._append_ghost_gripper_locked(pick, pose, pick["closure"] if pose == "lift" else 0.,
                                                      [.12, .72, 1., .52])
                if application and self._vision_preview is not None:
                    self._append_vision_preview_locked(trajectory=view == "trajectory")
                workspace = cv2.cvtColor(self._renderer.render(), cv2.COLOR_RGB2BGR)
                cameras = self._renderer.scene.camera
                camera_pose = mujoco.mjv_averageCamera(cameras[0], cameras[1])
                if show_camera:
                    self._label_camera_locked(workspace, camera_pose)
                if overlay:
                    self._draw_lab_overlay_locked(workspace, camera_pose, overlay)
                board = self._proposed_board_locked()
                if board is not None:
                    vertices = [self._workspace_pixel(workspace, camera_pose, p, clip=False) for p in board]
                    if None not in vertices:
                        self._paint_board_target_locked(workspace, vertices, workspace=True)
                self._workspace_frames[show_camera, view, False] = self._encode_image(workspace, ".jpg", 82)
                if (show_camera, view, True) in requests:
                    self._draw_base_axes_locked(workspace, camera_pose)
                    self._workspace_frames[show_camera, view, True] = self._encode_image(workspace, ".jpg", 82)
                else:
                    self._workspace_frames.pop((show_camera, view, True), None)
            self._frame_error = None
        except Exception as exc:  # Rendering may be unavailable on a headless host.
            self._frame_error = str(exc)
            self._render_disabled = True
            if self._renderer is not None:
                self._renderer.close()
                self._renderer = None

    def _sensor_camera(self) -> mujoco.MjvCamera:
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
        camera.fixedcamid = self._sensor_camera_id
        return camera

    @staticmethod
    def _encode_image(image: np.ndarray, extension: str, quality: int = 90) -> bytes | None:
        parameters = (
            [cv2.IMWRITE_JPEG_QUALITY, quality]
            if extension.lower() in (".jpg", ".jpeg")
            else []
        )
        ok, encoded = cv2.imencode(extension, image, parameters)
        return encoded.tobytes() if ok else None

    def _render_sensor_locked(self) -> None:
        # Render actual extra pixels for subpixel board corners, not a resized
        # copy of the classroom RGB feed. GL contexts stay on the render thread.
        width, height = (1280, 960) if self._calibration_board_attached else self._sensor_size
        if self._sensor_renderer is not None and self._sensor_renderer.width != width:
            self._sensor_renderer.close()
            self._sensor_renderer = None
        if self._sensor_renderer is None:
            self.model.vis.global_.offwidth = max(width, self.model.vis.global_.offwidth)
            self.model.vis.global_.offheight = max(height, self.model.vis.global_.offheight)
            self._sensor_renderer = mujoco.Renderer(
                self.model, height=height, width=width
            )
        camera = self._sensor_camera()
        self._sensor_renderer.disable_depth_rendering()
        self._sensor_renderer.update_scene(self.data, camera=camera)
        rgb = self._sensor_renderer.render().copy()

        scene_cameras = self._sensor_renderer.scene.camera
        # MuJoCo stores a stereo pair even for this monoscopic offscreen view.
        # The rendered optical center is the midpoint between the two eyes.
        camera_position = np.mean(
            [np.asarray(scene_cameras[index].pos, dtype=float) for index in (0, 1)],
            axis=0,
        )
        camera_forward = np.mean(
            [np.asarray(scene_cameras[index].forward, dtype=float) for index in (0, 1)],
            axis=0,
        )
        camera_up = np.mean(
            [np.asarray(scene_cameras[index].up, dtype=float) for index in (0, 1)],
            axis=0,
        )

        self._sensor_renderer.enable_depth_rendering()
        self._sensor_renderer.update_scene(self.data, camera=camera)
        depth = self._sensor_renderer.render().copy()
        self._sensor_renderer.disable_depth_rendering()

        self._update_perception_locked(
            rgb,
            depth,
            camera_position,
            camera_forward,
            camera_up,
        )
        self._sensor_qpos = self.data.qpos[self._qpos].copy()
        self._sensor_revision = self._scene_revision
        self._sensor_error = None

    def _update_perception_locked(
        self,
        rgb: np.ndarray,
        depth: np.ndarray,
        camera_position: np.ndarray,
        camera_forward: np.ndarray,
        camera_up: np.ndarray,
    ) -> None:
        result, mask, overlay = self._detect_object(
            rgb,
            depth,
            camera_position,
            camera_forward,
            camera_up,
            self._perception_config,
            self._sensor_fovy,
        )
        measured_camera_to_base = np.asarray(result["camera_to_base"], dtype=float)
        if not self._calibration_reference_ready:
            self._calibration_reference_matrix = measured_camera_to_base.copy()
            self._calibration_reference_ready = True
        if self._calibration_active_matrix is not None:
            result["camera_to_base"] = self._calibration_active_matrix.tolist()
            camera_point = result.get("camera_point_m")
            if camera_point is not None:
                point = self._calibration_active_matrix[:3, :3] @ np.asarray(camera_point, dtype=float)
                result["base_point_m"] = (point + self._calibration_active_matrix[:3, 3]).tolist()
        if (self._calibration_source != "none" and result.get("detected")
                and self._object_enabled and not self._calibration_board_attached):
            result["grasp_pose"] = _teaching_grasp(
                mask, depth, result, self.model.geom_size[self._object_geom], self._solids
            )
        depth_image = self._colorize_depth(depth)
        rgb_bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        overlay_bgr = cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR)
        self._sensor_frames["rgb"] = self._encode_image(rgb_bgr, ".jpg", 88)
        self._sensor_rgb = rgb.copy()
        self._sensor_depth = depth.copy()
        self._sensor_frames["depth"] = self._encode_image(depth_image, ".jpg", 90)
        self._sensor_frames["mask"] = self._encode_image(mask, ".png")
        self._sensor_frames["detection"] = self._encode_image(
            overlay_bgr, ".jpg", 90
        )
        if self._calibration_board_attached:
            self._update_calibration_overlay_locked(rgb)
        else:
            self._calibration_overlay_frame = self._sensor_frames["rgb"]
            self._calibration_detection = {"markers": 0, "corners": 0, "ready": False}
        result["config"] = dict(self._perception_config)
        result["grasp_revision"] = self._grasp_revision
        self._perception = result

    def _update_calibration_overlay_locked(self, rgb: np.ndarray) -> None:
        """Render the ChArUco detections used by the calibration lesson."""
        overlay = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        try:
            features = self._detect_charuco_features(rgb)
            marker_corners = features["marker_corners"]
            marker_ids = features["marker_ids"]
            charuco_corners = features["charuco_corners"]
            charuco_ids = features["charuco_ids"]
            if marker_ids is not None and len(marker_ids):
                cv2.aruco.drawDetectedMarkers(overlay, marker_corners, marker_ids)
                for corners, marker_id in zip(marker_corners, marker_ids.reshape(-1)):
                    center = np.mean(np.asarray(corners).reshape(-1, 2), axis=0)
                    cv2.putText(
                        overlay,
                        str(int(marker_id)),
                        (int(center[0]) + 4, int(center[1]) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (0, 255, 255),
                        1,
                        cv2.LINE_AA,
                    )
            if charuco_corners is not None and len(charuco_corners):
                cv2.aruco.drawDetectedCornersCharuco(
                    overlay, charuco_corners, charuco_ids, (0, 220, 0)
                )
            marker_count = 0 if marker_ids is None else int(len(marker_ids))
            corner_count = 0 if charuco_ids is None else int(len(charuco_ids))
            ready = corner_count >= VIRTUAL_CHARUCO_MIN_CORNERS
            self._calibration_detection = {
                "markers": marker_count,
                "corners": corner_count,
                "ready": ready,
            }
        except (cv2.error, ValueError):
            self._calibration_detection = {"markers": 0, "corners": 0, "ready": False}

        marker_count = self._calibration_detection["markers"]
        corner_count = self._calibration_detection["corners"]
        ready = self._calibration_detection["ready"]
        status = "BOARD DETECTED" if ready else "MOVE BOARD INTO VIEW"
        color = (70, 190, 80) if ready else (0, 180, 255)
        cv2.rectangle(overlay, (0, 0), (overlay.shape[1], 35), (20, 30, 35), -1)
        cv2.putText(
            overlay,
            f"ChArUco | {marker_count} markers | {corner_count} corners | {status}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.58,
            color,
            2,
            cv2.LINE_AA,
        )
        self._calibration_overlay_frame = self._encode_image(overlay, ".jpg", 90)
        self._calibration_markers_bgr = overlay

    @staticmethod
    def _colorize_depth(depth: np.ndarray) -> np.ndarray:
        finite = np.isfinite(depth) & (depth > 0.0)
        normalized = np.zeros(depth.shape, dtype=np.uint8)
        if np.any(finite):
            clipped = np.clip(depth, 0.20, 1.50)
            normalized[finite] = np.uint8(
                np.clip((1.50 - clipped[finite]) / 1.30 * 255.0, 0.0, 255.0)
            )
        colored = cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)
        colored[~finite] = 0
        return colored

    @staticmethod
    def _detect_object(
        rgb: np.ndarray,
        depth: np.ndarray,
        camera_position: np.ndarray,
        camera_forward: np.ndarray,
        camera_up: np.ndarray,
        config: dict[str, int],
        fovy: float,
    ) -> tuple[dict[str, Any], np.ndarray, np.ndarray]:
        height, width = rgb.shape[:2]
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        lower = np.array(
            [config["h_min"], config["s_min"], config["v_min"]], dtype=np.uint8
        )
        upper = np.array([config["h_max"], 255, 255], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower, upper)
        kernel = np.ones((5, 5), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [
            contour
            for contour in contours
            if cv2.contourArea(contour) >= float(config["min_area"])
        ]
        overlay = rgb.copy()

        fy = height / (2.0 * math.tan(math.radians(fovy) / 2.0))
        # The MuJoCo sensor render uses the same focal scale on both image
        # axes for this teaching camera configuration.
        fx = fy
        cx = (width - 1.0) / 2.0
        cy = (height - 1.0) / 2.0
        forward = camera_forward / np.linalg.norm(camera_forward)
        up = camera_up / np.linalg.norm(camera_up)
        right = np.cross(forward, up)
        right /= np.linalg.norm(right)
        down = -up
        rotation_camera_to_base = np.column_stack((right, down, forward))
        camera_to_base = np.eye(4)
        camera_to_base[:3, :3] = rotation_camera_to_base
        camera_to_base[:3, 3] = camera_position

        result: dict[str, Any] = {
            "ready": True,
            "detected": False,
            "error": None,
            "image_size": {"width": width, "height": height},
            "intrinsics": {"fx": fx, "fy": fy, "cx": cx, "cy": cy},
            "camera_to_base": camera_to_base.tolist(),
            "camera_pose": {
                "position": camera_position.tolist(),
                "forward": forward.tolist(),
                "up": up.tolist(),
            },
        }
        if not contours:
            cv2.putText(
                overlay,
                "OBJECT NOT DETECTED",
                (18, 34),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (230, 70, 70),
                2,
                cv2.LINE_AA,
            )
            return result, mask, overlay

        contour = max(contours, key=cv2.contourArea)
        moments = cv2.moments(contour)
        if abs(moments["m00"]) < 1e-9:
            return result, mask, overlay
        u = int(round(moments["m10"] / moments["m00"]))
        v = int(round(moments["m01"] / moments["m00"]))
        u = int(np.clip(u, 0, width - 1))
        v = int(np.clip(v, 0, height - 1))
        local = np.zeros(mask.shape, dtype=np.uint8)
        cv2.circle(local, (u, v), 6, 255, -1)
        valid = (local > 0) & (mask > 0) & np.isfinite(depth) & (depth > 0.0)
        if not np.any(valid):
            valid = (mask > 0) & np.isfinite(depth) & (depth > 0.0)
        if not np.any(valid):
            result["error"] = "detected mask has no valid depth"
            return result, mask, overlay

        z = float(np.median(depth[valid]))
        camera_point = np.array(
            [(u - cx) * z / fx, (v - cy) * z / fy, z], dtype=float
        )
        base_point = camera_position + rotation_camera_to_base @ camera_point
        x, y, box_width, box_height = cv2.boundingRect(contour)
        area = float(cv2.contourArea(contour))
        fill_ratio = area / max(float(box_width * box_height), 1.0)

        cv2.drawContours(overlay, [contour], -1, (40, 220, 80), 2)
        cv2.drawMarker(
            overlay,
            (u, v),
            (255, 220, 30),
            cv2.MARKER_CROSS,
            22,
            2,
        )
        result.update(
            {
                "detected": True,
                "pixel": {"u": u, "v": v},
                "depth_m": z,
                "camera_point_m": camera_point.tolist(),
                "base_point_m": base_point.tolist(),
                "mask_area_px": area,
                "fill_ratio": fill_ratio,
                "contour": contour.reshape(-1, 2).tolist(),
                "bounding_box": {
                    "x": x,
                    "y": y,
                    "width": box_width,
                    "height": box_height,
                },
            }
        )
        return result, mask, overlay

    @staticmethod
    def _workspace_pixel(image, camera, position, *, clip=True):
        height, width = image.shape[:2]
        right = np.cross(camera.forward, camera.up)
        vertical_span = camera.frustum_top - camera.frustum_bottom
        displacement = position - camera.pos
        depth = float(displacement @ camera.forward)
        if vertical_span > 0 and depth > camera.frustum_near:
            scale = 1.0 if camera.orthographic else camera.frustum_near / depth
            x = (float(displacement @ right) * scale - camera.frustum_center) * height / vertical_span
            y = (camera.frustum_top - float(displacement @ camera.up) * scale) * height / vertical_span
            origin = (round(width / 2 + x), round(y))
            if not clip or (0 <= origin[0] < width and 0 <= origin[1] < height):
                return origin
        return None

    def _label_camera_locked(self, image, camera):
        point = self._workspace_pixel(image, camera, self._camera_link_position)
        if point is None:
            return
        x, y = point
        anchor = (max(4, min(x - 19, image.shape[1] - 50)), y - 16 if y > 34 else y + 28)
        for color, thickness in [((30, 40, 50), 3), ((245, 240, 222), 1)]:
            cv2.putText(image, "D435", anchor, cv2.FONT_HERSHEY_SIMPLEX, .5, color, thickness, cv2.LINE_AA)

    def _draw_base_axes_locked(self, image: np.ndarray, camera: mujoco.MjvGLCamera) -> None:
        """Draw a camera-aligned orientation key and mark the base in the scene."""
        rotation = self.data.xmat[self._base_body].reshape(3, 3)
        right = np.cross(camera.forward, camera.up)
        origin = self._workspace_pixel(image, camera, self.data.xpos[self._base_body])
        if origin is not None:
            cv2.circle(image, origin, 5, (20, 25, 29), -1, cv2.LINE_AA)
            cv2.circle(image, origin, 3, (240, 244, 245), -1, cv2.LINE_AA)

        hub = np.array([59.0, 59.0])
        center = (59, 59)
        ink = (28, 35, 40)
        font = cv2.FONT_HERSHEY_SIMPLEX
        cv2.circle(image, center, 48, ink, -1, cv2.LINE_AA)
        cv2.circle(image, center, 48, (106, 122, 132), 1, cv2.LINE_AA)
        colors = ((78, 91, 255), (112, 224, 89), (255, 174, 81))  # BGR
        for axis, (label, color) in enumerate(zip(("+X", "+Y", "+Z"), colors)):
            direction = rotation[:, axis]
            vector = np.array([direction @ right, -direction @ camera.up])
            tip = tuple(np.rint(hub + 28 * vector).astype(int))
            if np.linalg.norm(vector) < 0.15:
                cv2.circle(image, tip, 4, color, 1, cv2.LINE_AA)
                continue
            cv2.arrowedLine(image, center, tip, color, 2, cv2.LINE_AA, tipLength=0.25)
            label_pos = tuple(np.rint(hub + 37 * vector / np.linalg.norm(vector) + [-7, 4]).astype(int))
            cv2.putText(image, label, label_pos, font, 0.38, ink, 3, cv2.LINE_AA)
            cv2.putText(image, label, label_pos, font, 0.38, color, 1, cv2.LINE_AA)
        cv2.circle(image, center, 2, (240, 244, 245), -1, cv2.LINE_AA)

    def lab_reference_point(self, camera_point):
        """Ground truth for the server-side point alignment exercise only."""
        with self._lock:
            if not self._perception_enabled or self._calibration_source == "none":
                raise MotionRejected("Apply the calibration before starting Vision Lab.")
            return (self._calibration_reference_locked() @ [*camera_point, 1.])[:3]

    def set_lab_preview(self, overlay, *, check=False, running=False):
        """Only change the optional teaching view, never the active calibration or robot."""
        with self._lock:
            if (self._calibration_source == "none" or self._calibration_board_attached
                    or overlay["scene"] != self._scene_revision or overlay["revision"] != self._grasp_revision):
                raise MotionRejected("The scene changed. Take a new image.")
            if "pick" in overlay and check:
                self._check_vision_zones_locked(overlay["pick"], through=overlay["pose"])
            # Keep the close-up during execution, but remove the ghost gripper.
            self._lab_preview = {k: overlay[k] for k in ("revision", "focus")} if running else overlay

    def _append_ghost_gripper_locked(self, pick, pose, closure, color):
        """Place copies of the visible Robotiq meshes at the selected tool pose."""
        scene, probe = self._renderer.scene, self._probe
        probe.qpos[:] = self.data.qpos
        probe.qpos[self._gripper_qposes] = self._gripper_signs * closure * .8
        mujoco.mj_fwdPosition(self.model, probe)
        rotation = _quaternion_to_matrix(np.asarray(pick["quaternion"]))
        delta = rotation @ probe.xmat[self._tcp_body].reshape(3, 3).T
        rgba = np.asarray(color, dtype=np.float32)
        for src in scene.geoms[:scene.ngeom]:
            g = src.objid
            if src.objtype != mujoco.mjtObj.mjOBJ_GEOM or g not in self._gripper_meshes:
                continue
            if scene.ngeom >= scene.maxgeom:
                break
            position = pick[pose] + delta @ (probe.geom_xpos[g] - probe.xpos[self._tcp_body])
            axes = delta @ probe.geom_xmat[g].reshape(3, 3)
            ghost = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(ghost, mujoco.mjtGeom.mjGEOM_MESH, src.size.astype(float),
                               position, axes.ravel(), rgba)
            ghost.dataid = src.dataid
            scene.ngeom += 1

    @staticmethod
    def _draw_alignment_views(image, delta_mm):
        """Show depth errors that the current workspace perspective can hide."""
        height, width = image.shape[:2]
        if width < 260 or height < 240:
            return
        # Both views use the same scale. Only zoom out when a point would be clipped.
        scale = 34 / max(55., np.max(np.abs(delta_mm)))
        for index, vertical in enumerate(("Y", "Z")):
            x, y = 66 + 114 * index, height - 66
            cv2.rectangle(image, (x-54, y-54), (x+54, y+54), (48, 36, 24), -1)
            cv2.rectangle(image, (x-54, y-54), (x+54, y+54), (116, 100, 84), 1)
            for dx, dy in ((39, 0), (0, -39)):
                cv2.arrowedLine(image, (x-dx, y-dy), (x+dx, y+dy), (152, 140, 123), 1,
                                cv2.LINE_AA, tipLength=.07)
            for label, origin in (("X", (x+41, y+5)), (vertical, (x-5, y-41))):
                cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .43,
                            (255, 250, 245), 1, cv2.LINE_AA)
            tip = (x + round(delta_mm[0] * scale), y - round(delta_mm[index+1] * scale))
            cv2.circle(image, (x, y), 9, (100, 238, 72), 2, cv2.LINE_AA)
            cv2.circle(image, tip, 5, (8, 151, 255), -1, cv2.LINE_AA)

    def _draw_lab_overlay_locked(self, image, camera, overlay):
        def pixel(point):
            return self._workspace_pixel(image, camera, np.asarray(point))

        def marker(point, color, radius, width):
            p = pixel(point)
            if p is not None:
                cv2.circle(image, p, radius, (30, 35, 40), width + 2 if width > 0 else 6, cv2.LINE_AA)
                cv2.circle(image, p, radius, color, width, cv2.LINE_AA)

        if "camera" in overlay:
            for frame in (np.eye(4), np.asarray(overlay["camera"])):
                origin = frame[:3, 3]
                for axis, color in enumerate(((78, 91, 255), (112, 224, 89), (255, 174, 81))):
                    start, end = pixel(origin), pixel(origin + .14 * frame[:3, axis])
                    if start and end:
                        cv2.arrowedLine(image, start, end, (30, 35, 40), 5, cv2.LINE_AA, tipLength=.22)
                        cv2.arrowedLine(image, start, end, color, 3, cv2.LINE_AA, tipLength=.22)
        if "reference_point" in overlay:
            # Draw the same pair of 3D points as the distance check, independent of orbit.
            marker(overlay["reference_point"], (100, 238, 72), 10, 3)
            marker(overlay["point"], (8, 151, 255), 4, -1)
            self._draw_alignment_views(image, (overlay["point"] - overlay["reference_point"]) * 1000)
        elif "point" in overlay:
            marker(overlay["point"], (25, 222, 255), 5, -1)
        elif "pick" in overlay:
            pick = overlay["pick"]
            marker(overlay["centre"], (230, 99, 221), 4, -1)
            if "goal" in overlay:
                marker(overlay["goal"], (100, 238, 72), 10, 3)
            marker(pick[overlay["pose"]], (255, 206, 67), 6, 3)

    def set_vision_preview(self, target):
        with self._lock:
            if target is not None:
                self._check_vision_zones_locked(target)
                if "objectGoal" in target:
                    points = np.array([target[k] for k in ("start", "pregrasp", "objectStart", "objectGoal",
                                                            "lift", "transfer", "retreat")])
                    lower = points.min(axis=0)
                    lower[2] -= self.model.geom_size[self._object_geom, 2]
                    focus = (lower + points.max(axis=0)) / 2
                    self._vision_framing = (focus, max(.43, np.linalg.norm(np.ptp(points, axis=0)) * .85))
            # Never serve a cached ghost after execution starts or a plan changes.
            for key in list(self._workspace_frames):
                if key[1] in ("poses", "trajectory"):
                    del self._workspace_frames[key]
            self._vision_preview = target

    def _check_vision_zones_locked(self, target, *, through=None):
        """Check the S2 preview with open jaws, closed transport and release."""
        volumes = [v for v in self._zone_volumes_locked() if v.limit is None]
        if not volumes and not through and "exercises" not in target:
            return
        q = self.data.qpos[self._qpos].copy()
        closure = self._gripper_reference
        rotation = _quaternion_to_matrix(np.asarray(target["quaternion"]))
        grasp = None
        steps = (0., "pregrasp", "grasp", target["closure"], "lift")
        if through:
            steps = steps[:steps.index(through) + 1]
        else:
            steps += ("transfer", "place", 0., "retreat")
        for step in steps:
            if isinstance(step, str):
                joints, _ = self._cartesian_path_locked(q, np.asarray(target[step]), rotation)
                end = closure
            else:
                joints, end = [q, q], step
                if step and self._object_enabled:
                    tcp, axes = self._probe_pose(q)
                    grasp = (axes.T @ (self.data.xpos[self._object_body] - tcp),
                             axes.T @ self.data.xmat[self._object_body].reshape(3, 3))
                else:
                    grasp = None
            for a, b in zip(joints, joints[1:]):
                if step in ("pregrasp", "grasp") and self._object_enabled:
                    for probe in ((a + b) / 2, b):
                        part = self._gripper_collision(probe, closure)
                        if part:
                            raise MotionRejected(self._collision_message(part))
                if grasp is not None:
                    payload_hit = self._zone_probe.carried_hit(a, b, grasp, volumes, self._probe_pose)
                    if payload_hit is not None:
                        raise MotionRejected(self._payload_reason(payload_hit))
                blocked, _, _ = self._zone_probe.check(a, b, closure, end, volumes)
                if blocked is not None:
                    raise MotionRejected(self._blocked_reason(blocked))
            q, closure = joints[-1], end

    def _append_vision_preview_locked(self, *, trajectory):
        scene = self._renderer.scene
        target = self._vision_preview
        if scene.ngeom >= scene.maxgeom:
            return
        # The tool origin is outside the fingers. Translate the box itself
        # to its goal, preserving its actual dimensions and orientation.
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_BOX,
                            self.model.geom_size[self._object_geom], np.asarray(target["objectGoal"]),
                            self.data.geom_xmat[self._object_geom], np.array([1., .45, .04, .26], np.float32))
        scene.geoms[scene.ngeom].emission = .35
        # Decorative geometry is excluded from MuJoCo's shadow pass.
        scene.geoms[scene.ngeom].category = mujoco.mjtCatBit.mjCAT_DECOR
        scene.ngeom += 1
        if not trajectory:
            return
        names = ("pregrasp", "grasp", "lift", "transfer", "place", "retreat")
        previous = np.asarray(target["start"], dtype=float)
        for name in names:
            point = np.asarray(target[name], dtype=float)
            if scene.ngeom >= scene.maxgeom:
                break
            if np.linalg.norm(point - previous) < 1e-8:
                continue
            line = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(line, mujoco.mjtGeom.mjGEOM_CAPSULE,
                np.zeros(3), previous, np.eye(3).ravel(), np.array([.05,.90,1.,.90], np.float32))
            mujoco.mjv_connector(line, mujoco.mjtGeom.mjGEOM_CAPSULE, .0017, previous, point)
            line.emission = .65
            line.category = mujoco.mjtCatBit.mjCAT_DECOR
            scene.ngeom += 1
            previous = point

    def _append_zone_geometries_locked(self) -> None:
        if self.repository is None or self._renderer is None:
            return
        scene = self._renderer.scene
        geoms = []
        for zone in self.repository.display_zones():
            inner_color = [0.95, 0.55, 0.08, 0.27] if zone.get("preview") else [0.75, 0.12, 0.12, 0.28]
            geoms.append((zone, inner_color))
            if self._envelopes_supported and (outer := zone_envelope(zone)) is not None:
                geoms.append((outer, [0.20, 0.74, 0.96, 0.16]))
        for zone, color in geoms:
            if scene.ngeom >= scene.maxgeom:
                break
            shape = zone.get("shape", "box")
            if shape in ("sphere", "cylinder"):
                center = zone["center"]
                if isinstance(center, dict):
                    center = [center[axis] for axis in ("x", "y", "z")]
                position = np.asarray(center, dtype=float)

            if shape == "sphere":
                geom_type = mujoco.mjtGeom.mjGEOM_SPHERE
                size = np.array([float(zone["radius"]), 0.0, 0.0], dtype=float)
            elif shape == "cylinder":
                geom_type = mujoco.mjtGeom.mjGEOM_CYLINDER
                radius = float(zone["radius"])
                # mjv_initGeom takes radius in slot 0 and half-height in slot 1.
                size = np.array([radius, float(zone["height"]) / 2.0, 0.0], dtype=float)
            else:
                low = np.asarray(zone["min"], dtype=float)
                high = np.asarray(zone["max"], dtype=float)
                size = (high - low) / 2.0
                position = (high + low) / 2.0
                geom_type = mujoco.mjtGeom.mjGEOM_BOX
            mujoco.mjv_initGeom(
                scene.geoms[scene.ngeom],
                geom_type,
                size,
                position,
                np.eye(3).reshape(9),
                np.asarray(color, dtype=np.float32),
            )
            scene.ngeom += 1

    def zone_overlap_warning(self, zone: dict[str, Any], *, tcp_position=None) -> str | None:
        with self._lock:
            tcp = self._tcp_pose_locked()[0] if tcp_position is None else tcp_position
            if point_in_zone(tcp, {**zone, "enabled": True}):
                return "The tool center point is inside this zone. Move the robot or adjust the zone before activating it."
            if self._envelopes_supported and self._gripper_touches_zone_locked(ZoneVolume(zone)):
                return "This zone touches the gripper. Move the robot or adjust the zone before activating it."
            if self._envelopes_supported and self._object_overlaps_zone_locked(ZoneVolume(zone)):
                return "This zone overlaps the object. Move the object or lower the top surface."
            for geom in self._robot_visual_geoms:
                if self._envelopes_supported and geom in self._zone_probe.geoms:
                    continue
                if self.model.geom_rgba[geom, 3] <= 0:
                    continue
                rotation = self.data.geom_xmat[geom].reshape(3, 3)
                bounds = self.model.geom_aabb[geom]
                center = self.data.geom_xpos[geom] + rotation @ bounds[:3]
                half = np.abs(rotation) @ bounds[3:]
                if zone_overlaps_bounds(zone, center - half, center + half):
                    return "This zone may overlap the robot arm. Arm links are not protected."
            return None

    def _gripper_touches_zone_locked(self, volume):
        q = self.data.qpos[self._qpos]
        c = self._gripper_reference
        return self._zone_probe.check(q, q, c, c, [volume])[0] is not None

    def _object_overlaps_zone_locked(self, volume):
        return self._object_enabled and self._zone_probe.object_gap(
            self.data.xpos[self._object_body], self.data.xmat[self._object_body].reshape(3, 3),
            volume) < -self._zone_probe.CONTACT

    @contextmanager
    def zone_activation_guard(self, *, external_tcp=None, external=False):
        """Check and save under the simulator lock, before the next motion step."""
        with self._lock:
            def validate(zone: dict[str, Any]) -> None:
                if not zone.get("enabled", True):
                    return
                if not self._envelopes_supported and zone.get("envelope"):
                    raise MotionRejected("Slowdown envelopes are available only in the kinematic simulator.")
                if external and external_tcp is None:
                    raise MotionRejected("The tool position is unavailable. Wait for the simulator before activating a zone.")
                tcp = external_tcp if external else self._tcp_pose_locked()[0]
                if point_in_zone(tcp, zone):
                    raise MotionRejected(
                        "The tool center point is inside this zone. Move the robot or adjust the zone before activating it."
                    )
                if not external:
                    volume = ZoneVolume(zone)
                    if self._gripper_touches_zone_locked(volume):
                        raise MotionRejected("This zone touches the gripper. Move the robot or adjust the zone before activating it.")
                    if self._object_overlaps_zone_locked(volume):
                        raise MotionRejected("This zone overlaps the object. Move the object or lower the top surface.")
                    if self._pending_zone_hit_locked([volume], self._gripper_target):
                        raise MotionRejected("The gripper or its object is moving through this zone. Stop or wait for the motion before activating it.")
            yield validate

    @staticmethod
    def _calibration_transform_summary(matrix: np.ndarray | None) -> dict[str, Any] | None:
        if matrix is None:
            return None
        rotation = np.asarray(matrix[:3, :3], dtype=float)
        translation = np.asarray(matrix[:3, 3], dtype=float)
        return {
            "translation_m": translation.tolist(),
            "translation_mm": (translation * 1000.0).tolist(),
            "quaternion_wxyz": _matrix_to_quaternion(rotation).tolist(),
            "matrix": matrix.tolist(),
        }

    def _calibration_route_pose_locked(self, index: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if not 0 <= index < len(TEACHING_CALIBRATION_ROUTE):
            raise MotionRejected("calibration pose index is outside the route")
        if self._calibration_route_cache is None:
            home_position, home_rotation = self._tcp_pose_for_joints_locked(HOME)
            targets = []
            for label, suggestion_index, translation, rpy_degrees in TEACHING_CALIBRATION_ROUTE:
                # The physical controller expresses the target orientation as
                # home_orientation * RPY_offset. MuJoCo exposes the inverse
                # body rotation, so the equivalent simulated target is the
                # transpose of that physical orientation.
                rpy_rotation = _rpy_to_matrix(np.radians(rpy_degrees))
                target_position = home_position + np.asarray(translation, dtype=float)
                target_rotation = rpy_rotation.T @ home_rotation
                joints = self._solve_ik_locked(target_position, target_rotation, seed=HOME)
                # Project the four corners of the actual page at the solved pose.
                # The probe never moves the live robot or alters a camera sample.
                self._probe_pose(joints)
                plate = self.model.geom("charuco_board_plate")
                w, h = plate.size[:2]
                z = self.model.geom("charuco_board_surface").pos[2]
                corners = np.array([[-w,h,z], [w,h,z], [w,-h,z], [-w,-h,z]])
                board = self._charuco_board_body
                outline = corners @ self._probe.xmat[board].reshape(3, 3).T + self._probe.xpos[board]
                targets.append({
                    "label": label,
                    "suggestion_index": suggestion_index,
                    "translation": target_position,
                    "rotation": target_rotation,
                    "joints": joints,
                    "outline": outline,
                })
            self._calibration_route_cache = targets
        target = self._calibration_route_cache[index]
        return (
            target["joints"].copy(),
            target["translation"].copy(),
            target["rotation"].copy(),
        )

    def _proposed_board_locked(self):
        if (not self._calibration_board_attached or self._calibration_route_index is None
                or self._calibration_status not in ("candidate", "moving", "ready_to_capture", "detection_failed")):
            return None
        return self._calibration_route_cache[self._calibration_route_index]["outline"]

    def _board_pixels_locked(self):
        """Project the proposed board into the nominal D435 image coordinates."""
        outline = self._proposed_board_locked()
        if outline is None:
            return None
        camera = self._sensor_camera_id
        local = (outline - self.data.cam_xpos[camera]) @ self.data.cam_xmat[camera].reshape(3, 3)
        if np.any(local[:, 2] >= 0):
            return None
        width, height = self._sensor_size
        focal = height / (2 * math.tan(math.radians(self._sensor_fovy) / 2))
        pixels = local[:, :2] * [focal, -focal] / -local[:, 2, None] + [width/2, height/2]
        return pixels.round(2).tolist()

    def _paint_board_target_locked(self, image, vertices, *, workspace=False):
        """Paint only on the display copy, never on a detection or capture input."""
        scale = max(1, round(image.shape[1] / 640))
        points = np.rint(vertices).astype(np.int32)
        ready = self._calibration_readiness_locked()["capture_ready"]
        color = (78, 239, 70) if ready else (0, 147, 255)  # BGR
        if not ready:
            tint = image.copy()
            cv2.fillConvexPoly(tint, points, color, cv2.LINE_AA)
            cv2.addWeighted(tint, .32, image, .68, 0, dst=image)
        # The board covers far fewer pixels in the 3D view than in D435 RGB.
        if workspace:
            cv2.polylines(image, [points], True, color, 2 * scale, cv2.LINE_AA)
        else:
            cv2.polylines(image, [points], True, (22, 27, 30), 7 * scale, cv2.LINE_AA)
            cv2.polylines(image, [points], True, color, 4 * scale, cv2.LINE_AA)

    def _calibration_route_metadata_locked(self, index: int) -> dict[str, Any]:
        if not 0 <= index < len(TEACHING_CALIBRATION_ROUTE):
            raise MotionRejected("calibration pose index is outside the route")
        if self._calibration_route_cache is None:
            self._calibration_route_pose_locked(index)
        target = self._calibration_route_cache[index]
        source = target["suggestion_index"]
        return {
            "label": target["label"],
            "fallback": source is not None and source >= CALIBRATION_TARGET,
            "source_suggestion_index": source,
        }

    def _calibration_readiness_locked(self) -> dict[str, bool]:
        """Report whether the selected pose and its virtual RGB image are ready."""
        if self._calibration_route_index is None:
            return {
                "pose_reached": False,
                "sensor_updated": False,
                "already_captured": False,
                "capture_ready": False,
            }
        joints, _, _ = self._calibration_route_pose_locked(self._calibration_route_index)
        actual = self.data.qpos[self._qpos]
        already_captured = any(
            int(sample.get("index", -1)) == self._calibration_route_index
            for sample in self._calibration_samples
        )
        pose_reached = (self._thread is None or self._path is None) and bool(
            float(np.max(np.abs(actual - joints))) <= CALIBRATION_JOINT_TOLERANCE
        )
        sensor_updated = bool(
            self._sensor_qpos is not None
            and self._sensor_rgb is not None and self._calibration_board_attached
            and float(np.max(np.abs(self._sensor_qpos - actual))) < 1e-5
        )
        capture_ready = (pose_reached and sensor_updated and not already_captured
                         and self._calibration_detection.get("ready", False))
        return {
            "pose_reached": pose_reached,
            "sensor_updated": sensor_updated,
            "already_captured": already_captured,
            "capture_ready": capture_ready,
        }

    def _update_calibration_motion_status_locked(self) -> None:
        if self._calibration_home == "returning" and self._path is None:
            error = self.data.qpos[self._qpos] - HOME
            reached = np.max(np.abs(np.arctan2(np.sin(error), np.cos(error)))) < .001
            self._calibration_home = "reached" if reached else "interrupted"
        if self._calibration_status not in ("moving", "ready_to_capture"):
            return
        if self._stopped:
            self._calibration_status = "candidate"
            return
        readiness = self._calibration_readiness_locked()
        if readiness["capture_ready"]:
            self._calibration_status = "ready_to_capture"
        elif readiness["pose_reached"] and readiness["sensor_updated"]:
            # A settled but unusable frame is not a motion still in progress.
            self._calibration_status = "detection_failed"
        elif self._path is None and not readiness["pose_reached"]:
            self._calibration_status = "candidate"

    def _calibration_reference_locked(self) -> np.ndarray:
        if self._calibration_reference_ready:
            return self._calibration_reference_matrix.copy()
        value = np.asarray(self._perception.get("camera_to_base"), dtype=float)
        if value.shape == (4, 4) and np.isfinite(value).all():
            self._calibration_reference_matrix = value.copy()
            self._calibration_reference_ready = True
        return self._calibration_reference_matrix.copy()

    def calibration_state(self) -> dict[str, Any]:
        with self._lock:
            candidate = None
            if self._calibration_route_index is not None:
                joints, position, rotation = self._calibration_route_pose_locked(
                    self._calibration_route_index
                )
                candidate = {
                    "index": self._calibration_route_index,
                    "number": self._calibration_route_index + 1,
                    "joints_deg": np.degrees(joints).tolist(),
                    **self._calibration_route_metadata_locked(self._calibration_route_index),
                    "tcp_position_m": position.tolist(),
                    "tcp_quaternion_wxyz": _matrix_to_quaternion(rotation).tolist(),
                    "outline": self._board_pixels_locked(),
                }
            estimate = self._calibration_estimate
            source = self._calibration_source if self._perception_enabled else "reference"
            reference = self._calibration_reference_locked() if source == "reference" else None
            return {
                "mode": "virtual",
                "target_preview": True,
                "status": self._calibration_status,
                "home": self._calibration_home,
                "board": {
                    "attached": self._calibration_board_attached,
                    "name": self._calibration_board_name,
                    "corners": self._calibration_board_corners,
                    "dictionary": "DICT_5X5_1000",
                    "square_length_mm": 35.0,
                    "marker_length_mm": 26.0,
                    "detector": "OpenCV ArUco/ChArUco",
                    "minimum_corners": VIRTUAL_CHARUCO_MIN_CORNERS,
                    "pose": "fixed to the gripper base",
                },
                "route": {
                    "current": self._calibration_route_index,
                    "total": len(TEACHING_CALIBRATION_ROUTE),
                    "minimum": CALIBRATION_MINIMUM,
                    "target": CALIBRATION_TARGET,
                    "skipped": sorted(self._calibration_skipped),
                    "exhausted": self._calibration_route_index is None and bool(self._calibration_skipped),
                    "candidate": candidate,
                },
                "readiness": self._calibration_readiness_locked(),
                "detection": dict(self._calibration_detection),
                "samples": list(self._calibration_samples),
                "reference": self._calibration_transform_summary(reference),
                "estimate": self._calibration_transform_summary(estimate),
                "validation": self._calibration_validation,
                "active_source": source,
            }

    def calibration_reset(self) -> dict[str, Any]:
        with self._lock:
            self._calibration_home = None
            self._set_charuco_visibility(True)
            self._calibration_route_index = None
            self._calibration_skipped.clear()
            self._calibration_samples = []
            self._calibration_points.clear()
            self._calibration_images.clear()
            self._calibration_status = "ready"
            self._calibration_estimate = None
            self._calibration_validation = None
            self._calibration_active_matrix = None
            self._calibration_source = "none"
            self._scene_changed()
            self.go_home()
        return self.calibration_state()

    def calibration_next(self, *, skip: bool = False) -> dict[str, Any]:
        with self._lock:
            collected = {sample["index"] for sample in self._calibration_samples}
            if len(collected) >= CALIBRATION_TARGET:
                raise MotionRejected("Target reached. Compute the calibration or reset the exercise.")
            self._check_calibration_return_locked()
            if self._path is not None and self._thread is not None:
                raise MotionRejected("Wait for the arm to stop before changing pose.")
            current = self._calibration_route_index
            if skip and (current is None or current in collected):
                raise MotionRejected("Select an uncaptured pose to skip.")
            self._set_charuco_visibility(True)
            # Never wrap automatically. A new pass revisits only skipped views.
            if current is None:
                self._calibration_skipped.clear()
            elif current not in collected:
                self._calibration_skipped.add(current)
            index = next((i for i in range(len(TEACHING_CALIBRATION_ROUTE))
                          if i not in collected and i not in self._calibration_skipped), None)
            if index is not None:
                self._calibration_route_pose_locked(index)
            self._calibration_route_index = index
            self._calibration_status = "candidate" if index is not None else "route_exhausted"
            self._calibration_home = None
        return self.calibration_state()

    def calibration_move(self) -> dict[str, Any]:
        with self._lock:
            self._check_calibration_return_locked()
            if self._calibration_route_index is None:
                raise MotionRejected("show a calibration pose before moving")
            if any(s["index"] == self._calibration_route_index for s in self._calibration_samples):
                raise MotionRejected("That pose was already captured.")
            joints, _, _ = self._calibration_route_pose_locked(self._calibration_route_index)
        self.set_joint_targets(joints)
        with self._lock:
            self._calibration_status = "moving"
            # Handle a pose that is already at the requested target without
            # waiting for a background-loop tick before enabling capture.
            self._update_calibration_motion_status_locked()
        return self.calibration_state()

    def _check_calibration_return_locked(self):
        if self._calibration_home == "returning":
            raise MotionRejected("Wait until the arm reaches Home.")
        if self._calibration_home in ("blocked", "interrupted"):
            raise MotionRejected("Check the workspace, then use Return home before continuing.")

    def calibration_capture(self, *, return_home: bool = False) -> dict[str, Any]:
        if not isinstance(return_home, bool):
            raise MotionRejected("return_home must be true or false")
        with self._lock:
            self._check_calibration_return_locked()
            if not self._calibration_board_attached:
                raise MotionRejected("open Calibration to attach the board")
            if self._calibration_route_index is None:
                raise MotionRejected("show a calibration pose before capturing")
            if any(
                int(sample.get("index", -1)) == self._calibration_route_index
                for sample in self._calibration_samples
            ):
                raise MotionRejected(
                    "this calibration pose was already captured; show the next pose"
                )
            joints, _, _ = self._calibration_route_pose_locked(self._calibration_route_index)
            actual = self.data.qpos[self._qpos].copy()
            if float(np.max(np.abs(actual - joints))) > CALIBRATION_JOINT_TOLERANCE:
                raise MotionRejected("wait until the robot reaches the displayed calibration pose")
            if self._thread is not None:
                readiness = self._calibration_readiness_locked()
                if not readiness["pose_reached"] or not readiness["sensor_updated"]:
                    raise MotionRejected("wait for the arm to settle and the D435 image to update")
            if self._sensor_rgb is None:
                # Unit tests and headless API clients may use an unstarted
                # simulator. In the live browser the render loop already
                # supplies this image continuously.
                self._sensor_last_render_at = 0.0
                self._render_locked()
            elif self._thread is None:
                # Refresh the image after a test/client directly changes the
                # model state. A live simulator refreshes it on its render
                # thread, because OpenGL contexts must remain thread-local.
                self._sensor_last_render_at = 0.0
                self._render_locked()
            elif self._sensor_qpos is None or float(
                np.max(np.abs(self._sensor_qpos - actual))
            ) > CALIBRATION_SENSOR_TOLERANCE:
                raise MotionRejected("wait for the D435 image to update at this pose")
            if self._sensor_rgb is None:
                raise MotionRejected("wait for the virtual D435 image before capturing")
            try:
                observation = self._detect_charuco_board_locked(self._sensor_rgb)
            except (MotionRejected, cv2.error) as error:
                self._calibration_status = "detection_failed"
                self._sensor_last_render_at = 0.0
                self._sensor_qpos = None
                raise MotionRejected("Board detection failed. No observation saved. Select Skip pose to continue.") from error
            observed_matrix = np.asarray(observation["camera_board_matrix"], dtype=float)
            tcp_position, tcp_rotation = self._tcp_pose_locked()
            base_to_tcp = np.eye(4)
            base_to_tcp[:3, :3] = tcp_rotation
            base_to_tcp[:3, 3] = tcp_position
            sample_number = len(self._calibration_samples)
            sample = {
                "index": self._calibration_route_index,
                "number": sample_number + 1,
                "markers": observation["markers"],
                "corners": observation["corners"],
                "reprojection_error_px": observation["reprojection_error_px"],
                "joints_deg": np.degrees(actual).round(3).tolist(),
                "tcp_position_m": tcp_position.round(6).tolist(),
                "camera_board_translation_m": observed_matrix[:3, 3].round(6).tolist(),
                "camera_board_matrix": observed_matrix.tolist(),
                "accepted": True,
            }
            self._calibration_samples.append(sample)
            # Use all matched corners in a single camera fit. Each board pose
            # is measured by the robot, independently of the camera reference.
            mount = base_to_tcp @ self._calibration_ee_to_board
            base_points = observation["board_points"] @ mount[:3, :3].T + mount[:3, 3]
            self._calibration_points.append((base_points, observation["image_points"]))
            self._calibration_intrinsics = dict(self._perception["intrinsics"])
            self._calibration_images.append(self._calibration_overlay_frame or self._sensor_frames["rgb"])
            self._calibration_estimate = self._calibration_validation = None
            self._calibration_status = "captured"
            if return_home or len(self._calibration_samples) >= CALIBRATION_TARGET:
                self._finish_collection_locked()
        return self.calibration_state()

    def _finish_collection_locked(self):
        """Return through the normal protected motion path, keeping all samples."""
        if self._stopped:
            self._calibration_home = "interrupted"
            return
        try:
            self.go_home()
            self._calibration_home = "returning"
            self._update_calibration_motion_status_locked()
        except MotionRejected:
            self._calibration_home = "blocked"

    def _detect_charuco_features(self, rgb: np.ndarray) -> dict[str, Any]:
        """Detect marker outlines and refined ChArUco corners in an RGB image."""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        # Map resized pixel centres back to the original sensor grid.
        scale = VIRTUAL_CHARUCO_DETECTION_SCALE
        detection_gray = cv2.resize(
            gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC
        )
        charuco_corners, charuco_ids, marker_corners, marker_ids = self._charuco_detector.detectBoard(
            detection_gray
        )
        if charuco_corners is not None:
            charuco_corners = (charuco_corners + 0.5) / float(scale) - 0.5
        if marker_corners is not None:
            marker_corners = [corners / float(scale) for corners in marker_corners]
        return {
            "charuco_corners": charuco_corners,
            "charuco_ids": charuco_ids,
            "marker_corners": marker_corners or [],
            "marker_ids": marker_ids,
        }

    def _detect_charuco_board_locked(self, rgb: np.ndarray) -> dict[str, Any]:
        """Detect the rendered ChArUco board and estimate camera_T_board."""
        features = self._detect_charuco_features(rgb)
        charuco_corners = features["charuco_corners"]
        charuco_ids = features["charuco_ids"]
        marker_ids = features["marker_ids"]
        marker_count = 0 if marker_ids is None else int(len(marker_ids))
        corner_count = 0 if charuco_ids is None else int(len(charuco_ids))
        if charuco_ids is None or corner_count < VIRTUAL_CHARUCO_MIN_CORNERS:
            raise MotionRejected(
                f"ChArUco board not detected reliably ({corner_count} corners, {marker_count} markers)"
            )

        object_points, image_points = self._charuco_board.matchImagePoints(
            charuco_corners, charuco_ids
        )
        height, width = rgb.shape[:2]
        fy = height / (2.0 * math.tan(math.radians(self._sensor_fovy) / 2.0))
        fx = fy
        camera_matrix = np.array(
            [[fx, 0.0, (width - 1.0) / 2.0],
             [0.0, fy, (height - 1.0) / 2.0],
             [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        distortion = np.zeros((5, 1), dtype=np.float64)
        # The normal views use the same iterative solve as the physical
        # tracker. For the four-corner planar edge view, iterative PnP is more
        # stable here than IPPE because the rendered points are nearly
        # collinear in the image.
        pnp_flag = cv2.SOLVEPNP_ITERATIVE
        solved, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            camera_matrix,
            distortion,
            flags=pnp_flag,
        )
        if not solved:
            raise MotionRejected("OpenCV could not estimate the ChArUco board pose")
        rotation, _ = cv2.Rodrigues(rvec)
        projected, _ = cv2.projectPoints(
            object_points, rvec, tvec, camera_matrix, distortion
        )
        error = np.linalg.norm(
            projected.reshape(-1, 2) - image_points.reshape(-1, 2), axis=1
        )
        camera_to_board = np.eye(4)
        camera_to_board[:3, :3] = rotation
        camera_to_board[:3, 3] = tvec.reshape(3)
        return {
            "markers": marker_count,
            "corners": corner_count,
            "reprojection_error_px": round(float(np.mean(error)), 3),
            "camera_board_matrix": camera_to_board.tolist(),
            "board_points": object_points.reshape(-1, 3),
            "image_points": image_points.reshape(-1, 2),
        }

    def calibration_compute(self) -> dict[str, Any]:
        with self._lock:
            if len(self._calibration_samples) < CALIBRATION_MINIMUM:
                raise MotionRejected(f"capture at least {CALIBRATION_MINIMUM} accepted poses before computing")
            world, pixels = (np.concatenate(group) for group in zip(*self._calibration_points))
            k = self._calibration_intrinsics
            camera = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1.]])
            solved, rvec, translation = cv2.solvePnP(world, pixels, camera, None)
            if not solved:
                raise MotionRejected("could not fit the camera; collect more varied poses")
            estimate = np.eye(4)
            estimate[:3, :3] = cv2.Rodrigues(rvec)[0].T
            estimate[:3, 3] = -estimate[:3, :3] @ translation.ravel()
            self._calibration_estimate = estimate
            if (self._calibration_home is None
                    and self._calibration_board_attached and self._path is None):
                self._finish_collection_locked()
            self._calibration_status = "computed"
            self._calibration_validation = None
        return self.calibration_state()

    def calibration_validate(self) -> dict[str, Any]:
        with self._lock:
            if self._calibration_estimate is None:
                raise MotionRejected("compute a calibration estimate first")
            reference = self._calibration_reference_locked()
            delta = self._calibration_estimate[:3, 3] - reference[:3, 3]
            translation_mm = float(np.linalg.norm(delta) * 1000.0)
            relative = self._calibration_estimate[:3, :3] @ reference[:3, :3].T
            rotation_deg = math.degrees(math.acos(float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))))
            accepted = translation_mm < 2.0 and rotation_deg < 0.5
            self._calibration_validation = {
                "method": "simulation_reference",
                "translation_error_mm": round(translation_mm, 3),
                "rotation_error_deg": round(rotation_deg, 4),
                "accepted": accepted,
            }
            self._calibration_status = "validated" if accepted else "validation_failed"
        return self.calibration_state()

    def calibration_apply(self) -> dict[str, Any]:
        with self._lock:
            if self._calibration_estimate is None or not (self._calibration_validation or {}).get("accepted"):
                raise MotionRejected("validate the computed calibration before applying it")
            self._calibration_active_matrix = self._calibration_estimate.copy()
            self._calibration_source = "student"
            self._scene_changed()
            self._calibration_status = "applied"
        return self.calibration_state()

    def calibration_restore(self) -> dict[str, Any]:
        with self._lock:
            self._calibration_active_matrix = None
            self._calibration_source = "reference"
            self._scene_changed()
            self._calibration_status = "reference_restored"
        return self.calibration_state()

    def calibration_start(self) -> dict[str, Any]:
        with self._lock:
            self._set_charuco_visibility(True)
            self._sensor_last_render_at = 0.0
        return self.calibration_state()

    def calibration_leave(self):
        with self._lock:
            self._set_charuco_visibility(False)
            return self.calibration_state()

    def calibration_image(self, index):
        with self._lock:
            if not 0 <= index < len(self._calibration_images):
                raise KeyError(index)
            return self._calibration_images[index]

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
                "at_home": bool(np.max(np.abs(self._nearest_joint_targets_locked(q, HOME) - q)) < .001),
                "joint_targets": self._goal.tolist(),
                "controller_targets": self._target.tolist(),
                "joint_velocities": self._joint_velocity.tolist(),
                "motion_active": self._path is not None or abs(self._gripper_target-self._gripper_reference) > 1e-9,
                "motion_label": self._motion_label,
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
                    "enabled": self._object_enabled,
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
                "full_scale_speed_estimate_mps": self._full_scale_speed_estimate_locked(),
                "tcp_speed_mps": self._tcp_speed_mps,
                "envelope_limit_mps": self._envelope_limit_mps,
                "mode": self._mode,
                "mode_title": SIMULATION_MODES[self._mode]["title"],
                "mode_description": SIMULATION_MODES[self._mode]["description"],
                "perception_enabled": self._perception_enabled,
                "scene_revision": self._scene_revision,
                "grasp_revision": self._grasp_revision,
                "vision_preview_id": self._vision_preview.get("id") if self._vision_preview else None,
                "camera_distance": self._camera_distance,
                "workspace_camera": {
                    "lookat": self._camera_lookat.tolist(),
                    "azimuth": self._camera_azimuth,
                    "elevation": self._camera_elevation,
                    "distance": self._camera_distance,
                },
                "perception_camera": {
                    "model": "Intel RealSense D435",
                    "frame": "camera_link",
                    "position": self._camera_link_position.tolist(),
                    "quaternion_wxyz": self._camera_link_quaternion.tolist(),
                    "calibration_file": str(self._calibration_path) if self._calibration_path is not None else None,
                    "calibration_loaded": self._calibration_loaded,
                },
                "calibration": self.calibration_state(),
                "frame_ready": bool(self._workspace_frames),
                "frame_error": self._frame_error,
                "sensor_ready": bool(self._perception.get("ready")),
                "sensor_error": self._sensor_error,
                "error": self._last_error,
            }

    def frame(self, *, base_axes: bool = False, show_camera: bool = False, lab: bool = False,
              preview: str = "") -> bytes | None:
        with self._lock:
            view = "lab" if lab else preview
            key = (self._perception_enabled and show_camera, view if self._perception_enabled else "", base_axes)
            self._workspace_requests[key] = time.monotonic() + 1.0
            # While the axes frame is being drawn, keep the same camera view.
            frame = self._workspace_frames.get(key) or self._workspace_frames.get((*key[:2], False))
            return frame or self._workspace_frames.get((False, "", False))

    def detection_frame(self):
        """Pair the unmarked image with its own detection, even during motion."""
        with self._lock:
            return self._sensor_frames["rgb"], self.perception()

    def sensor_frame(self, view: str) -> bytes | None:
        name = str(view).lower()
        if name not in SENSOR_VIEWS:
            raise MotionRejected(f"unknown sensor view: {view}")
        with self._lock:
            if not self._perception_enabled:
                return None
            return self._sensor_frames[name]

    def calibration_display_frame(self, *, markers=False) -> bytes | None:
        """Composite the live cue after detection, separate from the archived sample."""
        with self._lock:
            if not self._perception_enabled:
                return None
            vertices = self._board_pixels_locked()
            if vertices is None or self._sensor_rgb is None:
                return self._calibration_overlay_frame if markers else self._sensor_frames["rgb"]
            if markers and self._calibration_markers_bgr is not None:
                image = self._calibration_markers_bgr.copy()
            else:
                image = cv2.cvtColor(self._sensor_rgb, cv2.COLOR_RGB2BGR)
            ratio = np.array([image.shape[1], image.shape[0]]) / self._sensor_size
            self._paint_board_target_locked(image, np.asarray(vertices) * ratio)
        return self._encode_image(image, ".jpg", 90)

    def _scene_changed(self):
        self._scene_revision += 1
        self._lab_preview = None
        self._vision_preview = None
        self._vision_framing = None
        self._sensor_last_render_at = 0.0

    def vision_snapshot(self, *, require_object=False):
        """One coherent RGB, depth and calibration sample from the render thread."""
        with self._lock:
            if require_object and self._calibration_source == "none":
                raise MotionRejected("Camera calibration is required to calculate robot coordinates.")
            if not self._perception_enabled or self._sensor_revision != self._scene_revision:
                raise MotionRejected("Wait for a new D435 image, then try again.")
            if self._sensor_depth is None or not self._perception.get("ready"):
                raise MotionRejected("Camera unavailable. Wait for the next frame.")
            if require_object:
                if self._calibration_board_attached or not self._object_enabled:
                    raise MotionRejected("Leave Calibration and activate the object in Vision.")
                if not self._perception.get("detected"):
                    raise MotionRejected("Object not detected. Check the mask or try Random pose.")
            depth = self._sensor_depth
            valid = np.isfinite(depth) & (depth > 0) & (depth < 5)
            depth_mm = np.where(valid, depth * 1000, 0).round().astype(np.uint16)
            return self.perception(), dict(self._sensor_frames), self._encode_image(depth_mm, ".png")

    def perception(self) -> dict[str, Any]:
        with self._lock:
            result = dict(self._perception)
            # Live reads and frozen snapshots share this boundary. Never return
            # an old transform while the renderer is catching up after a reset.
            if self._perception_enabled:
                result["calibration_source"] = self._calibration_source
                if self._calibration_source == "none" or self._sensor_revision != self._scene_revision:
                    for key in ("base_point_m", "camera_to_base", "grasp_pose"):
                        result.pop(key, None)
                if self._calibration_source != "reference":
                    result.pop("camera_pose", None)
            for key in ("pixel", "intrinsics", "camera_pose", "bounding_box"):
                if key in result:
                    result[key] = dict(result[key])
            for key in ("camera_point_m", "base_point_m", "camera_to_base", "contour"):
                if key in result:
                    result[key] = np.asarray(result[key]).tolist()
            result["config"] = dict(self._perception_config)
            result["mode"] = self._mode
            result["scene_revision"] = self._sensor_revision
            if self._object_enabled and (not self._perception_enabled or self._calibration_source != "none"):
                result["object_center_m"] = self.data.xpos[self._object_body].tolist()
            result["enabled"] = self._perception_enabled
            if not self._perception_enabled:
                result["error"] = "Vision is disabled in S1 mode"
            return result

    def set_perception_config(self, values: Any) -> dict[str, Any]:
        if not isinstance(values, dict):
            raise MotionRejected("perception configuration must be an object")
        if not self._perception_enabled:
            raise MotionRejected("Vision is disabled in S1 mode")
        updated = dict(self._perception_config)
        limits = {
            "h_min": (0, 179),
            "h_max": (0, 179),
            "s_min": (0, 255),
            "v_min": (0, 255),
            "min_area": (1, 100000),
        }
        for key, (minimum, maximum) in limits.items():
            if key not in values:
                continue
            try:
                value = int(values[key])
            except (TypeError, ValueError) as exc:
                raise MotionRejected(f"{key} must be an integer") from exc
            if not minimum <= value <= maximum:
                raise MotionRejected(f"{key} must be between {minimum} and {maximum}")
            updated[key] = value
        if updated["h_min"] > updated["h_max"]:
            raise MotionRejected("h_min cannot be greater than h_max")
        with self._lock:
            self._perception_config = updated
            self._scene_changed()
            self._perception["config"] = dict(updated)
            self._sensor_last_render_at = 0.0
            return self.perception()

    def reset_perception_config(self) -> dict[str, Any]:
        with self._lock:
            self._scene_changed()
            self._perception_config = dict(DEFAULT_PERCEPTION_CONFIG)
            self._perception["config"] = dict(self._perception_config)
            self._sensor_last_render_at = 0.0
            return self.perception()

    def refresh_frame(self) -> None:
        """Render the current mirror state from its owning render thread."""
        with self._lock:
            self._render_disabled = False
            self._render_locked()

    def sync_from_external(
        self,
        joints: Iterable[float],
        gripper: float | None = None,
        *,
        object_grasped: bool | None = None,
        render: bool = True,
    ) -> None:
        """Update the browser render from an external controller state.

        In QP mode mc_rtc owns the robot. This method deliberately updates only
        the read-only visual mirror and never advances physics or sends a
        command back to mc_rtc.
        """
        values = _vector(joints, 7, "external joints")
        with self._lock:
            self.data.qpos[self._qpos] = values
            self.data.qvel[self._dofs] = 0.0
            if gripper is not None:
                self._gripper_reference = float(np.clip(gripper, 0.0, 1.0))
                self._gripper_target = self._gripper_reference
                gripper_position = self._gripper_signs * self._gripper_reference * 0.8
                self.data.qpos[self._gripper_qposes] = gripper_position
                self.data.qvel[self._gripper_dofs] = 0.0
            mujoco.mj_forward(self.model, self.data)
            if self._object_enabled and object_grasped is True and not self._object_grasped:
                tcp_position, tcp_matrix = self._tcp_pose_locked()
                object_position = self.data.xpos[self._object_body].copy()
                object_matrix = self.data.xmat[self._object_body].reshape(3, 3).copy()
                self._grasp_relative_position = tcp_matrix.T @ (object_position - tcp_position)
                # The mc_rtc controller is authoritative for the grasp phase,
                # while this browser model is only a visual mirror. Keep a
                # proximity gate so a delayed status packet cannot teleport
                # the object, but do not apply the mirror's stricter pad-frame
                # geometry test: the mirror TCP and the controller TCP are
                # represented by different kinematic interfaces.
                close_enough = float(np.linalg.norm(object_position - tcp_position)) <= EXTERNAL_GRASP_DISTANCE
                if close_enough:
                    self._grasp_relative_matrix = tcp_matrix.T @ object_matrix
                    self._object_grasped = True
            elif object_grasped is False and self._object_grasped:
                self._place_grasped_object_locked()
                self._object_grasped = False
            if self._object_grasped:
                self._place_grasped_object_locked()
            # _place_grasped_object_locked writes qpos directly. Refresh the
            # derived body transforms before the browser reads the new frame;
            # otherwise the object appears one telemetry packet behind.
            if object_grasped is not None:
                mujoco.mj_forward(self.model, self.data)
            if render:
                self._render_disabled = False
                self._render_locked()

    def reset(self, *, object_pose=None) -> dict[str, Any]:
        with self._lock:
            # Reset restores Home with open jaws without traversing a path.
            # A zone created while the arm was away can now cover that pose.
            restricted = [v for v in self._zone_volumes_locked() if v.limit is None]
            if restricted:
                blocked, _, _ = self._zone_probe.check(HOME, HOME, 0., 0., restricted)
                if blocked is not None:
                    self._hold_locked()
                    self._last_error = f"Home overlaps protection zone: {blocked.name}. Adjust or disable it before resetting."
                    raise MotionRejected(self._last_error)
            self._initialize_home(object_pose)
            self._calibration_home = None
            self._stopped = False
            self._last_error = None
            self._calibration_route_index = None
            # Reset robot and object only. The camera has not moved; keep the
            # measurements, applied calibration and instructor override.
            self._scene_changed()
            if self._calibration_status in {"candidate", "moving", "ready_to_capture", "detection_failed"}:
                self._calibration_status = "ready"
        return self.state()

    def go_home(self) -> dict[str, Any]:
        """Command the configured home posture through the normal motion path."""
        with self._lock:
            result = self.set_joint_targets(HOME, label="Home")
            if self._calibration_home in ("blocked", "interrupted"):
                self._calibration_home = "returning"
                self._update_calibration_motion_status_locked()
                return self.state()
            return result

    def _hold_locked(self):
        self._path = None
        self._target = self.data.qpos[self._qpos].copy()
        self._goal = self._target.copy()
        self._joint_velocity[:] = 0.0
        self._tcp_speed_mps = 0.0
        self._envelope_limit_mps = None
        self._tcp_goal_position, self._tcp_goal_matrix = self._tcp_pose_locked()
        self._gripper_target = self._gripper_reference
        self._stopped = True
        self._last_step_at = None
        self.data.ctrl[:] = 0

    def stop(self) -> dict[str, Any]:
        with self._lock:
            self._hold_locked()
            self._last_error = None
        return self.state()

    def report_rejection(self, message):
        """Retain a rejected manual request for all views of this instance."""
        with self._lock:
            self._last_error = message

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
                self._camera_lookat = self._camera_default_lookat.copy()
                self._camera_azimuth = self._camera_default_azimuth
                self._camera_elevation = self._camera_default_elevation
                self._camera_distance = self._camera_default_distance
            else:
                self._camera_distance = float(np.clip(
                    self._camera_distance + amount,
                    self._camera_min_distance,
                    self._camera_max_distance,
                ))
            self._render_disabled = False
        return self.state()

    def move_camera(
        self,
        *,
        azimuth: float = 0.0,
        elevation: float = 0.0,
        pan_x: float = 0.0,
        pan_y: float = 0.0,
    ) -> dict[str, Any]:
        """Orbit or pan the free workspace camera without moving the D435."""
        values = np.asarray([azimuth, elevation, pan_x, pan_y], dtype=float)
        if not np.all(np.isfinite(values)):
            raise MotionRejected("camera movement values must be finite")
        with self._lock:
            self._camera_azimuth = float((self._camera_azimuth + values[0]) % 360.0)
            self._camera_elevation = float(
                np.clip(self._camera_elevation + values[1], -85.0, 85.0)
            )
            angle = math.radians(self._camera_azimuth)
            screen_right = np.array([math.cos(angle), math.sin(angle), 0.0])
            self._camera_lookat += screen_right * values[2]
            self._camera_lookat[2] = float(
                np.clip(self._camera_lookat[2] + values[3], -0.10, 1.50)
            )
            self._render_disabled = False
        return self.state()

    def set_gripper(self, target: float, *, label="Gripper") -> dict[str, Any]:
        with self._lock:
            closure = self._checked_closure_locked(float(target))
            restricted = [v for v in self._zone_volumes_locked() if v.limit is None]
            blocked = self._pending_zone_hit_locked(restricted, closure)
            if blocked is not None:
                self._last_error = self._blocked_reason(blocked)
                raise MotionRejected(self._last_error)
            self._gripper_target = closure
            self._motion_label = label
            self._last_error = None
            self._stopped = False
        return self.state()

    def _set_object_enabled_locked(self, enabled: bool) -> None:
        if enabled == self._object_enabled:
            return
        if enabled:
            pose = self._supported_pose_locked(self._inactive_object_pose)
            self._check_object_pose_locked(pose)
            self.data.qpos[self._object_qpos:self._object_qpos+7] = pose
        if not enabled:
            self._inactive_object_pose = self.data.qpos[
                self._object_qpos : self._object_qpos + 7
            ].copy()
        self._object_enabled = enabled
        self._sync_surfaces_locked()
        self._scene_changed()
        self._object_grasped = False
        self.model.geom_rgba[self._object_geoms, 3] = self._object_geom_alpha if enabled else 0
        self.model.site_rgba[self._object_sites, 3] = self._object_site_alpha if enabled else 0
        self.model.geom_contype[self._object_geoms] = self._object_contype if enabled else 0
        self.model.geom_conaffinity[self._object_geoms] = self._object_conaffinity if enabled else 0
        self.data.qvel[self._object_dof : self._object_dof + 6] = 0.0
        self._sensor_last_render_at = 0.0
        if self._perception_enabled:
            self._sensor_frames = {view: None for view in SENSOR_VIEWS}
            self._perception = {
                "ready": False,
                "detected": False,
                "error": "sensor frame is not ready",
                "config": dict(self._perception_config),
            }

    def set_object_enabled(self, enabled: bool) -> dict[str, Any]:
        if not isinstance(enabled, bool):
            raise MotionRejected("object enabled must be true or false")
        with self._lock:
            self._set_object_enabled_locked(enabled)
            mujoco.mj_forward(self.model, self.data)
            return self.state()

    def set_object_pose(
        self,
        position: Iterable[float],
        quaternion: Iterable[float],
        *,
        on_surface: bool = False,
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
            if not self._object_enabled:
                raise MotionRejected("activate the teaching object before moving it")
            if self._object_grasped:
                raise MotionRejected("open the gripper before moving the object manually")
            pose = np.r_[target_position, target_quaternion]
            if on_surface:
                pose = self._supported_pose_locked(pose)
            else:
                self._check_object_zones_locked(pose)
            self._check_object_pose_locked(pose)
            self.data.qpos[self._object_qpos : self._object_qpos + 7] = pose
            self._scene_changed()
            self.data.qvel[self._object_dof : self._object_dof + 6] = 0.0
            mujoco.mj_forward(self.model, self.data)
        return self.state()

    def reset_object(self) -> dict[str, Any]:
        with self._lock:
            if not self._object_enabled:
                raise MotionRejected("activate the teaching object before restoring its pose")
            pose = self._supported_pose_locked(self._object_default_qpos)
            self._check_object_pose_locked(pose)
            self._object_grasped = False
            self.data.qpos[
                self._object_qpos : self._object_qpos + 7
            ] = pose
            self._scene_changed()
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

    def set_joint_targets(self, joints: Iterable[float], *, label="Joint target") -> dict[str, Any]:
        target = _vector(joints, 7, "joints")
        with self._lock:
            target = self._clamp_joints(target)
            current = self.data.qpos[self._qpos].copy()
            target = self._nearest_joint_targets_locked(current, target)
            count = max(2, math.ceil(np.max(np.abs(target-current)) / 0.015))
            self._install_path_locked(np.linspace(current, target, count+1), label)
            self._tcp_goal_position, self._tcp_goal_matrix = self._probe_pose(target)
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
        label="Cartesian target",
        bezier_controls=None,
        minimum_duration=0.0,
    ) -> dict[str, Any]:
        desired_position = _vector(position, 3, "position")
        desired_matrix = matrix
        if quaternion is not None:
            desired_matrix = _quaternion_to_matrix(_vector(quaternion, 4, "quaternion"))
        with self._lock:
            if desired_matrix is None:
                desired_matrix = self._tcp_goal_matrix.copy()
            controls = [] if bezier_controls is None else [_vector(p, 3, "Bezier control") for p in bezier_controls]
            if controls and len(controls) != 2:
                raise MotionRejected("a Cartesian Bezier curve requires two control points")
            if not controls:
                self._reject_zones([self._tcp_pose_locked()[0], desired_position])
            try:
                joints, fractions = self._cartesian_path_locked(
                    self.data.qpos[self._qpos].copy(), desired_position, desired_matrix, controls)
            except MotionRejected as exc:
                self._last_error = str(exc)
                raise
            self._install_path_locked(joints, label, minimum_duration, fractions)
            self._tcp_goal_position = desired_position.copy()
            self._tcp_goal_matrix = desired_matrix.copy()
        return self.state()

    def _cartesian_path_locked(self, seed, desired_position, desired_matrix, controls=()):
        """Use the same IK path for a non-moving S2 preview and execution."""
        start, rotation = self._probe_pose(seed)
        q0, q1 = _matrix_to_quaternion(rotation), _matrix_to_quaternion(desired_matrix)
        length = sum(np.linalg.norm(d) for d in np.diff([start, *controls, desired_position], axis=0))
        angle = 2*math.acos(min(1.0, abs(float(q0 @ q1))))
        if length > 5.0:
            raise MotionRejected("Cartesian path exceeds the teaching workspace")
        count = max(2, math.ceil(length/0.006), math.ceil(angle/0.035))
        joints = [seed]
        fractions = [0.]

        def pose(f):
            position = ((1-f)*start + f*desired_position if not controls else
                        (1-f)**3*start + 3*(1-f)**2*f*controls[0] +
                        3*(1-f)*f*f*controls[1] + f**3*desired_position)
            return position, _quaternion_to_matrix(_slerp_quaternion(q0, q1, f))

        def append(a, b, depth=0):
            p, r = pose(b)
            q = self._solve_ik_locked(p, r, seed=joints[-1])
            mid = (a+b)/2
            wanted_p, wanted_r = pose(mid)
            actual_p, actual_r = self._probe_pose((q+joints[-1])/2)
            if (np.max(np.abs(q-joints[-1])) > 0.025 or np.linalg.norm(actual_p-wanted_p) > .0004
                    or np.trace(wanted_r @ actual_r.T) < 1+2*math.cos(.002)):
                if depth == 8:
                    raise MotionRejected("Cartesian path cannot be followed continuously")
                append(a, mid, depth+1)
                append(mid, b, depth+1)
            else:
                joints.append(q)
                fractions.append(b)

        for i in range(count):
            append(i/count, (i+1)/count)
        return joints, fractions

    def motion_time_remaining(self) -> float:
        """Estimate settling time using the same speed limits as the servo."""
        with self._lock:
            path = self._path
            if path is not None and self._schedule_key != self._timing_key():
                self._retime_locked(path)
            joint_time = path.times[-1] - path.clock if path is not None else 0
            gripper_time = abs(self._gripper_target - self._gripper_reference) / self._gripper_speed
            return max(float(joint_time), gripper_time)

    def _full_scale_speed_estimate_locked(self) -> float:
        """Instantaneous linear speed bound from the servo joint limits at this pose."""
        jacobian = np.zeros((3, self.model.nv))
        mujoco.mj_jacBody(self.model, self.data, jacobian, None, self._tcp_body)
        # A linear Jacobian maps the joint-rate box to a convex set. The
        # maximum velocity norm occurs at one of its mapped corners.
        velocities = self._full_speed_joint_corners @ jacobian[:, self._dofs].T
        return float(np.max(np.linalg.norm(velocities, axis=1)))

    def execute_action(self, action: dict[str, Any]) -> dict[str, Any]:
        # A saved arm action may also include finger closure. Validate both
        # before installing either target, and keep the servo out until done.
        with self._lock:
            return self._execute_action_locked(action)

    def _execute_action_locked(self, action: dict[str, Any]) -> dict[str, Any]:
        label = action.get("name") or "Action"
        if action.get("type") == "gripper":
            return self.set_gripper(action["gripper"], label=label)
        previous = self._gripper_target
        if "gripper" in action:
            self._gripper_target = self._checked_closure_locked(float(action["gripper"]))
        try:
            return self._execute_arm_action_locked(action, label)
        except Exception:
            # A rejected combined action must not move the fingers either.
            self._gripper_target = previous
            raise

    def _execute_arm_action_locked(self, action, label):
        if action.get("type") == "joint":
            return self.set_joint_targets(action["joints"], label=label)
        if action.get("type") == "cartesian":
            return self.set_cartesian_target(
                action["position"], action.get("quaternion"), label=label,
                bezier_controls=action.get("bezier_controls"),
                minimum_duration=float(action.get("duration", 2)) if action.get("smooth") else 0,
            )
        raise MotionRejected("unknown action type")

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

    def _nearest_joint_targets_locked(self, current: np.ndarray, target: np.ndarray) -> np.ndarray:
        """Use the same shortest turn for planning and execution on continuous joints."""
        result = target.copy()
        for index, joint_id in enumerate(self._joint_ids):
            if not self.model.jnt_limited[joint_id]:
                delta = target[index] - current[index]
                if abs(delta) > math.pi:
                    result[index] = current[index] + math.atan2(math.sin(delta), math.cos(delta))
        return result

    def _solve_ik_locked(self, position, rotation, *, seed=None):
        # Rotation-vector error in the same world frame as mj_jacBody.
        # Unlike the skew part of a matrix, its norm is pi at a half-turn.
        q = self.data.qpos[self._qpos].copy() if seed is None else seed.copy()
        jac_pos = np.zeros((3, self.model.nv))
        jac_rot = np.zeros_like(jac_pos)
        for _ in range(120):
            actual_p, actual_r = self._probe_pose(q)
            quat = _matrix_to_quaternion(rotation @ actual_r.T)
            if quat[0] < 0:
                quat = -quat
            sine = np.linalg.norm(quat[1:])
            rot_error = quat[1:] * (2*math.atan2(sine, quat[0]) / sine if sine > 1e-12 else 2.0)
            pos_error = position - actual_p
            if np.linalg.norm(pos_error) < 0.00008 and np.linalg.norm(rot_error) < 0.0005:
                return self._clamp_joints(q)
            mujoco.mj_comPos(self.model, self._probe)
            mujoco.mj_jacBody(self.model, self._probe, jac_pos, jac_rot, self._tcp_body)
            jac = np.vstack((jac_pos[:, self._dofs], jac_rot[:, self._dofs]))
            step = jac.T @ np.linalg.solve(jac @ jac.T + 0.025**2*np.eye(6),
                                           np.r_[pos_error, rot_error])
            q += np.clip(step, -0.12, 0.12)
            for i, joint in enumerate(self._joint_ids):
                if self.model.jnt_limited[joint]:
                    q[i] = np.clip(q[i], *self.model.jnt_range[joint])
        raise MotionRejected("Cartesian path is unreachable at the requested position or orientation")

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


def _rpy_to_matrix(rpy: np.ndarray) -> np.ndarray:
    """Return the same XYZ roll-pitch-yaw rotation used by mc_rtc."""
    quaternion = np.empty(4)
    mujoco.mju_euler2Quat(quaternion, np.asarray(rpy, dtype=float), "xyz")
    return _quaternion_to_matrix(quaternion)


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
