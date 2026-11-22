#!/usr/bin/env python3
"""
Simulated D435 camera in MuJoCo → detection → /target_cartesian

Loads the Kinova MuJoCo model, syncs joint state from mc_mujoco via
/joint_states, renders RGB + depth from the virtual D435 camera, detects
the target object, back-projects to world frame, and publishes the 3D
position to /target_cartesian for the mc_rtc GoToCartesian state.

Detection modes (auto-selected):
  - YOLO  : used when ultralytics is available (real objects, COCO classes)
  - color : fallback — detects the red simulation target box by HSV mask

Run with BOTH environments sourced:
  source ~/devel/install/setup.bash
  source ~/uros2_ws/activate_uros2_ws.sh
  python3 mujoco_camera_yolo.py [--show] [--class bottle] [--hz 10]
"""
import argparse
import sys

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState

try:
    import mujoco
except ImportError:
    sys.exit("mujoco Python package not found — run: pip install mujoco")

# ── paths ────────────────────────────────────────────────────────────────────
XML_PATH   = "/home/saif/devel/install/share/mc_mujoco/kinova_default/xml/gen3_7dof_mujoco.xml"
YOLO_MODEL = "/home/saif/devel/perception_pipeline/models/yolov8s.pt"

# ── camera render resolution (must match XML fovy geometry) ──────────────────
WIDTH, HEIGHT = 640, 480

# joints to sync from /joint_states
KINOVA_JOINTS = [
    "joint_1", "joint_2", "joint_3", "joint_4",
    "joint_5", "joint_6", "joint_7",
]
ROBOTIQ_JOINTS = [
    "robotiq_85_left_knuckle_joint",  "robotiq_85_left_finger_tip_joint",
    "robotiq_85_right_knuckle_joint", "robotiq_85_right_finger_tip_joint",
    "robotiq_85_left_inner_knuckle_joint", "robotiq_85_right_inner_knuckle_joint",
]


class MujocoYoloNode(Node):
    def __init__(self, show: bool, target_class: str, hz: float):
        super().__init__("mujoco_camera_yolo")
        self.show = show
        self.target_class = target_class

        # ── MuJoCo model ─────────────────────────────────────────────────────
        self.model = mujoco.MjModel.from_xml_path(XML_PATH)
        self.data  = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        self.renderer = mujoco.Renderer(self.model, HEIGHT, WIDTH)

        self.cam_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_CAMERA, "d435")
        if self.cam_id < 0:
            self.get_logger().error("Camera 'd435' not found in XML — did you add it?")
            raise RuntimeError("d435 camera missing")

        # ── camera intrinsics ─────────────────────────────────────────────────
        fovy_rad   = np.deg2rad(self.model.cam_fovy[self.cam_id])
        self.fy    = (HEIGHT / 2.0) / np.tan(fovy_rad / 2.0)
        self.fx    = self.fy          # MuJoCo assumes square pixels
        self.cx    = WIDTH  / 2.0
        self.cy    = HEIGHT / 2.0

        # ── joint → qpos address map ──────────────────────────────────────────
        self._qpos_addr: dict[str, int] = {}
        for name in KINOVA_JOINTS + ROBOTIQ_JOINTS:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if jid >= 0:
                self._qpos_addr[name] = self.model.jnt_qposadr[jid]

        # ── YOLO (optional) ───────────────────────────────────────────────────
        self.yolo = None
        try:
            from ultralytics import YOLO
            self.yolo = YOLO(YOLO_MODEL)
            self.get_logger().info(f"YOLO loaded — detecting class '{target_class}'")
        except Exception:
            self.get_logger().info(
                "ultralytics not available — using red-colour detection (simulation mode)")

        # ── ROS2 ──────────────────────────────────────────────────────────────
        self.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)
        self._pub = self.create_publisher(Point, "/target_cartesian", 10)
        self.create_timer(1.0 / hz, self._detect_and_publish)

        self.get_logger().info(
            f"MuJoCo camera node ready  ({WIDTH}×{HEIGHT}, fovy={np.rad2deg(fovy_rad):.1f}°)")

    # ── joint state sync ──────────────────────────────────────────────────────
    def _on_joint_state(self, msg: JointState):
        updated = False
        for name, pos in zip(msg.name, msg.position):
            if name in self._qpos_addr:
                self.data.qpos[self._qpos_addr[name]] = pos
                updated = True
        if updated:
            mujoco.mj_forward(self.model, self.data)

    # ── rendering ─────────────────────────────────────────────────────────────
    def _render(self):
        self.renderer.update_scene(self.data, camera="d435")
        rgb = self.renderer.render().copy()          # uint8 HxWx3

        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(self.data, camera="d435")
        depth = self.renderer.render().copy()        # float32 HxW, metres
        self.renderer.disable_depth_rendering()

        return rgb, depth

    # ── back-projection ───────────────────────────────────────────────────────
    def _pixel_to_world(self, u: int, v: int, depth_m: float) -> np.ndarray:
        # Camera frame (MuJoCo): X=right, Y=up, -Z=forward
        x_cam =  (u - self.cx) * depth_m / self.fx
        y_cam = -(v - self.cy) * depth_m / self.fy   # image Y flipped vs camera Y
        z_cam = -depth_m                               # looking along -Z

        cam_pos = self.data.cam_xpos[self.cam_id].copy()
        cam_rot = self.data.cam_xmat[self.cam_id].reshape(3, 3).copy()
        return cam_pos + cam_rot @ np.array([x_cam, y_cam, z_cam])

    def _median_depth(self, depth: np.ndarray, u: int, v: int, half: int = 5) -> float:
        u0, u1 = max(0, u - half), min(WIDTH,  u + half)
        v0, v1 = max(0, v - half), min(HEIGHT, v + half)
        patch = depth[v0:v1, u0:u1]
        valid = patch[patch > 0]
        return float(np.median(valid)) if valid.size else 0.0

    # ── detection: red colour mask (simulation fallback) ─────────────────────
    def _detect_red(self, rgb: np.ndarray, depth: np.ndarray):
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        lo1, hi1 = np.array([0,  120, 80]), np.array([10,  255, 255])
        lo2, hi2 = np.array([160, 120, 80]), np.array([180, 255, 255])
        mask = cv2.bitwise_or(cv2.inRange(hsv, lo1, hi1),
                              cv2.inRange(hsv, lo2, hi2))

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, None, None

        c = max(contours, key=cv2.contourArea)
        if cv2.contourArea(c) < 50:
            return None, None, None

        x, y, w, h = cv2.boundingRect(c)
        u, v = x + w // 2, y + h // 2
        d = self._median_depth(depth, u, v)
        if d <= 0:
            return None, None, None

        return self._pixel_to_world(u, v, d), (x, y, w, h), mask

    # ── detection: YOLO ──────────────────────────────────────────────────────
    def _detect_yolo(self, rgb: np.ndarray, depth: np.ndarray):
        results = self.yolo(rgb, verbose=False)
        best_pt, best_box, best_conf = None, None, 0.0

        for r in results:
            for box in r.boxes:
                conf = float(box.conf)
                label = self.yolo.names[int(box.cls)]
                if self.target_class and label != self.target_class:
                    continue
                if conf < best_conf:
                    continue
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                u = np.clip((x1 + x2) // 2, 0, WIDTH  - 1)
                v = np.clip((y1 + y2) // 2, 0, HEIGHT - 1)
                d = self._median_depth(depth, u, v)
                if d <= 0:
                    continue
                best_conf = conf
                best_box  = (x1, y1, x2 - x1, y2 - y1)
                best_pt   = self._pixel_to_world(u, v, d)

        return best_pt, best_box, None

    # ── main loop ─────────────────────────────────────────────────────────────
    def _detect_and_publish(self):
        rgb, depth = self._render()

        if self.yolo is not None:
            pt, box, mask = self._detect_yolo(rgb, depth)
        else:
            pt, box, mask = self._detect_red(rgb, depth)

        if self.show:
            vis = rgb.copy()
            if box is not None:
                x, y, w, h = box
                cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 2)
            if mask is not None:
                vis[mask > 0] = (0, 200, 0)
            cv2.imshow("d435 sim", cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            cv2.waitKey(1)

        if pt is None:
            return

        msg = Point(x=float(pt[0]), y=float(pt[1]), z=float(pt[2]))
        self._pub.publish(msg)
        self.get_logger().info(
            f"→ /target_cartesian  x={pt[0]:.3f}  y={pt[1]:.3f}  z={pt[2]:.3f}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--show",  action="store_true",
                        help="open OpenCV debug window")
    parser.add_argument("--class", dest="target_class", default="",
                        help="YOLO class name to detect (default: any)")
    parser.add_argument("--hz",  type=float, default=10.0,
                        help="detection rate in Hz (default: 10)")
    args = parser.parse_args()

    rclpy.init()
    node = MujocoYoloNode(show=args.show, target_class=args.target_class, hz=args.hz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if args.show:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
