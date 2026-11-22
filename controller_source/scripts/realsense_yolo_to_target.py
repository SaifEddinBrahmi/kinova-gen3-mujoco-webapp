#!/usr/bin/env python3
"""RealSense ROS images -> YOLO detection -> /target_cartesian.

This node is intentionally simple for the first real-camera integration:
it detects one object in the aligned RGB-D stream, estimates its 3D center in
the camera optical frame, transforms that point into the mc_rtc robot base
frame, and publishes a geometry_msgs/Point target for GoToCartesian.
"""

from __future__ import annotations

import argparse
import os
import time
from typing import Optional, Tuple

os.environ.setdefault("YOLO_CONFIG_DIR", "/tmp/ultralytics")
os.makedirs(os.environ["YOLO_CONFIG_DIR"], exist_ok=True)

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO


DEFAULT_MODEL = "/home/saif/devel/perception_pipeline/models/yolov8s.pt"
IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=ReliabilityPolicy.RELIABLE,
)


def parse_args() -> Tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(description="YOLO RealSense target publisher for mc_rtc")
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--target-class", default="bottle", help="COCO class name, or 'any'")
    parser.add_argument("--conf", type=float, default=0.2)
    parser.add_argument("--color-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/color/camera_info")
    parser.add_argument("--target-frame", default="control/kinova_default/base_link")
    parser.add_argument(
        "--camera-body-frame",
        default="camera_link",
        help="Physical camera body frame to display in the YOLO window",
    )
    parser.add_argument("--publish-topic", default="/target_cartesian")
    parser.add_argument("--annotated-topic", default="/yolo/annotated_image")
    parser.add_argument("--reached-topic", default="/cartesian_reached")
    parser.add_argument("--depth-scale", type=float, default=0.001, help="Scale for uint16 depth images")
    parser.add_argument("--min-depth", type=float, default=0.10)
    parser.add_argument("--max-depth", type=float, default=2.00)
    parser.add_argument("--depth-band", type=float, default=0.10)
    parser.add_argument("--stable-frames", type=int, default=5)
    parser.add_argument(
        "--stable-seconds",
        type=float,
        default=None,
        help="Require target position to stay stable for this many seconds before publishing; continuous mode defaults to 3.0",
    )
    parser.add_argument(
        "--stable-position-eps",
        type=float,
        default=0.02,
        help="Position stability radius in meters, used only when --stable-seconds > 0",
    )
    parser.add_argument("--publish-hz", type=float, default=0.2)
    parser.add_argument(
        "--min-target-change",
        type=float,
        default=0.05,
        help="Continuous mode: require new target to differ from the previous sent target by this many meters",
    )
    parser.add_argument("--x-offset", type=float, default=0.0, help="Offset in target frame")
    parser.add_argument("--y-offset", type=float, default=0.0, help="Offset in target frame")
    parser.add_argument("--z-offset", type=float, default=0.0, help="Offset in target frame")
    parser.add_argument(
        "--safe-workspace",
        action="store_true",
        help="Reject targets outside a conservative robot-frame workspace",
    )
    parser.add_argument(
        "--safe-workspace-bounds",
        type=float,
        nargs=6,
        metavar=("X_MIN", "X_MAX", "Y_MIN", "Y_MAX", "Z_MIN", "Z_MAX"),
        default=(0.20, 0.75, -0.40, 0.40, 0.10, 0.70),
        help="Workspace bounds in target frame, used only with --safe-workspace",
    )
    parser.add_argument("--continuous", action="store_true", help="Keep publishing updated targets")
    parser.add_argument("--manual-go", action="store_true", help="Publish only after a /yolo_go trigger or g key")
    parser.add_argument("--go-topic", default="/yolo_go")
    parser.add_argument("--draw-all-detections", action="store_true", help="Draw every YOLO box, not only the selected target")
    parser.add_argument("--show", action="store_true")
    return parser.parse_known_args()


def class_id_for_name(model: YOLO, name: str) -> Optional[int]:
    name = name.strip().lower()
    if not name or name == "any":
        return None
    names = model.names
    if isinstance(names, dict):
        for idx, label in names.items():
            if str(label).lower() == name:
                return int(idx)
    else:
        for idx, label in enumerate(names):
            if str(label).lower() == name:
                return idx
    return None


def rotate_vector_by_quaternion(v: np.ndarray, q) -> np.ndarray:
    u = np.array([q.x, q.y, q.z], dtype=np.float64)
    s = float(q.w)
    norm = np.sqrt(np.dot(u, u) + s * s)
    if norm < 1e-12:
        return v
    u /= norm
    s /= norm
    return 2.0 * np.dot(u, v) * u + (s * s - np.dot(u, u)) * v + 2.0 * s * np.cross(u, v)


class RealSenseYoloToTarget(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("realsense_yolo_to_target")
        self.args = args
        self.bridge = CvBridge()
        self.camera_info: Optional[CameraInfo] = None
        self.last_publish_time = 0.0
        self.published_once = False
        self.stable_count = 0
        self.pending_go = False
        self.latest_target: Optional[np.ndarray] = None
        self.latest_det = None
        self.latest_camera_body_position: Optional[np.ndarray] = None
        self.stability_anchor: Optional[np.ndarray] = None
        self.stability_start_time: Optional[float] = None
        self.stability_ready_logged = False
        self.robot_reached = True
        self.last_sent_target: Optional[np.ndarray] = None
        self.latest_color_msg: Optional[Image] = None
        self.latest_depth_msg: Optional[Image] = None
        self.latest_frame_id = 0
        self.processed_frame_id = 0
        self.processing_frame = False

        self.model = YOLO(args.model)
        self.target_class_id = class_id_for_name(self.model, args.target_class)
        if args.target_class.strip().lower() not in ("", "any") and self.target_class_id is None:
            self.get_logger().warning(
                f"Class '{args.target_class}' was not found in this YOLO model; detecting any class"
            )

        self.pub = self.create_publisher(Point, args.publish_topic, 10)
        self.annotated_pub = self.create_publisher(Image, args.annotated_topic, 10)
        if args.manual_go:
            self.create_subscription(Bool, args.go_topic, self.on_go, 10)
        if args.continuous:
            self.create_subscription(Bool, args.reached_topic, self.on_reached, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, args.camera_info_topic, self.on_camera_info, 10)

        self.color_subscription = self.create_subscription(
            Image, args.color_topic, self.on_color_image, IMAGE_QOS
        )
        self.depth_subscription = self.create_subscription(
            Image, args.depth_topic, self.on_depth_image, IMAGE_QOS
        )
        self.create_timer(0.1, self.process_latest_frame)

        mode = args.target_class if self.target_class_id is not None else "any"
        self.get_logger().info(
            f"YOLO target bridge ready: class={mode}, target_frame={args.target_frame}, "
            f"publish_topic={args.publish_topic}, annotated_topic={args.annotated_topic}, "
            f"manual_go={args.manual_go}"
        )
        if args.safe_workspace:
            x_min, x_max, y_min, y_max, z_min, z_max = args.safe_workspace_bounds
            self.get_logger().info(
                "Safe workspace filter ENABLED: "
                f"x=[{x_min:.2f},{x_max:.2f}] "
                f"y=[{y_min:.2f},{y_max:.2f}] "
                f"z=[{z_min:.2f},{z_max:.2f}]"
            )
        else:
            self.get_logger().info("Safe workspace filter disabled")
        if args.stable_seconds > 0.0:
            self.get_logger().info(
                "Position stability gate ENABLED: "
                f"stable_seconds={args.stable_seconds:.2f}, "
                f"stable_position_eps={args.stable_position_eps:.3f} m"
            )
        if args.continuous:
            self.get_logger().info(
                "Continuous handshake ENABLED: "
                f"reached_topic={args.reached_topic}, "
                f"min_target_change={args.min_target_change:.3f} m"
            )

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def on_go(self, msg: Bool) -> None:
        if msg.data:
            self.request_go(self.args.go_topic)

    def on_reached(self, msg: Bool) -> None:
        was_reached = self.robot_reached
        self.robot_reached = bool(msg.data)
        if self.robot_reached and not was_reached:
            self.reset_position_stability()
            self.get_logger().info("Robot reached previous Cartesian target; next stable new target is allowed")

    def request_go(self, source: str) -> None:
        if not self.args.manual_go:
            return
        self.pending_go = True
        self.get_logger().info(f"Go requested from {source}; waiting for the next stable target")

    def depth_image_to_meters(self, msg: Image) -> np.ndarray:
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth = np.asarray(depth)
        if depth.dtype == np.uint16:
            return depth.astype(np.float32) * float(self.args.depth_scale)
        return depth.astype(np.float32)

    def detection_point_camera(
        self, depth_m: np.ndarray, bbox_xyxy: np.ndarray
    ) -> Optional[Tuple[np.ndarray, float]]:
        if self.camera_info is None:
            return None

        h, w = depth_m.shape[:2]
        x1, y1, x2, y2 = bbox_xyxy.astype(int)
        x1 = max(0, min(w - 1, x1))
        x2 = max(0, min(w - 1, x2))
        y1 = max(0, min(h - 1, y1))
        y2 = max(0, min(h - 1, y2))
        if x2 <= x1 or y2 <= y1:
            return None

        roi = depth_m[y1:y2, x1:x2]
        valid = np.isfinite(roi) & (roi > self.args.min_depth) & (roi < self.args.max_depth)
        if int(np.count_nonzero(valid)) < 20:
            return None

        z_med = float(np.median(roi[valid]))
        keep = valid & (np.abs(roi - z_med) < float(self.args.depth_band))
        if int(np.count_nonzero(keep)) < 20:
            keep = valid

        ys, xs = np.nonzero(keep)
        zs = roi[keep]
        us = xs.astype(np.float32) + float(x1)
        vs = ys.astype(np.float32) + float(y1)

        k = self.camera_info.k
        fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
        if fx <= 0.0 or fy <= 0.0:
            return None

        points = np.column_stack(((us - cx) * zs / fx, (vs - cy) * zs / fy, zs))
        return np.median(points, axis=0).astype(np.float64), z_med

    def transform_point(self, point_camera: np.ndarray, source_frame: str) -> Optional[np.ndarray]:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.args.target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.2),
            )
        except TransformException as exc:
            self.get_logger().warning(
                f"No TF {self.args.target_frame} <- {source_frame}: {exc}", throttle_duration_sec=2.0
            )
            return None

        rotated = rotate_vector_by_quaternion(point_camera, transform.transform.rotation)
        t = transform.transform.translation
        return rotated + np.array([t.x, t.y, t.z], dtype=np.float64)

    def update_camera_body_position(self) -> None:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.args.target_frame,
                self.args.camera_body_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as exc:
            self.latest_camera_body_position = None
            self.get_logger().warning(
                f"No TF {self.args.target_frame} <- {self.args.camera_body_frame}: {exc}",
                throttle_duration_sec=2.0,
            )
            return

        t = transform.transform.translation
        self.latest_camera_body_position = np.array([t.x, t.y, t.z], dtype=np.float64)

    def pick_detection(self, image_bgr: np.ndarray, depth_m: np.ndarray):
        classes = [self.target_class_id] if self.target_class_id is not None else None
        result = self.model(
            image_bgr,
            conf=float(self.args.conf),
            classes=classes,
            verbose=False,
        )[0]
        if result.boxes is None or len(result.boxes) == 0:
            return None, result

        best = None
        for box in result.boxes:
            bbox = box.xyxy[0].detach().cpu().numpy().astype(float)
            point_and_depth = self.detection_point_camera(depth_m, bbox)
            if point_and_depth is None:
                continue
            point_camera, z_med = point_and_depth
            conf = float(box.conf[0].item())
            cls_id = int(box.cls[0].item())
            candidate = {
                "bbox": bbox,
                "point_camera": point_camera,
                "z_med": z_med,
                "conf": conf,
                "cls_id": cls_id,
            }
            if best is None or (candidate["z_med"], -candidate["conf"]) < (best["z_med"], -best["conf"]):
                best = candidate
        return best, result

    def class_label(self, cls_id: int) -> str:
        if isinstance(self.model.names, dict):
            return str(self.model.names.get(cls_id, cls_id))
        return str(self.model.names[cls_id])

    def annotated_image(
        self,
        image_bgr: np.ndarray,
        result,
        selected_det=None,
        target: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        vis = image_bgr.copy()
        selected_bbox = None if selected_det is None else selected_det["bbox"].astype(int)

        if result is not None and result.boxes is not None:
            for box in result.boxes:
                bbox = box.xyxy[0].detach().cpu().numpy().astype(int)
                cls_id = int(box.cls[0].item())
                conf = float(box.conf[0].item())
                is_selected = selected_bbox is not None and np.allclose(bbox, selected_bbox, atol=2)
                if not self.args.draw_all_detections and not is_selected:
                    continue
                color = (0, 255, 0) if is_selected else (0, 200, 255)
                x1, y1, x2, y2 = bbox
                cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
                cv2.putText(
                    vis,
                    f"{self.class_label(cls_id)} {conf:.2f}",
                    (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    color,
                    2,
                )

        if target is not None:
            cv2.putText(
                vis,
                f"robot target x={target[0]:.2f} y={target[1]:.2f} z={target[2]:.2f}",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 0),
                2,
            )

        if selected_det is not None and "point_camera" in selected_det:
            point_camera = selected_det["point_camera"]
            cv2.putText(
                vis,
                f"camera obj x={point_camera[0]:.2f} y={point_camera[1]:.2f} z={point_camera[2]:.2f}",
                (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 0),
                2,
            )

        if self.latest_camera_body_position is not None:
            camera_position = self.latest_camera_body_position
            cv2.putText(
                vis,
                f"{self.args.camera_body_frame} in robot x={camera_position[0]:.2f} y={camera_position[1]:.2f} z={camera_position[2]:.2f}",
                (10, 90),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 200, 0),
                2,
            )

        return vis

    def publish_annotated_image(self, image_bgr: np.ndarray, header) -> None:
        msg = self.bridge.cv2_to_imgmsg(image_bgr, encoding="bgr8")
        msg.header = header
        self.annotated_pub.publish(msg)

    def show_image(self, image_bgr: np.ndarray) -> None:
        if not self.args.show:
            return
        cv2.imshow("YOLO real camera target", image_bgr)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            rclpy.shutdown()
        elif key == ord("g"):
            self.request_go("keyboard g")

    def cancel_pending_go(self, reason: str) -> None:
        if not self.pending_go:
            return
        self.pending_go = False
        self.get_logger().warning(f"Go request cancelled: {reason}")

    def reset_position_stability(self) -> None:
        self.stability_anchor = None
        self.stability_start_time = None
        self.stability_ready_logged = False

    def update_position_stability(self, target: np.ndarray) -> bool:
        if self.args.stable_seconds <= 0.0:
            return True

        now = time.monotonic()
        eps = max(float(self.args.stable_position_eps), 1e-6)
        if self.stability_anchor is None or self.stability_start_time is None:
            self.stability_anchor = target.copy()
            self.stability_start_time = now
            self.stability_ready_logged = False
            return False

        drift = float(np.linalg.norm(target - self.stability_anchor))
        if drift > eps:
            self.stability_anchor = target.copy()
            self.stability_start_time = now
            self.stability_ready_logged = False
            self.get_logger().info(
                f"Target moved {drift:.3f} m, restarting {self.args.stable_seconds:.1f}s stability timer",
                throttle_duration_sec=2.0,
            )
            return False

        stable_for = now - self.stability_start_time
        is_ready = stable_for >= float(self.args.stable_seconds)
        if is_ready and not self.stability_ready_logged:
            self.stability_ready_logged = True
            self.get_logger().info(f"Target stable for {stable_for:.1f}s, publishing is now allowed")
        return is_ready

    def target_is_ready_to_publish(self) -> bool:
        if self.stable_count < int(self.args.stable_frames):
            return False
        if self.args.stable_seconds <= 0.0:
            return True
        if self.stability_start_time is None:
            return False
        return (time.monotonic() - self.stability_start_time) >= float(self.args.stable_seconds)

    def continuous_gate_allows(self, target: np.ndarray) -> Tuple[bool, str]:
        if not self.args.continuous:
            return True, ""
        if not self.robot_reached:
            return False, "waiting for robot to reach previous target"
        if self.last_sent_target is None:
            return True, ""
        distance = float(np.linalg.norm(target - self.last_sent_target))
        min_change = max(float(self.args.min_target_change), 0.0)
        if distance < min_change:
            return False, f"target changed only {distance:.3f} m < {min_change:.3f} m"
        return True, ""

    def check_safe_workspace(self, target: np.ndarray) -> Tuple[bool, str]:
        if not self.args.safe_workspace:
            return True, ""
        x_min, x_max, y_min, y_max, z_min, z_max = self.args.safe_workspace_bounds
        x, y, z = (float(v) for v in target)
        if not (x_min <= x <= x_max):
            return False, f"x={x:.3f} outside [{x_min:.3f}, {x_max:.3f}]"
        if not (y_min <= y <= y_max):
            return False, f"y={y:.3f} outside [{y_min:.3f}, {y_max:.3f}]"
        if not (z_min <= z <= z_max):
            return False, f"z={z:.3f} outside [{z_min:.3f}, {z_max:.3f}]"
        return True, ""

    def publish_target(self, target: np.ndarray, det, reason: str) -> None:
        msg = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]))
        self.pub.publish(msg)
        self.last_publish_time = time.monotonic()
        self.published_once = True
        if self.args.continuous:
            self.robot_reached = False
            self.last_sent_target = target.copy()
        label = self.class_label(det["cls_id"])
        self.get_logger().info(
            f"published {self.args.publish_topic} ({reason}): {label} conf={det['conf']:.2f} "
            f"x={msg.x:.3f} y={msg.y:.3f} z={msg.z:.3f}"
        )

    def try_publish_manual_go(self) -> None:
        if not self.args.manual_go or not self.pending_go:
            return
        if self.latest_target is None or self.latest_det is None:
            self.cancel_pending_go("no valid target")
            return
        if not self.target_is_ready_to_publish():
            return
        self.publish_target(self.latest_target, self.latest_det, "manual go")
        self.pending_go = False

    def on_color_image(self, color_msg: Image) -> None:
        self.latest_color_msg = color_msg
        self.latest_frame_id += 1

    def on_depth_image(self, depth_msg: Image) -> None:
        self.latest_depth_msg = depth_msg
        self.latest_frame_id += 1

    def process_latest_frame(self) -> None:
        if self.processing_frame:
            return
        if self.latest_color_msg is None or self.latest_depth_msg is None:
            return
        if self.latest_frame_id == self.processed_frame_id:
            return

        color_msg = self.latest_color_msg
        depth_msg = self.latest_depth_msg
        self.processed_frame_id = self.latest_frame_id
        self.processing_frame = True
        try:
            self.process_frame(color_msg, depth_msg)
        finally:
            self.processing_frame = False

    def process_frame(self, color_msg: Image, depth_msg: Image) -> None:
        if self.camera_info is None:
            self.get_logger().warning("Waiting for camera info...", throttle_duration_sec=2.0)
            return

        image_bgr = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        depth_m = self.depth_image_to_meters(depth_msg)
        det, result = self.pick_detection(image_bgr, depth_m)

        if det is None:
            self.stable_count = 0
            self.latest_target = None
            self.latest_det = None
            self.reset_position_stability()
            self.cancel_pending_go("no detected object")
            vis = self.annotated_image(image_bgr, result)
            self.publish_annotated_image(vis, color_msg.header)
            self.show_image(vis)
            return

        source_frame = self.camera_info.header.frame_id or color_msg.header.frame_id
        self.update_camera_body_position()
        target = self.transform_point(det["point_camera"], source_frame)
        if target is None:
            self.latest_target = None
            self.latest_det = None
            self.reset_position_stability()
            self.cancel_pending_go("missing TF")
            vis = self.annotated_image(image_bgr, result, det)
            self.publish_annotated_image(vis, color_msg.header)
            self.show_image(vis)
            return

        self.stable_count += 1
        target = target + np.array(
            [self.args.x_offset, self.args.y_offset, self.args.z_offset], dtype=np.float64
        )
        safe, reason = self.check_safe_workspace(target)
        if not safe:
            self.stable_count = 0
            self.latest_target = None
            self.latest_det = None
            self.reset_position_stability()
            self.cancel_pending_go(f"unsafe target: {reason}")
            self.get_logger().warning(f"Rejected unsafe YOLO target: {reason}", throttle_duration_sec=2.0)
            vis = self.annotated_image(image_bgr, result, det, target)
            self.publish_annotated_image(vis, color_msg.header)
            self.show_image(vis)
            return

        self.latest_target = target
        self.latest_det = det
        self.update_position_stability(target)

        now = time.monotonic()
        period = 1.0 / max(float(self.args.publish_hz), 1e-6)
        should_publish = (
            not self.args.manual_go
            and self.target_is_ready_to_publish()
            and (now - self.last_publish_time) >= period
            and (self.args.continuous or not self.published_once)
        )

        if should_publish:
            allowed, block_reason = self.continuous_gate_allows(target)
            if allowed:
                self.publish_target(target, det, "automatic")
            else:
                self.get_logger().info(f"Continuous target blocked: {block_reason}", throttle_duration_sec=2.0)
        self.try_publish_manual_go()

        vis = self.annotated_image(image_bgr, result, det, target)
        self.publish_annotated_image(vis, color_msg.header)
        self.show_image(vis)

def main() -> int:
    args, ros_args = parse_args()
    if args.stable_seconds is None:
        args.stable_seconds = 3.0 if args.continuous else 0.0
    rclpy.init(args=ros_args)
    node = RealSenseYoloToTarget(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
