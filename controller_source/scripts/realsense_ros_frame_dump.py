#!/usr/bin/env python3
"""Dump synchronized ROS RealSense RGB-D frames for non-ROS consumers.

FoundationPose currently runs in a conda environment that cannot import this
machine's ROS Humble Python bindings. This small bridge keeps the camera owned
by the ROS RealSense driver and writes the latest synchronized RGB-D frame to an
atomic .npz file that FoundationPose can read from its own environment.
"""

from __future__ import annotations

import argparse
import os
import time
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


IMAGE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=ReliabilityPolicy.RELIABLE,
)


def parse_args() -> Tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(description="Dump ROS RealSense frames to /tmp for FoundationPose")
    parser.add_argument("--color-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/color/camera_info")
    parser.add_argument("--output-dir", default="/tmp/realsense_ros_foundationpose")
    parser.add_argument("--write-hz", type=float, default=5.0)
    parser.add_argument("--depth-scale", type=float, default=0.001, help="Scale for uint16 depth images")
    return parser.parse_known_args()


class RealSenseRosFrameDump(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("realsense_ros_frame_dump")
        self.args = args
        self.bridge = CvBridge()
        self.camera_info: Optional[CameraInfo] = None
        self.last_color_msg: Optional[Image] = None
        self.last_depth_msg: Optional[Image] = None
        self.color_frames = 0
        self.depth_frames = 0
        self.last_write_time = 0.0
        self.seq = 0
        self.output_dir = Path(args.output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.output_path = self.output_dir / "latest_frame.npz"

        self.create_subscription(CameraInfo, args.camera_info_topic, self.on_camera_info, 10)
        self.create_subscription(Image, args.color_topic, self.on_color_image, IMAGE_QOS)
        self.create_subscription(Image, args.depth_topic, self.on_depth_image, IMAGE_QOS)
        self.create_timer(0.1, self.write_latest_frame)

        self.get_logger().info(
            f"Dumping ROS RGB-D frames to {self.output_path} at <= {args.write_hz:.1f} Hz"
        )

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def on_color_image(self, msg: Image) -> None:
        self.last_color_msg = msg
        self.color_frames += 1

    def on_depth_image(self, msg: Image) -> None:
        self.last_depth_msg = msg
        self.depth_frames += 1

    def depth_image_to_meters(self, msg: Image) -> np.ndarray:
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth = np.asarray(depth)
        if depth.dtype == np.uint16:
            return depth.astype(np.float32) * float(self.args.depth_scale)
        return depth.astype(np.float32)

    def write_latest_frame(self) -> None:
        if self.camera_info is None:
            self.get_logger().warning("Waiting for camera info...", throttle_duration_sec=2.0)
            return
        if self.last_color_msg is None or self.last_depth_msg is None:
            self.get_logger().warning(
                "Waiting for RGB/depth frames: color_frames=%d depth_frames=%d",
                self.color_frames,
                self.depth_frames,
                throttle_duration_sec=2.0,
            )
            return

        now = time.monotonic()
        period = 1.0 / max(float(self.args.write_hz), 1e-6)
        if now - self.last_write_time < period:
            return

        color_msg = self.last_color_msg
        depth_msg = self.last_depth_msg
        color_bgr = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        depth_m = self.depth_image_to_meters(depth_msg)
        k = np.asarray(self.camera_info.k, dtype=np.float32).reshape(3, 3)

        self.seq += 1
        tmp_path = self.output_dir / f".latest_frame_{self.seq}.tmp"
        with tmp_path.open("wb") as f:
            np.savez(
                f,
                color_bgr=np.ascontiguousarray(color_bgr),
                depth_m=np.ascontiguousarray(depth_m),
                k=k,
                frame_id=np.asarray([self.camera_info.header.frame_id or color_msg.header.frame_id]),
                stamp_sec=np.asarray([color_msg.header.stamp.sec], dtype=np.int64),
                stamp_nanosec=np.asarray([color_msg.header.stamp.nanosec], dtype=np.int64),
                seq=np.asarray([self.seq], dtype=np.int64),
            )
        os.replace(tmp_path, self.output_path)
        self.last_write_time = now

        if self.seq == 1 or self.seq % 50 == 0:
            self.get_logger().info(f"Wrote frame seq={self.seq} to {self.output_path}")


def main() -> int:
    args, ros_args = parse_args()
    rclpy.init(args=ros_args)
    node = RealSenseRosFrameDump(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
