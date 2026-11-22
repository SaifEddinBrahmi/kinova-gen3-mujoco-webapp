"""Small ROS 2 bridge for the existing mc_rtc TP pick-and-place state.

This module deliberately does not contain a motion controller. It publishes
targets to MyFirstFSMController, where mc_rtc creates the tasks and solves the
QP. Importing the module does not require ROS; rclpy is loaded only when the
bridge is constructed.
"""

from __future__ import annotations

import threading
import time
from typing import Iterable


class McRtcBridgeError(RuntimeError):
    """Raised when the mc_rtc bridge cannot be used."""


class McRtcBridge:
    """Publish TP pick-and-place commands to MyFirstFSMController."""

    def __init__(self, target_frame: str = "control/kinova_with_gripper/base_link") -> None:
        try:
            import rclpy
            from geometry_msgs.msg import Point, PoseStamped, Vector3Stamped
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import Bool, Float64, Float64MultiArray, String
        except ImportError as exc:  # pragma: no cover - depends on ROS installation
            raise McRtcBridgeError("ROS 2 Python messages are not installed") from exc

        self._rclpy = rclpy
        self._Point = Point
        self._PoseStamped = PoseStamped
        self._Vector3Stamped = Vector3Stamped
        self._Bool = Bool
        self._Float64 = Float64
        self._Float64MultiArray = Float64MultiArray
        self._String = String
        self._status_qos = QoSProfile(depth=1)
        self._status_qos.reliability = ReliabilityPolicy.RELIABLE
        self._status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._target_frame = target_frame
        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = rclpy.create_node("kinova_webapp_mc_rtc_bridge")
        self._pregrasp = self._node.create_publisher(PoseStamped, "/tp_pick_place/candidate/pregrasp_pose", 10)
        self._grasp = self._node.create_publisher(PoseStamped, "/tp_pick_place/candidate/grasp_pose", 10)
        self._open = self._node.create_publisher(Float64, "/tp_pick_place/candidate/open", 10)
        self._close = self._node.create_publisher(Float64, "/tp_pick_place/candidate/close_command", 10)
        self._destination = self._node.create_publisher(Vector3Stamped, "/tp_pick_place/destination_offset", 10)
        self._start = self._node.create_publisher(Bool, "/tp_pick_place/start", 10)
        self._cancel = self._node.create_publisher(Bool, "/tp_pick_place/cancel", 10)
        self._home = self._node.create_publisher(Bool, "/tp_pick_place/home", 10)
        self._preview = self._node.create_publisher(Bool, "/tp_pick_place/preview", 10)
        self._select_mode = self._node.create_publisher(String, "/tp_pick_place/select_mode", 10)
        self._cartesian_target = self._node.create_publisher(
            Point,
            "/target_cartesian",
            10,
        )
        self._joint_targets = self._node.create_publisher(
            Float64MultiArray,
            "/kinova_webapp/joint_targets",
            10,
        )
        self._go_home = self._node.create_publisher(Bool, "/go_home", 10)
        self._stop_motion = self._node.create_publisher(Bool, "/stop_motion", 10)
        self._gripper_cmd = self._node.create_publisher(Float64, "/gripper_cmd", 10)
        self._status = "DISCONNECTED"
        self._telemetry_received = False
        self._reached = False
        self._done = False
        self._mode = "initial"
        self._joint_targets_received = False
        self._gripper_target_received = False
        self._state = {
            "joints": [0.0] * 7,
            "joint_targets": [0.0] * 7,
            "tcp": {"position": [0.0, 0.0, 0.0], "quaternion": [1.0, 0.0, 0.0, 0.0]},
            "gripper": 0.0,
            "gripper_target": 0.0,
        }
        self._status_lock = threading.Lock()
        self._status_sub = self._node.create_subscription(
            String, "/tp_pick_place/controller_status", self._on_status, self._status_qos
        )
        self._reached_sub = self._node.create_subscription(
            Bool, "/cartesian_reached", self._on_reached, 10
        )
        self._done_sub = self._node.create_subscription(
            Bool, "/tp_pick_place/done", self._on_done, self._status_qos
        )
        self._joints_sub = self._node.create_subscription(
            Float64MultiArray, "/kinova_webapp/joints", self._on_joints, 10
        )
        self._tcp_sub = self._node.create_subscription(
            PoseStamped, "/kinova_webapp/tcp_pose", self._on_tcp, 10
        )
        self._gripper_state_sub = self._node.create_subscription(
            Float64, "/kinova_webapp/gripper", self._on_gripper, 10
        )
        self._spin_thread = threading.Thread(target=rclpy.spin, args=(self._node,), daemon=True)
        self._spin_thread.start()

    def close(self) -> None:
        self._node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()
        if self._spin_thread.is_alive():
            self._spin_thread.join(timeout=1.0)

    def status(self) -> str:
        with self._status_lock:
            return self._status

    def reached(self) -> bool:
        with self._status_lock:
            return self._reached

    def state(self) -> dict:
        with self._status_lock:
            result = dict(self._state)
            result["tcp"] = dict(self._state["tcp"])
            result["controller_status"] = self._status
            result["connected"] = self._telemetry_received
            result["reached"] = self._reached
            result["done"] = self._done
            return result

    def send_pose(self, publisher: object, position: Iterable[float], quaternion: Iterable[float]) -> None:
        values = [float(v) for v in position]
        rotation = [float(v) for v in quaternion]
        if len(values) != 3 or len(rotation) != 4:
            raise McRtcBridgeError("pose requires 3 position and 4 quaternion values")
        message = self._PoseStamped()
        message.header.frame_id = self._target_frame
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.pose.position.x, message.pose.position.y, message.pose.position.z = values
        message.pose.orientation.w, message.pose.orientation.x = rotation[0], rotation[1]
        message.pose.orientation.y, message.pose.orientation.z = rotation[2], rotation[3]
        publisher.publish(message)

    def publish_candidate(
        self,
        pregrasp_position: Iterable[float],
        pregrasp_quaternion: Iterable[float],
        grasp_position: Iterable[float],
        grasp_quaternion: Iterable[float],
        open_target: float = 0.0,
        close_target: float = 1.0,
        destination_offset: Iterable[float] = (0.0, 0.15, 0.0),
    ) -> None:
        self.send_pose(self._pregrasp, pregrasp_position, pregrasp_quaternion)
        self.send_pose(self._grasp, grasp_position, grasp_quaternion)
        self._publish_scalar(self._open, open_target)
        self._publish_scalar(self._close, close_target)
        offset = [float(v) for v in destination_offset]
        if len(offset) != 3:
            raise McRtcBridgeError("destination offset requires 3 values")
        message = self._Vector3Stamped()
        message.header.frame_id = self._target_frame
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.vector.x, message.vector.y, message.vector.z = offset
        self._destination.publish(message)

    def preview(self) -> None:
        self._publish_bool(self._preview, True)

    def start(self) -> None:
        with self._status_lock:
            self._done = False
        self._publish_bool(self._start, True)

    def select_pick_place(self) -> None:
        self._return_to_initial_if_needed()
        with self._status_lock:
            self._done = False
            self._reached = False
            self._mode = "pick_place"
            # Until a new command is published, mirror measured values rather
            # than comparing against a target left by another mode.
            self._joint_targets_received = False
            self._gripper_target_received = False
        self._select_fsm_mode("pick_place")
        self._wait_for_subscribers(self._pregrasp)
        self._wait_for_subscribers(self._grasp)
        self._wait_for_subscribers(self._preview)

    def select_cartesian(self) -> None:
        self._return_to_initial_if_needed()
        with self._status_lock:
            self._reached = False
            self._done = False
            self._mode = "cartesian"
            self._joint_targets_received = False
            self._gripper_target_received = False
        self._select_fsm_mode("cartesian")
        self._wait_for_subscribers(self._cartesian_target)

    def select_joint_jog(self) -> None:
        self._return_to_initial_if_needed()
        with self._status_lock:
            self._reached = False
            self._done = False
            self._mode = "joint_jog"
            self._joint_targets_received = False
            self._gripper_target_received = False
        self._select_fsm_mode("joint_jog")
        self._wait_for_subscribers(self._joint_targets)

    def set_cartesian_target(self, position: Iterable[float]) -> None:
        values = [float(v) for v in position]
        if len(values) != 3:
            raise McRtcBridgeError("Cartesian target requires 3 values")
        message = self._Point()
        message.x, message.y, message.z = values
        self._cartesian_target.publish(message)

    def set_joint_targets(self, joints: Iterable[float]) -> None:
        values = [float(v) for v in joints]
        if len(values) != 7:
            raise McRtcBridgeError("joint target requires 7 values in radians")
        if not all(value == value and abs(value) != float("inf") for value in values):
            raise McRtcBridgeError("joint target contains a non-finite value")
        message = self._Float64MultiArray()
        message.data = values
        with self._status_lock:
            self._state["joint_targets"] = list(values)
            self._joint_targets_received = True
        self._joint_targets.publish(message)

    def set_gripper(self, value: float) -> None:
        message = self._Float64()
        message.data = float(value)
        with self._status_lock:
            self._state["gripper_target"] = float(value)
            self._gripper_target_received = True
        self._gripper_cmd.publish(message)

    def cancel(self) -> None:
        with self._status_lock:
            mode = self._mode
        if mode == "pick_place":
            self._wait_for_subscribers(self._cancel)
            self._publish_bool(self._cancel, True)
        elif mode in ("cartesian", "joint_jog"):
            self._wait_for_subscribers(self._stop_motion)
            self._publish_bool(self._stop_motion, True)

    def _return_to_initial_if_needed(self) -> None:
        """Finish the active FSM mode before selecting another webapp mode."""
        with self._status_lock:
            mode = self._mode
        if mode == "initial":
            return

        # The controller owns the transition through ReturnHome. Waiting for
        # the Initial state's selector subscription prevents a new one-shot
        # mode command from being lost during that transition.
        self.go_home()
        self._wait_for_subscribers(self._select_mode)
        with self._status_lock:
            self._mode = "initial"

    def go_home(self) -> None:
        with self._status_lock:
            mode = self._mode
        if mode == "pick_place":
            self._wait_for_subscribers(self._home)
            self._publish_bool(self._home, True)
        elif mode in ("cartesian", "joint_jog"):
            self._wait_for_subscribers(self._go_home)
            self._publish_bool(self._go_home, True)
        elif mode == "initial":
            # Initial now forwards this request to ReturnHome. This makes the
            # Home button effective even when no mode is currently active.
            self._wait_for_subscribers(self._go_home)
            self._publish_bool(self._go_home, True)

    def _publish_scalar(self, publisher: object, value: float) -> None:
        message = self._Float64()
        message.data = float(value)
        publisher.publish(message)

    def _publish_bool(self, publisher: object, value: bool) -> None:
        message = self._Bool()
        message.data = bool(value)
        publisher.publish(message)

    def _publish_string(self, publisher: object, value: str) -> None:
        message = self._String()
        message.data = value
        publisher.publish(message)

    def _select_fsm_mode(self, mode: str) -> None:
        """Send a small handshake while the FSM is entering Initial."""
        self._wait_for_subscribers(self._select_mode)
        # The subscription is known to exist before this point. Publishing
        # once avoids leaving duplicate mode commands in the ROS queue. Those
        # stale commands could otherwise be consumed by a fresh Initial state
        # after Home and immediately re-enter the previous mode.
        self._publish_string(self._select_mode, mode)

    def _wait_for_subscribers(self, publisher: object, timeout: float = 10.0) -> None:
        """Avoid losing one-shot commands during an FSM state transition."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if publisher.get_subscription_count() > 0:
                return
            time.sleep(0.01)
        raise McRtcBridgeError("mc_rtc controller did not expose the expected ROS subscription")

    def _on_status(self, message: object) -> None:
        with self._status_lock:
            self._status = str(message.data)

    def _on_reached(self, message: object) -> None:
        with self._status_lock:
            self._reached = bool(message.data)
            if self._reached:
                self._status = "REACHED"

    def _on_done(self, message: object) -> None:
        with self._status_lock:
            self._done = bool(message.data)

    def _on_joints(self, message: object) -> None:
        values = [float(v) for v in message.data]
        if len(values) != 7:
            return
        with self._status_lock:
            self._telemetry_received = True
            self._state["joints"] = values
            if not self._joint_targets_received:
                self._state["joint_targets"] = list(values)

    def _on_tcp(self, message: object) -> None:
        pose = message.pose
        with self._status_lock:
            self._telemetry_received = True
            self._state["tcp"] = {
                "position": [float(pose.position.x), float(pose.position.y), float(pose.position.z)],
                "quaternion": [
                    float(pose.orientation.w), float(pose.orientation.x),
                    float(pose.orientation.y), float(pose.orientation.z),
                ],
            }

    def _on_gripper(self, message: object) -> None:
        with self._status_lock:
            self._telemetry_received = True
            self._state["gripper"] = float(message.data)
            if not self._gripper_target_received:
                self._state["gripper_target"] = float(message.data)
