import json
import socket
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from .pose_receiver import load_registry


class PoseRelay(Node):
    """Relay local FoundationPose UDP packets onto ROS 2 camera-pose topics."""

    def __init__(self):
        super().__init__("foundationpose_pose_relay")
        self.declare_parameter("bind_host", "127.0.0.1")
        self.declare_parameter("udp_port", 5005)
        self.declare_parameter("object_registry", "")
        self.declare_parameter("expected_camera_frame", "camera_color_optical_frame")
        self.declare_parameter("max_pose_age_sec", 0.35)
        self.declare_parameter("max_future_sec", 0.10)
        self.declare_parameter("stale_timeout_sec", 0.50)

        registry_path = self.get_parameter("object_registry").value
        if not registry_path:
            raise ValueError("object_registry ROS parameter is required")
        self.objects = load_registry(registry_path)
        self.expected_camera_frame = str(
            self.get_parameter("expected_camera_frame").value
        )
        if not self.expected_camera_frame:
            raise ValueError("expected_camera_frame cannot be empty")
        self.max_pose_age_ns = int(
            self.get_parameter("max_pose_age_sec").value * 1_000_000_000
        )
        self.max_future_ns = int(
            self.get_parameter("max_future_sec").value * 1_000_000_000
        )
        self.stale_timeout_sec = self.get_parameter("stale_timeout_sec").value

        self.pose_publishers = {}
        self.valid_publishers = {}
        validity_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for object_id in self.objects:
            prefix = f"foundationpose/objects/{object_id}"
            self.pose_publishers[object_id] = self.create_publisher(
                PoseStamped, f"{prefix}/pose_camera", 10
            )
            self.valid_publishers[object_id] = self.create_publisher(
                Bool, f"{prefix}/valid_vision", validity_qos
            )

        self.last_frame_number = {}
        self.last_receive_monotonic = {}
        self.valid_state = {object_id: None for object_id in self.objects}

        bind_host = self.get_parameter("bind_host").value
        udp_port = int(self.get_parameter("udp_port").value)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((bind_host, udp_port))
        self.socket.setblocking(False)
        self.create_timer(0.005, self.receive_packets)
        self.create_timer(0.05, self.check_stale_objects)
        self.get_logger().info(
            f"Relaying local FoundationPose UDP {bind_host}:{udp_port} onto ROS 2"
        )
        for object_id in self.objects:
            self.publish_valid(object_id, False)

    def publish_valid(self, object_id, valid):
        if self.valid_state.get(object_id) == valid:
            return
        self.valid_state[object_id] = valid
        message = Bool()
        message.data = valid
        self.valid_publishers[object_id].publish(message)

    def reject(self, object_id, reason):
        if object_id in self.objects:
            self.publish_valid(object_id, False)
        self.get_logger().warning(f"Rejected {object_id or 'unknown'} packet: {reason}")

    def receive_packets(self):
        while True:
            try:
                payload, address = self.socket.recvfrom(65535)
            except BlockingIOError:
                return
            except OSError as error:
                self.get_logger().error(f"UDP receive failed: {error}")
                return
            if address[0] not in ("127.0.0.1", "::1"):
                self.get_logger().warning(f"Ignoring non-local UDP sender {address[0]}")
                continue
            try:
                self.process_record(json.loads(payload.decode("utf-8")))
            except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
                self.get_logger().warning(f"Invalid pose packet: {error}")

    def process_record(self, record):
        object_id = str(record.get("object_id", ""))
        if object_id not in self.objects:
            self.reject(object_id, "object is not in the registry")
            return
        if record.get("tracking_status") != "TRACKING" or record.get("pose") is None:
            self.reject(object_id, record.get("validation_reason", "vision reported LOST"))
            return

        expected_category = str(self.objects[object_id].get("category", ""))
        if str(record.get("category", "")) != expected_category:
            self.reject(object_id, "category does not match the robot registry")
            return
        camera_frame = str(record.get("camera_frame", ""))
        if camera_frame != self.expected_camera_frame:
            self.reject(
                object_id,
                f"unexpected camera frame '{camera_frame}'",
            )
            return

        timestamp_ns = int(record["timestamp"])
        age_ns = time.time_ns() - timestamp_ns
        if age_ns > self.max_pose_age_ns:
            self.reject(object_id, f"stale packet ({age_ns / 1e9:.3f} s old)")
            return
        if age_ns < -self.max_future_ns:
            self.reject(object_id, "packet timestamp is in the future")
            return

        frame_number = int(record["frame_number"])
        if frame_number <= self.last_frame_number.get(object_id, -1):
            last_received = self.last_receive_monotonic.get(object_id)
            if (
                last_received is None
                or time.monotonic() - last_received <= self.stale_timeout_sec
            ):
                self.reject(object_id, "duplicate or out-of-order frame")
                return
            self.get_logger().info(
                f"Accepting restarted FoundationPose frame sequence for {object_id}"
            )

        position = np.asarray(record["pose"]["position"], dtype=np.float64)
        quaternion = np.asarray(record["pose"]["quaternion"], dtype=np.float64)
        if position.shape != (3,) or quaternion.shape != (4,):
            self.reject(object_id, "pose dimensions are invalid")
            return
        if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
            self.reject(object_id, "pose contains non-finite values")
            return
        if not 0.99 <= np.linalg.norm(quaternion) <= 1.01:
            self.reject(object_id, "quaternion is not normalized")
            return

        message = PoseStamped()
        message.header.frame_id = self.expected_camera_frame
        message.header.stamp.sec = timestamp_ns // 1_000_000_000
        message.header.stamp.nanosec = timestamp_ns % 1_000_000_000
        message.pose.position.x = float(position[0])
        message.pose.position.y = float(position[1])
        message.pose.position.z = float(position[2])
        message.pose.orientation.x = float(quaternion[0])
        message.pose.orientation.y = float(quaternion[1])
        message.pose.orientation.z = float(quaternion[2])
        message.pose.orientation.w = float(quaternion[3])
        self.pose_publishers[object_id].publish(message)
        self.publish_valid(object_id, True)
        self.last_frame_number[object_id] = frame_number
        self.last_receive_monotonic[object_id] = time.monotonic()

    def check_stale_objects(self):
        now = time.monotonic()
        for object_id, received_at in list(self.last_receive_monotonic.items()):
            if now - received_at > self.stale_timeout_sec:
                self.publish_valid(object_id, False)

    def destroy_node(self):
        self.socket.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PoseRelay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass
