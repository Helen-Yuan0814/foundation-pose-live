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
    """Relay local FoundationPose UDP packets onto source-specific ROS topics."""

    def __init__(self):
        super().__init__("foundationpose_pose_relay")
        self.declare_parameter("bind_host", "127.0.0.1")
        self.declare_parameter("udp_port", 5005)
        self.declare_parameter("object_registry", "")
        self.declare_parameter("expected_camera_frame", "camera_color_optical_frame")
        self.declare_parameter("camera_source_names", [""])
        self.declare_parameter("camera_frames", [""])
        self.declare_parameter("max_pose_age_sec", 0.35)
        self.declare_parameter("max_future_sec", 0.10)
        self.declare_parameter("stale_timeout_sec", 0.50)

        registry_path = self.get_parameter("object_registry").value
        if not registry_path:
            raise ValueError("object_registry ROS parameter is required")
        self.objects = load_registry(registry_path)
        source_names = [
            str(value).strip()
            for value in self.get_parameter("camera_source_names").value
            if str(value).strip()
        ]
        camera_frames = [
            str(value).strip()
            for value in self.get_parameter("camera_frames").value
            if str(value).strip()
        ]
        self.multi_source = bool(source_names or camera_frames)
        if self.multi_source:
            if len(source_names) != len(camera_frames) or not source_names:
                raise ValueError(
                    "camera_source_names and camera_frames must be equally sized"
                )
            self.camera_sources = dict(zip(source_names, camera_frames))
        else:
            expected = str(self.get_parameter("expected_camera_frame").value)
            if not expected:
                raise ValueError("expected_camera_frame cannot be empty")
            self.camera_sources = {"camera": expected}
        if len(set(self.camera_sources.values())) != len(self.camera_sources):
            raise ValueError("camera_frames must be unique")
        self.frame_to_source = {
            frame: source for source, frame in self.camera_sources.items()
        }
        self.max_pose_age_ns = int(
            self.get_parameter("max_pose_age_sec").value * 1_000_000_000
        )
        self.max_future_ns = int(
            self.get_parameter("max_future_sec").value * 1_000_000_000
        )
        self.stale_timeout_sec = float(
            self.get_parameter("stale_timeout_sec").value
        )

        self.pose_publishers = {}
        self.valid_publishers = {}
        validity_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for source_name in self.camera_sources:
            for object_id in self.objects:
                key = (source_name, object_id)
                prefix = (
                    f"foundationpose/sources/{source_name}/objects/{object_id}"
                    if self.multi_source
                    else f"foundationpose/objects/{object_id}"
                )
                self.pose_publishers[key] = self.create_publisher(
                    PoseStamped, f"{prefix}/pose_camera", 10
                )
                self.valid_publishers[key] = self.create_publisher(
                    Bool, f"{prefix}/valid_vision", validity_qos
                )

        keys = list(self.pose_publishers)
        self.last_frame_number = {key: -1 for key in keys}
        self.last_receive_monotonic = {key: None for key in keys}
        self.valid_state = {key: None for key in keys}

        bind_host = self.get_parameter("bind_host").value
        udp_port = int(self.get_parameter("udp_port").value)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((bind_host, udp_port))
        self.socket.setblocking(False)
        self.create_timer(0.005, self.receive_packets)
        self.create_timer(0.05, self.check_stale_objects)
        self.get_logger().info(
            f"Relaying FoundationPose UDP {bind_host}:{udp_port} for sources "
            f"{self.camera_sources}"
        )
        for key in keys:
            self.publish_valid(key, False)

    def publish_valid(self, key, valid):
        # Accepted fresh packets must refresh validity even when already true.
        # This lets receivers recover from missed/conflicting invalidation and
        # lets ordinary late subscribers see the live state. Timers never
        # publish true or replay an old pose.
        if not valid and self.valid_state.get(key) is False:
            return
        self.valid_state[key] = valid
        message = Bool()
        message.data = valid
        self.valid_publishers[key].publish(message)

    def reject(self, source_name, object_id, reason):
        key = (source_name, object_id)
        if key in self.valid_publishers:
            self.publish_valid(key, False)
        label = f"{source_name}/{object_id}" if source_name else object_id or "unknown"
        self.get_logger().warning(
            f"Rejected {label} packet: {reason}", throttle_duration_sec=2.0
        )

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
        camera_frame = str(record.get("camera_frame", ""))
        source_name = self.frame_to_source.get(camera_frame)
        if source_name is None:
            self.reject("", object_id, f"unexpected camera frame '{camera_frame}'")
            return
        record_source = str(record.get("camera_name", ""))
        if record_source and record_source != source_name:
            self.reject(source_name, object_id, "camera name does not match camera frame")
            return
        if object_id not in self.objects:
            self.reject(source_name, object_id, "object is not in the registry")
            return
        key = (source_name, object_id)
        if record.get("tracking_status") != "TRACKING" or record.get("pose") is None:
            self.reject(
                source_name,
                object_id,
                record.get("validation_reason", "vision reported LOST"),
            )
            return

        expected_category = str(self.objects[object_id].get("category", ""))
        if str(record.get("category", "")) != expected_category:
            self.reject(source_name, object_id, "category does not match registry")
            return
        timestamp_ns = int(record["timestamp"])
        age_ns = time.time_ns() - timestamp_ns
        if age_ns > self.max_pose_age_ns:
            self.reject(
                source_name, object_id, f"stale packet ({age_ns / 1e9:.3f} s old)"
            )
            return
        if age_ns < -self.max_future_ns:
            self.reject(source_name, object_id, "packet timestamp is in the future")
            return

        frame_number = int(record["frame_number"])
        if frame_number <= self.last_frame_number[key]:
            last_received = self.last_receive_monotonic[key]
            if last_received is None or time.monotonic() - last_received <= self.stale_timeout_sec:
                self.reject(source_name, object_id, "duplicate or out-of-order frame")
                return
            self.get_logger().info(
                f"Accepting restarted frame sequence for {source_name}/{object_id}"
            )

        position = np.asarray(record["pose"]["position"], dtype=np.float64)
        quaternion = np.asarray(record["pose"]["quaternion"], dtype=np.float64)
        if position.shape != (3,) or quaternion.shape != (4,):
            self.reject(source_name, object_id, "pose dimensions are invalid")
            return
        if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
            self.reject(source_name, object_id, "pose contains non-finite values")
            return
        if not 0.99 <= np.linalg.norm(quaternion) <= 1.01:
            self.reject(source_name, object_id, "quaternion is not normalized")
            return

        message = PoseStamped()
        message.header.frame_id = camera_frame
        message.header.stamp.sec = timestamp_ns // 1_000_000_000
        message.header.stamp.nanosec = timestamp_ns % 1_000_000_000
        message.pose.position.x = float(position[0])
        message.pose.position.y = float(position[1])
        message.pose.position.z = float(position[2])
        message.pose.orientation.x = float(quaternion[0])
        message.pose.orientation.y = float(quaternion[1])
        message.pose.orientation.z = float(quaternion[2])
        message.pose.orientation.w = float(quaternion[3])
        self.pose_publishers[key].publish(message)
        self.publish_valid(key, True)
        self.last_frame_number[key] = frame_number
        self.last_receive_monotonic[key] = time.monotonic()

    def check_stale_objects(self):
        now = time.monotonic()
        for key, received_at in self.last_receive_monotonic.items():
            if received_at is not None and now - received_at > self.stale_timeout_sec:
                self.publish_valid(key, False)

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


if __name__ == "__main__":
    main()
