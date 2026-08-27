import os
import time

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped TF conversion
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .transforms import quaternion_xyzw_to_matrix, rotation_distance_degrees


def expand_path(path):
    expanded = os.path.abspath(os.path.expanduser(os.path.expandvars(path)))
    if "$" in expanded:
        raise ValueError(f"Unresolved environment variable in path: {path}")
    return expanded


def load_registry(path):
    with open(expand_path(path), "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    objects = data.get("objects", {})
    if not isinstance(objects, dict) or not objects:
        raise ValueError("Robot object registry must contain a non-empty objects map")
    return objects


class PoseReceiver(Node):
    """Validate ROS camera poses, transform them to the FR3 base, and publish TF."""

    def __init__(self):
        super().__init__("foundationpose_pose_receiver")
        self.declare_parameter("base_frame", "fr3_link0")
        self.declare_parameter("expected_camera_frame", "camera_color_optical_frame")
        self.declare_parameter("object_registry", "")
        self.declare_parameter("required_consecutive_valid", 3)
        self.declare_parameter("max_pose_age_sec", 0.35)
        self.declare_parameter("max_future_sec", 0.10)
        self.declare_parameter("stale_timeout_sec", 0.50)
        self.declare_parameter("workspace_min", [-1.0, -1.0, -0.05])
        self.declare_parameter("workspace_max", [1.0, 1.0, 1.5])
        self.declare_parameter("max_translation_jump_m", 0.20)
        self.declare_parameter("max_rotation_jump_deg", 75.0)

        self.base_frame = self.get_parameter("base_frame").value
        self.expected_camera_frame = str(
            self.get_parameter("expected_camera_frame").value
        )
        self.required_consecutive_valid = int(
            self.get_parameter("required_consecutive_valid").value
        )
        if not self.expected_camera_frame:
            raise ValueError("expected_camera_frame cannot be empty")
        if self.required_consecutive_valid < 1:
            raise ValueError("required_consecutive_valid must be at least 1")
        registry_path = self.get_parameter("object_registry").value
        if not registry_path:
            raise ValueError("object_registry ROS parameter is required")
        self.objects = load_registry(registry_path)
        self.max_pose_age_ns = int(
            self.get_parameter("max_pose_age_sec").value * 1_000_000_000
        )
        self.max_future_ns = int(
            self.get_parameter("max_future_sec").value * 1_000_000_000
        )
        self.stale_timeout_sec = self.get_parameter("stale_timeout_sec").value
        self.workspace_min = np.asarray(
            self.get_parameter("workspace_min").value, dtype=np.float64
        )
        self.workspace_max = np.asarray(
            self.get_parameter("workspace_max").value, dtype=np.float64
        )
        self.max_translation_jump_m = self.get_parameter(
            "max_translation_jump_m"
        ).value
        self.max_rotation_jump_deg = self.get_parameter(
            "max_rotation_jump_deg"
        ).value
        if self.workspace_min.shape != (3,) or self.workspace_max.shape != (3,):
            raise ValueError("workspace_min and workspace_max must each contain 3 values")

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.base_publishers = {}
        self.valid_publishers = {}
        self.pose_subscriptions = []
        self.valid_subscriptions = []
        validity_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for object_id in self.objects:
            prefix = f"foundationpose/objects/{object_id}"
            self.base_publishers[object_id] = self.create_publisher(
                PoseStamped, f"{prefix}/pose_base", 10
            )
            self.valid_publishers[object_id] = self.create_publisher(
                Bool, f"{prefix}/valid", validity_qos
            )
            self.pose_subscriptions.append(
                self.create_subscription(
                    PoseStamped,
                    f"{prefix}/pose_camera",
                    lambda message, oid=object_id: self.process_pose(oid, message),
                    10,
                )
            )
            self.valid_subscriptions.append(
                self.create_subscription(
                    Bool,
                    f"{prefix}/valid_vision",
                    lambda message, oid=object_id: self.process_vision_valid(oid, message),
                    validity_qos,
                )
            )

        self.last_timestamp_ns = {}
        self.last_base_pose = {}
        self.last_receive_monotonic = {}
        self.valid_state = {object_id: None for object_id in self.objects}
        self.vision_valid = {object_id: False for object_id in self.objects}
        self.consecutive_valid = {object_id: 0 for object_id in self.objects}
        self.create_timer(0.05, self.check_stale_objects)
        self.get_logger().info(
            f"Validating ROS 2 FoundationPose topics in target frame {self.base_frame}"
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
        self.consecutive_valid[object_id] = 0
        self.publish_valid(object_id, False)
        self.get_logger().warning(f"Rejected {object_id} pose: {reason}")

    def process_vision_valid(self, object_id, message):
        self.vision_valid[object_id] = bool(message.data)
        if not message.data:
            self.consecutive_valid[object_id] = 0
            self.publish_valid(object_id, False)

    def process_pose(self, object_id, camera_pose):
        if camera_pose.header.frame_id != self.expected_camera_frame:
            self.reject(
                object_id,
                f"unexpected camera frame '{camera_pose.header.frame_id}'",
            )
            return
        timestamp_ns = (
            int(camera_pose.header.stamp.sec) * 1_000_000_000
            + int(camera_pose.header.stamp.nanosec)
        )
        age_ns = time.time_ns() - timestamp_ns
        if age_ns > self.max_pose_age_ns:
            self.reject(object_id, f"stale pose ({age_ns / 1e9:.3f} s old)")
            return
        if age_ns < -self.max_future_ns:
            self.reject(object_id, "pose timestamp is in the future; synchronize clocks")
            return
        if timestamp_ns <= self.last_timestamp_ns.get(object_id, -1):
            self.reject(object_id, "duplicate or out-of-order timestamp")
            return

        try:
            base_pose = self.tf_buffer.transform(
                camera_pose,
                self.base_frame,
                timeout=Duration(seconds=0.05),
            )
        except TransformException as error:
            self.reject(object_id, f"TF transform unavailable: {error}")
            return

        position = np.array(
            [
                base_pose.pose.position.x,
                base_pose.pose.position.y,
                base_pose.pose.position.z,
            ],
            dtype=np.float64,
        )
        quaternion = np.array(
            [
                base_pose.pose.orientation.x,
                base_pose.pose.orientation.y,
                base_pose.pose.orientation.z,
                base_pose.pose.orientation.w,
            ],
            dtype=np.float64,
        )
        if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
            self.reject(object_id, "transformed pose contains non-finite values")
            return
        if np.any(position < self.workspace_min) or np.any(position > self.workspace_max):
            self.reject(object_id, f"pose is outside configured workspace: {position}")
            return

        rotation = quaternion_xyzw_to_matrix(quaternion)
        previous = self.last_base_pose.get(object_id)
        if previous is not None:
            translation_jump = np.linalg.norm(position - previous[0])
            rotation_jump = rotation_distance_degrees(previous[1], rotation)
            if translation_jump > self.max_translation_jump_m:
                self.reject(object_id, f"translation jump {translation_jump:.3f} m")
                return
            if rotation_jump > self.max_rotation_jump_deg:
                self.reject(object_id, f"rotation jump {rotation_jump:.1f} deg")
                return

        self.last_timestamp_ns[object_id] = timestamp_ns
        self.last_base_pose[object_id] = (position, rotation)
        self.last_receive_monotonic[object_id] = time.monotonic()
        self.consecutive_valid[object_id] += 1
        if self.consecutive_valid[object_id] < self.required_consecutive_valid:
            self.publish_valid(object_id, False)
            return

        self.base_publishers[object_id].publish(base_pose)
        self.publish_object_tf(object_id, base_pose)
        self.publish_valid(object_id, True)

    def publish_object_tf(self, object_id, pose):
        transform = TransformStamped()
        transform.header = pose.header
        transform.header.frame_id = self.base_frame
        transform.child_frame_id = self.objects[object_id].get(
            "tf_frame", f"tracked_{object_id}"
        )
        transform.transform.translation.x = pose.pose.position.x
        transform.transform.translation.y = pose.pose.position.y
        transform.transform.translation.z = pose.pose.position.z
        transform.transform.rotation = pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def check_stale_objects(self):
        now = time.monotonic()
        for object_id, received_at in list(self.last_receive_monotonic.items()):
            if now - received_at > self.stale_timeout_sec:
                self.consecutive_valid[object_id] = 0
                self.publish_valid(object_id, False)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PoseReceiver()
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
