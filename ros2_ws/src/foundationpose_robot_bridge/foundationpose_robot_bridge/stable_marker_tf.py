import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def _normalized_quaternion(transform):
    rotation = transform.rotation
    quaternion = np.array(
        [rotation.x, rotation.y, rotation.z, rotation.w], dtype=np.float64
    )
    norm = np.linalg.norm(quaternion)
    if norm == 0.0:
        raise ValueError("marker transform contains a zero quaternion")
    return quaternion / norm


def _average_quaternion(quaternions):
    reference = quaternions[0]
    aligned = [q if np.dot(q, reference) >= 0.0 else -q for q in quaternions]
    average = np.sum(aligned, axis=0)
    return average / np.linalg.norm(average)


def _angular_distance_degrees(first, second):
    cosine = np.clip(abs(np.dot(first, second)), 0.0, 1.0)
    return math.degrees(2.0 * math.acos(cosine))


class StableMarkerTransform(Node):
    def __init__(self):
        super().__init__("stable_marker_tf")
        self.declare_parameter("camera_frame", "camera_color_optical_frame")
        self.declare_parameter("source_marker_frame", "marker_0")
        self.declare_parameter("filtered_marker_frame", "marker_0_filtered")
        self.declare_parameter("window_size", 15)
        self.declare_parameter("max_translation_std_m", 0.005)
        self.declare_parameter("max_rotation_deviation_deg", 2.0)

        self.camera_frame = self.get_parameter("camera_frame").value
        self.source_marker_frame = self.get_parameter("source_marker_frame").value
        self.filtered_marker_frame = self.get_parameter("filtered_marker_frame").value
        self.window_size = int(self.get_parameter("window_size").value)
        self.max_translation_std_m = float(
            self.get_parameter("max_translation_std_m").value
        )
        self.max_rotation_deviation_deg = float(
            self.get_parameter("max_rotation_deviation_deg").value
        )
        if self.window_size < 3:
            raise ValueError("window_size must be at least 3")

        self.buffer = Buffer(cache_time=Duration(seconds=2.0), node=self)
        self.listener = TransformListener(self.buffer, self, spin_thread=True)
        self.broadcaster = TransformBroadcaster(self)
        self.samples = deque(maxlen=self.window_size)
        self.last_source_stamp_ns = None
        self.last_unstable_log_ns = 0
        self.create_timer(1.0 / 30.0, self._update)

        self.get_logger().info(
            f"Filtering {self.camera_frame} -> {self.source_marker_frame} as "
            f"{self.filtered_marker_frame} over {self.window_size} detections"
        )

    def _update(self):
        try:
            raw = self.buffer.lookup_transform(
                self.camera_frame,
                self.source_marker_frame,
                Time(),
                timeout=Duration(seconds=0.02),
            )
        except TransformException:
            self.samples.clear()
            self.last_source_stamp_ns = None
            return

        stamp_ns = raw.header.stamp.sec * 1_000_000_000 + raw.header.stamp.nanosec
        if stamp_ns == self.last_source_stamp_ns:
            return
        self.last_source_stamp_ns = stamp_ns

        translation = raw.transform.translation
        position = np.array(
            [translation.x, translation.y, translation.z], dtype=np.float64
        )
        try:
            quaternion = _normalized_quaternion(raw.transform)
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        self.samples.append((position, quaternion))

        if len(self.samples) < self.window_size:
            return

        positions = np.array([sample[0] for sample in self.samples])
        quaternions = [sample[1] for sample in self.samples]
        mean_position = positions.mean(axis=0)
        mean_quaternion = _average_quaternion(quaternions)
        translation_std = float(
            np.sqrt(np.mean(np.sum((positions - mean_position) ** 2, axis=1)))
        )
        max_rotation_deviation = max(
            _angular_distance_degrees(q, mean_quaternion) for q in quaternions
        )

        if (
            translation_std > self.max_translation_std_m
            or max_rotation_deviation > self.max_rotation_deviation_deg
        ):
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self.last_unstable_log_ns > 2_000_000_000:
                self.get_logger().warning(
                    "Marker pose is not stable: translation RMS "
                    f"{translation_std * 1000.0:.1f} mm, maximum rotation deviation "
                    f"{max_rotation_deviation:.2f} deg"
                )
                self.last_unstable_log_ns = now_ns
            return

        filtered = TransformStamped()
        filtered.header.stamp = self.get_clock().now().to_msg()
        filtered.header.frame_id = self.camera_frame
        filtered.child_frame_id = self.filtered_marker_frame
        filtered.transform.translation.x = float(mean_position[0])
        filtered.transform.translation.y = float(mean_position[1])
        filtered.transform.translation.z = float(mean_position[2])
        filtered.transform.rotation.x = float(mean_quaternion[0])
        filtered.transform.rotation.y = float(mean_quaternion[1])
        filtered.transform.rotation.z = float(mean_quaternion[2])
        filtered.transform.rotation.w = float(mean_quaternion[3])
        self.broadcaster.sendTransform(filtered)


def main(args=None):
    rclpy.init(args=args)
    node = StableMarkerTransform()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
