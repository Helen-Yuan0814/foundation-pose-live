import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


class StaticCalibrationPublisher(Node):
    def __init__(self):
        super().__init__("foundationpose_static_calibration")
        self.declare_parameter("calibration_file", "")
        calibration_file = os.path.abspath(
            os.path.expanduser(
                os.path.expandvars(self.get_parameter("calibration_file").value)
            )
        )
        if not calibration_file:
            raise ValueError("calibration_file ROS parameter is required")
        with open(calibration_file, "r", encoding="utf-8") as stream:
            calibration = yaml.safe_load(stream) or {}
        if not calibration.get("calibrated", False):
            raise RuntimeError(
                f"Calibration file is not approved for use: {calibration_file}"
            )

        translation = calibration["translation"]
        quaternion = calibration["quaternion_xyzw"]
        if len(translation) != 3 or len(quaternion) != 4:
            raise ValueError("Calibration translation/quaternion dimensions are invalid")
        translation = np.asarray(translation, dtype=np.float64)
        quaternion = np.asarray(quaternion, dtype=np.float64)
        if not np.isfinite(translation).all() or not np.isfinite(quaternion).all():
            raise ValueError("Calibration contains non-finite values")
        quaternion_norm = float(np.linalg.norm(quaternion))
        if not 0.999 <= quaternion_norm <= 1.001:
            raise ValueError(
                f"Calibration quaternion is not normalized (norm={quaternion_norm:.6f})"
            )
        if calibration["parent_frame"] == calibration["child_frame"]:
            raise ValueError("Calibration parent and child frames must differ")

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = calibration["parent_frame"]
        transform.child_frame_id = calibration["child_frame"]
        transform.transform.translation.x = float(translation[0])
        transform.transform.translation.y = float(translation[1])
        transform.transform.translation.z = float(translation[2])
        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])

        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(transform)
        self.get_logger().info(
            f"Publishing calibrated {transform.header.frame_id} -> "
            f"{transform.child_frame_id} from {calibration_file}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StaticCalibrationPublisher()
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
