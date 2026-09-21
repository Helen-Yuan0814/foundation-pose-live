import os
import time
from collections import deque

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped TF conversion
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .pose_fusion import prioritize_trusted_source, select_or_fuse_candidates
from .pose_motion import predict_pose
from .transforms import (
    align_axial_z_rotation_to_reference,
    axial_z_rotation_distance_degrees,
    matrix_to_quaternion_xyzw,
    quaternion_xyzw_to_matrix,
    rotation_distance_degrees,
)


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
    """Transform camera poses to the FR3 base and fuse redundant cameras."""

    def __init__(self):
        super().__init__("foundationpose_pose_receiver")
        self.declare_parameter("base_frame", "fr3_link0")
        self.declare_parameter("expected_camera_frame", "camera_color_optical_frame")
        self.declare_parameter("camera_source_names", [""])
        self.declare_parameter("camera_frames", [""])
        self.declare_parameter("object_registry", "")
        self.declare_parameter("required_consecutive_valid", 3)
        self.declare_parameter("max_pose_age_sec", 0.35)
        self.declare_parameter("max_future_sec", 0.10)
        self.declare_parameter("stale_timeout_sec", 0.50)
        self.declare_parameter("workspace_min", [-1.0, -1.0, -0.05])
        self.declare_parameter("workspace_max", [1.0, 1.0, 1.5])
        self.declare_parameter("max_translation_jump_m", 0.20)
        self.declare_parameter("max_rotation_jump_deg", 75.0)
        self.declare_parameter("stability_translation_scale_m", 0.01)
        self.declare_parameter("stability_rotation_scale_deg", 5.0)
        self.declare_parameter("stability_ema_alpha", 0.25)
        self.declare_parameter("max_stability_score", 3.0)
        self.declare_parameter("fusion_translation_agreement_m", 0.03)
        self.declare_parameter("fusion_rotation_agreement_deg", 10.0)
        self.declare_parameter("fusion_weight_floor", 0.05)
        self.declare_parameter("source_switch_translation_m", 0.03)
        self.declare_parameter("source_switch_rotation_deg", 20.0)
        # Disabled by default; dual-camera deployments explicitly allow a new
        # stable observation after an extended gap in accepted output.
        self.declare_parameter("reacquire_after_sec", 0.0)
        self.declare_parameter("reacquire_min_samples", 5)
        self.declare_parameter("reacquire_min_span_sec", 0.5)
        self.declare_parameter("reacquire_translation_m", 0.01)
        self.declare_parameter("reacquire_rotation_deg", 10.0)

        self.base_frame = self.get_parameter("base_frame").value
        expected_camera_frame = str(self.get_parameter("expected_camera_frame").value)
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
            if len(set(source_names)) != len(source_names):
                raise ValueError("camera_source_names must be unique")
            if len(set(camera_frames)) != len(camera_frames):
                raise ValueError("camera_frames must be unique")
            self.camera_sources = dict(zip(source_names, camera_frames))
        else:
            if not expected_camera_frame:
                raise ValueError("expected_camera_frame cannot be empty")
            self.camera_sources = {"camera": expected_camera_frame}

        self.required_consecutive_valid = int(
            self.get_parameter("required_consecutive_valid").value
        )
        if self.required_consecutive_valid < 1:
            raise ValueError("required_consecutive_valid must be at least 1")
        registry_path = self.get_parameter("object_registry").value
        if not registry_path:
            raise ValueError("object_registry ROS parameter is required")
        self.objects = load_registry(registry_path)
        for object_id, object_config in self.objects.items():
            symmetry = str(object_config.get("rotation_symmetry", "none"))
            if symmetry not in ("none", "axial_z"):
                raise ValueError(
                    f"Unsupported rotation_symmetry '{symmetry}' for {object_id}"
                )
            trusted_source = str(object_config.get("trusted_source", "")).strip()
            if (
                self.multi_source
                and trusted_source
                and trusted_source not in self.camera_sources
            ):
                raise ValueError(
                    f"trusted_source '{trusted_source}' for {object_id} is not "
                    "in camera_source_names"
                )
        self.max_pose_age_ns = int(
            self.get_parameter("max_pose_age_sec").value * 1_000_000_000
        )
        self.max_future_ns = int(
            self.get_parameter("max_future_sec").value * 1_000_000_000
        )
        self.stale_timeout_sec = float(self.get_parameter("stale_timeout_sec").value)
        self.workspace_min = np.asarray(
            self.get_parameter("workspace_min").value, dtype=np.float64
        )
        self.workspace_max = np.asarray(
            self.get_parameter("workspace_max").value, dtype=np.float64
        )
        self.max_translation_jump_m = float(
            self.get_parameter("max_translation_jump_m").value
        )
        self.max_rotation_jump_deg = float(
            self.get_parameter("max_rotation_jump_deg").value
        )
        self.stability_translation_scale_m = float(
            self.get_parameter("stability_translation_scale_m").value
        )
        self.stability_rotation_scale_deg = float(
            self.get_parameter("stability_rotation_scale_deg").value
        )
        self.stability_ema_alpha = float(
            self.get_parameter("stability_ema_alpha").value
        )
        self.max_stability_score = float(
            self.get_parameter("max_stability_score").value
        )
        self.fusion_translation_agreement_m = float(
            self.get_parameter("fusion_translation_agreement_m").value
        )
        self.fusion_rotation_agreement_deg = float(
            self.get_parameter("fusion_rotation_agreement_deg").value
        )
        self.fusion_weight_floor = float(
            self.get_parameter("fusion_weight_floor").value
        )
        self.source_switch_translation_m = float(
            self.get_parameter("source_switch_translation_m").value
        )
        self.source_switch_rotation_deg = float(
            self.get_parameter("source_switch_rotation_deg").value
        )
        self.reacquire_after_sec = float(self.get_parameter("reacquire_after_sec").value)
        self.reacquire_min_samples = int(self.get_parameter("reacquire_min_samples").value)
        self.reacquire_min_span_sec = float(self.get_parameter("reacquire_min_span_sec").value)
        self.reacquire_translation_m = float(self.get_parameter("reacquire_translation_m").value)
        self.reacquire_rotation_deg = float(self.get_parameter("reacquire_rotation_deg").value)
        if self.workspace_min.shape != (3,) or self.workspace_max.shape != (3,):
            raise ValueError("workspace_min and workspace_max must each contain 3 values")
        if self.stability_translation_scale_m <= 0.0:
            raise ValueError("stability_translation_scale_m must be positive")
        if self.stability_rotation_scale_deg <= 0.0:
            raise ValueError("stability_rotation_scale_deg must be positive")
        if not 0.0 < self.stability_ema_alpha <= 1.0:
            raise ValueError("stability_ema_alpha must be in (0, 1]")
        if self.max_stability_score < 0.0:
            raise ValueError("max_stability_score must be non-negative")
        if self.fusion_translation_agreement_m < 0.0:
            raise ValueError("fusion_translation_agreement_m must be non-negative")
        if self.fusion_rotation_agreement_deg < 0.0:
            raise ValueError("fusion_rotation_agreement_deg must be non-negative")
        if self.fusion_weight_floor <= 0.0:
            raise ValueError("fusion_weight_floor must be positive")
        if self.source_switch_translation_m < 0.0:
            raise ValueError("source_switch_translation_m must be non-negative")
        if self.source_switch_rotation_deg < 0.0:
            raise ValueError("source_switch_rotation_deg must be non-negative")
        if not np.isfinite(self.reacquire_after_sec) or self.reacquire_after_sec < 0:
            raise ValueError("reacquire_after_sec must be finite and non-negative")
        if self.reacquire_after_sec and self.reacquire_after_sec < self.stale_timeout_sec:
            raise ValueError("reacquire_after_sec must be at least stale_timeout_sec")
        if self.reacquire_min_samples < 3:
            raise ValueError("reacquire_min_samples must be at least 3")
        for name in ("reacquire_min_span_sec", "reacquire_translation_m", "reacquire_rotation_deg"):
            if not np.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be finite and positive")

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.base_publishers = {}
        self.valid_publishers = {}
        self.source_publishers = {}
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
            self.source_publishers[object_id] = self.create_publisher(
                String, f"{prefix}/fusion_source", 10
            )
            for source_name in self.camera_sources:
                source_prefix = (
                    f"foundationpose/sources/{source_name}/objects/{object_id}"
                    if self.multi_source
                    else prefix
                )
                self.pose_subscriptions.append(
                    self.create_subscription(
                        PoseStamped,
                        f"{source_prefix}/pose_camera",
                        lambda message, source=source_name, oid=object_id: self.process_pose(
                            source, oid, message
                        ),
                        10,
                    )
                )
                self.valid_subscriptions.append(
                    self.create_subscription(
                        Bool,
                        f"{source_prefix}/valid_vision",
                        lambda message, source=source_name, oid=object_id: self.process_vision_valid(
                            source, oid, message
                        ),
                        validity_qos,
                    )
                )

        keys = [
            (source_name, object_id)
            for source_name in self.camera_sources
            for object_id in self.objects
        ]
        self.last_timestamp_ns = {key: -1 for key in keys}
        self.source_poses = {key: None for key in keys}
        self.previous_source_poses = {key: None for key in keys}
        self.last_receive_monotonic = {key: None for key in keys}
        self.vision_valid = {key: False for key in keys}
        self.consecutive_valid = {key: 0 for key in keys}
        self.stability_scores = {key: 0.0 for key in keys}
        self.reacquisition_samples = {key: deque(maxlen=120) for key in keys}
        self.last_fused_pose = {}
        self.last_fused_timestamp_ns = {}
        self.last_fused_receive_monotonic = {}
        self.last_fused_source = {}
        self.fused_motion_history = {}
        self.valid_state = {object_id: None for object_id in self.objects}
        self.create_timer(0.05, self.check_stale_objects)
        self.get_logger().info(
            f"Fusing {len(self.camera_sources)} FoundationPose source(s) in "
            f"target frame {self.base_frame}: {self.camera_sources}"
        )
        for object_id in self.objects:
            self.publish_valid(object_id, False)

    def publish_valid(self, object_id, valid):
        # Ordinary (VOLATILE) subscribers do not receive the retained sample
        # when joining a TRANSIENT_LOCAL publisher. Publish validity alongside
        # every newly accepted pose, even if the state has not changed. Never
        # re-stamp/re-publish an old pose merely to provide this heartbeat.
        self.valid_state[object_id] = valid
        message = Bool()
        message.data = valid
        self.valid_publishers[object_id].publish(message)

    def reject_source(self, source_name, object_id, reason):
        key = (source_name, object_id)
        self.consecutive_valid[key] = 0
        self.source_poses[key] = None
        self.previous_source_poses[key] = None
        self.reacquisition_samples[key].clear()
        self.get_logger().warning(f"Rejected {source_name}/{object_id} pose: {reason}")
        self.publish_fused(object_id)

    def rotation_distance(self, object_id, first, second):
        symmetry = self.objects[object_id].get("rotation_symmetry", "none")
        if symmetry == "axial_z":
            return axial_z_rotation_distance_degrees(first, second)
        return rotation_distance_degrees(first, second)

    def process_vision_valid(self, source_name, object_id, message):
        key = (source_name, object_id)
        self.vision_valid[key] = bool(message.data)
        if not message.data:
            self.consecutive_valid[key] = 0
            self.source_poses[key] = None
            self.previous_source_poses[key] = None
            self.reacquisition_samples[key].clear()
            self.publish_fused(object_id)

    def process_pose(self, source_name, object_id, camera_pose):
        key = (source_name, object_id)
        expected_frame = self.camera_sources[source_name]
        if camera_pose.header.frame_id != expected_frame:
            self.reject_source(
                source_name,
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
            self.reject_source(
                source_name, object_id, f"stale pose ({age_ns / 1e9:.3f} s old)"
            )
            return
        if age_ns < -self.max_future_ns:
            self.reject_source(source_name, object_id, "pose timestamp is in the future")
            return
        if timestamp_ns <= self.last_timestamp_ns[key]:
            self.reject_source(source_name, object_id, "duplicate or out-of-order timestamp")
            return

        try:
            base_pose = self.tf_buffer.transform(
                camera_pose, self.base_frame, timeout=Duration(seconds=0.05)
            )
        except TransformException as error:
            self.reject_source(
                source_name, object_id, f"TF transform unavailable: {error}"
            )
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
            self.reject_source(
                source_name, object_id, "transformed pose contains non-finite values"
            )
            return
        quaternion_norm = np.linalg.norm(quaternion)
        if not 0.99 <= quaternion_norm <= 1.01:
            self.reject_source(source_name, object_id, "quaternion is not normalized")
            return
        if np.any(position < self.workspace_min) or np.any(position > self.workspace_max):
            self.reject_source(
                source_name,
                object_id,
                f"pose is outside configured workspace: {position}",
            )
            return

        quaternion = quaternion / quaternion_norm
        rotation = quaternion_xyzw_to_matrix(quaternion)
        received_at = time.monotonic()
        last_received = self.last_receive_monotonic[key]
        if last_received is not None and received_at - last_received > self.stale_timeout_sec:
            # Expire here as well as in the timer: a returning camera callback
            # can run before the stale timer after an occlusion or slow frame.
            self.source_poses[key] = None
            self.previous_source_poses[key] = None
            self.consecutive_valid[key] = 0
            self.reacquisition_samples[key].clear()
        previous = self.source_poses[key]
        if previous is not None:
            translation_jump = np.linalg.norm(position - previous["position"])
            rotation_jump = self.rotation_distance(
                object_id, previous["rotation"], rotation
            )
            if translation_jump > self.max_translation_jump_m:
                self.reject_source(
                    source_name,
                    object_id,
                    f"translation jump {translation_jump:.3f} m",
                )
                return
            if rotation_jump > self.max_rotation_jump_deg:
                self.reject_source(
                    source_name,
                    object_id,
                    f"rotation jump {rotation_jump:.1f} deg",
                )
                return
            # Smooth translation/rotation is motion, not jitter. Score the
            # error against a short-horizon prediction, retaining hard jumps.
            prediction = predict_pose(self.previous_source_poses[key], previous, timestamp_ns)
            if prediction is None:
                innovation = 0.0
            else:
                innovation = (
                    np.linalg.norm(position - prediction[0]) / self.stability_translation_scale_m
                    + self.rotation_distance(object_id, prediction[1], rotation)
                    / self.stability_rotation_scale_deg
                )
            alpha = self.stability_ema_alpha
            self.stability_scores[key] = (
                (1.0 - alpha) * self.stability_scores[key] + alpha * innovation
            )
        else:
            self.stability_scores[key] = 0.0

        self.last_timestamp_ns[key] = timestamp_ns
        self.last_receive_monotonic[key] = received_at
        self.previous_source_poses[key] = previous
        if previous is not None and self.objects[object_id].get("rotation_symmetry") == "axial_z":
            rotation = align_axial_z_rotation_to_reference(rotation, previous["rotation"])
            quaternion = matrix_to_quaternion_xyzw(rotation)
        self.source_poses[key] = {
            "position": position,
            "quaternion": quaternion,
            "rotation": rotation,
            "timestamp_ns": timestamp_ns,
        }
        self.consecutive_valid[key] += 1
        if self.reacquire_after_sec:
            samples = self.reacquisition_samples[key]
            # Bound memory/time and require a stationary cluster, rather than
            # accepting smooth but wrong motion just because its EMA is low.
            window_sec = max(self.stale_timeout_sec, 2 * self.reacquire_min_span_sec)
            while samples and received_at - samples[0]["received_at"] > window_sec:
                samples.popleft()
            if any(
                np.linalg.norm(position - sample["position"]) > self.reacquire_translation_m
                or self.rotation_distance(object_id, sample["rotation"], rotation)
                > self.reacquire_rotation_deg
                for sample in samples
            ):
                samples.clear()
            samples.append(dict(self.source_poses[key], received_at=received_at))
        self.publish_fused(object_id)

    def can_reacquire(self, object_id, selected_sources):
        """Require a fresh stationary window before replacing an old reference.

        This never publishes a prediction or authorizes a stale sample. Normal
        handoff checks still apply while accepted output is recent. Keep the
        last timestamp watermark even when the spatial reference is replaced.
        """
        if not self.reacquire_after_sec:
            return False
        last_received = self.last_fused_receive_monotonic.get(object_id)
        if last_received is None or time.monotonic() - last_received < self.reacquire_after_sec:
            return False
        watermark = self.last_fused_timestamp_ns[object_id]
        for source in selected_sources:
            samples = [sample for sample in self.reacquisition_samples[(source, object_id)]
                       if sample["timestamp_ns"] > watermark
                       and sample["received_at"] > last_received]
            if len(samples) < self.reacquire_min_samples:
                return False
            age_ns = time.time_ns() - samples[-1]["timestamp_ns"]
            if age_ns > self.max_pose_age_ns or age_ns < -self.max_future_ns:
                return False
            if (samples[-1]["timestamp_ns"] - samples[0]["timestamp_ns"]) / 1e9 < self.reacquire_min_span_sec:
                return False
            if samples[-1]["received_at"] - samples[0]["received_at"] < self.reacquire_min_span_sec:
                return False
        return True

    def eligible_sources(self, object_id):
        now = time.monotonic()
        eligible = []
        for source_name in self.camera_sources:
            key = (source_name, object_id)
            received_at = self.last_receive_monotonic[key]
            if (
                self.vision_valid[key]
                and self.source_poses[key] is not None
                and received_at is not None
                and now - received_at <= self.stale_timeout_sec
                and self.consecutive_valid[key] >= self.required_consecutive_valid
                and self.stability_scores[key] <= self.max_stability_score
            ):
                eligible.append(source_name)
        return eligible

    def continuity_rejection(self, object_id, source_label, position, rotation, timestamp_ns):
        """Explain a jump/handoff rejection against the last accepted output."""
        previous = self.last_fused_pose.get(object_id)
        if previous is None:
            return None
        translation_jump = np.linalg.norm(position - previous[0])
        rotation_jump = self.rotation_distance(object_id, previous[1], rotation)
        previous_source = self.last_fused_source.get(object_id)
        if previous_source is not None and source_label != previous_source:
            distance, angle = translation_jump, rotation_jump
            history = self.fused_motion_history.get(object_id, [])
            prediction = predict_pose(*history, timestamp_ns) if len(history) == 2 else None
            # Measured agreement wins over a noisy extrapolation. Prediction
            # only checks continuity; it is never published as an observation.
            if prediction is not None and (
                distance > self.source_switch_translation_m
                or angle > self.source_switch_rotation_deg
            ):
                distance = np.linalg.norm(position - prediction[0])
                angle = self.rotation_distance(object_id, prediction[1], rotation)
            if distance > self.source_switch_translation_m or angle > self.source_switch_rotation_deg:
                return (f"Blocked {object_id} source switch {previous_source} -> "
                        f"{source_label}: handoff reference differs by "
                        f"{distance:.3f} m and {angle:.1f} deg")
        if translation_jump > self.max_translation_jump_m or rotation_jump > self.max_rotation_jump_deg:
            return (f"Rejected fused {object_id} pose: translation jump "
                    f"{translation_jump:.3f} m, rotation jump {rotation_jump:.1f} deg")
        return None

    def publish_fused(self, object_id):
        candidates = self.eligible_sources(object_id)
        if not candidates:
            self.publish_valid(object_id, False)
            return
        trusted_source = str(
            self.objects[object_id].get("trusted_source", "")
        ).strip()
        if trusted_source in candidates:
            reference = self.source_poses[(trusted_source, object_id)]
            for other in candidates:
                if other == trusted_source:
                    continue
                backup = self.source_poses[(other, object_id)]
                # Report disagreement even when trusted-source selection would
                # otherwise hide the backup from the fusion diagnostics.
                if abs(reference["timestamp_ns"] - backup["timestamp_ns"]) > 100_000_000:
                    continue
                distance = np.linalg.norm(reference["position"] - backup["position"])
                angle = self.rotation_distance(object_id, reference["rotation"], backup["rotation"])
                if distance > self.source_switch_translation_m or angle > self.source_switch_rotation_deg:
                    self.get_logger().warning(
                        f"{object_id} backup alignment not ready: {trusted_source}/{other} "
                        f"differ by {distance:.3f} m and {angle:.1f} deg; "
                        "verify calibration and both tracking overlays before handoff",
                        throttle_duration_sec=2.0,
                    )
        if self.multi_source:
            active_source = self.last_fused_source.get(object_id)
            keep_active = False
            if trusted_source in candidates and active_source in candidates and active_source != trusted_source:
                preferred = self.source_poses[(trusted_source, object_id)]
                active = self.source_poses[(active_source, object_id)]
                preferred_rejection = self.continuity_rejection(
                    object_id, trusted_source, preferred["position"],
                    preferred["rotation"], preferred["timestamp_ns"])
                keep_active = bool(preferred_rejection) and self.continuity_rejection(
                    object_id, active_source, active["position"],
                    active["rotation"], active["timestamp_ns"]) is None
                if keep_active:
                    self.get_logger().warning(
                        f"{preferred_rejection}; continuing fresh {active_source} observations",
                        throttle_duration_sec=2.0,
                    )
            candidates = [active_source] if keep_active else prioritize_trusted_source(
                candidates, trusted_source, active_source is not None)
        if not candidates:
            # Establish the initial reference pose from the configured trusted
            # camera. Otherwise whichever camera reaches the consecutive-valid
            # threshold first can become the reference and make the trusted
            # camera look like an unsafe source switch a few milliseconds later.
            self.publish_valid(object_id, False)
            return
        fusion_candidates = {}
        for source in candidates:
            pose = self.source_poses[(source, object_id)]
            fusion_candidates[source] = {
                "position": pose["position"],
                "quaternion": pose["quaternion"],
                "stability_score": self.stability_scores[(source, object_id)],
            }
        position, quaternion, source_label, disagreements = select_or_fuse_candidates(
            fusion_candidates,
            self.fusion_translation_agreement_m,
            self.fusion_rotation_agreement_deg,
            self.fusion_weight_floor,
        )
        for best_source, source_name, translation, rotation in disagreements:
            self.get_logger().warning(
                f"{object_id} camera disagreement: {best_source} selected over "
                f"{source_name} (translation={translation:.3f} m, "
                f"rotation={rotation:.1f} deg)",
                throttle_duration_sec=2.0,
            )

        selected_sources = (
            source_label.removeprefix("fused:").split("+")
            if source_label.startswith("fused:")
            else [source_label]
        )
        source_poses = [
            self.source_poses[(source, object_id)] for source in selected_sources
        ]

        timestamp_ns = max(pose["timestamp_ns"] for pose in source_poses)
        if timestamp_ns <= self.last_fused_timestamp_ns.get(object_id, -1):
            # A backup's old measurement is not fresh evidence that the last
            # primary output remains valid after the primary reports LOST.
            previous_source = self.last_fused_source.get(object_id)
            if previous_source not in self.eligible_sources(object_id):
                self.publish_valid(object_id, False)
            return
        rotation = quaternion_xyzw_to_matrix(quaternion)
        previous = self.last_fused_pose.get(object_id)
        reacquired = previous is not None and self.can_reacquire(object_id, selected_sources)
        if reacquired:
            self.get_logger().warning(
                f"Reacquired {object_id} from {source_label} after a gap in accepted poses; "
                "fresh stable measurements replace the old position/orientation reference"
            )
            previous = None
        if previous is not None:
            if self.objects[object_id].get("rotation_symmetry") == "axial_z":
                rotation = align_axial_z_rotation_to_reference(
                    rotation, previous[1]
                )
                quaternion = matrix_to_quaternion_xyzw(rotation)
            rejection = self.continuity_rejection(
                object_id, source_label, position, rotation, timestamp_ns)
            if rejection:
                self.publish_valid(object_id, False)
                self.get_logger().warning(
                    rejection, throttle_duration_sec=2.0,
                )
                return

        fused = PoseStamped()
        fused.header.frame_id = self.base_frame
        fused.header.stamp.sec = timestamp_ns // 1_000_000_000
        fused.header.stamp.nanosec = timestamp_ns % 1_000_000_000
        fused.pose.position.x = float(position[0])
        fused.pose.position.y = float(position[1])
        fused.pose.position.z = float(position[2])
        fused.pose.orientation.x = float(quaternion[0])
        fused.pose.orientation.y = float(quaternion[1])
        fused.pose.orientation.z = float(quaternion[2])
        fused.pose.orientation.w = float(quaternion[3])

        self.base_publishers[object_id].publish(fused)
        self.publish_object_tf(object_id, fused)
        source_message = String()
        source_message.data = source_label
        self.source_publishers[object_id].publish(source_message)
        history = self.fused_motion_history.setdefault(object_id, [])
        if reacquired or self.last_fused_source.get(object_id) != source_label:
            history.clear()
        history.append({"position": position.copy(), "rotation": rotation.copy(),
                        "timestamp_ns": timestamp_ns})
        self.fused_motion_history[object_id] = history[-2:]
        self.last_fused_pose[object_id] = (position.copy(), rotation.copy())
        self.last_fused_timestamp_ns[object_id] = timestamp_ns
        self.last_fused_receive_monotonic[object_id] = time.monotonic()
        self.last_fused_source[object_id] = source_label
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
        affected_objects = set()
        for key, received_at in self.last_receive_monotonic.items():
            if received_at is not None and now - received_at > self.stale_timeout_sec:
                if self.source_poses[key] is not None:
                    self.source_poses[key] = None
                    self.previous_source_poses[key] = None
                    self.consecutive_valid[key] = 0
                    self.reacquisition_samples[key].clear()
                    affected_objects.add(key[1])
        for object_id in affected_objects:
            self.publish_fused(object_id)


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


if __name__ == "__main__":
    main()
