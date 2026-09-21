import json
import math
import os
import re
import socket
import sys
from dataclasses import dataclass, field

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class ObjectSpec:
    object_id: str
    category: str
    mesh_path: str
    rotation_symmetry: str = "none"
    depth_check_max_width: int = 320


@dataclass(frozen=True)
class CameraSpec:
    name: str
    serial: str
    frame: str
    width: int = 640
    height: int = 480
    fps: int = 30
    color_controls: dict = field(default_factory=dict)
    depth_laser_power: float | None = None


def should_track_camera(is_preferred, preferred_healthy, stride_cycle):
    """Choose full-rate or keep-warm tracking for an adaptive camera cycle."""
    if is_preferred:
        return True  # Recovery must not starve the primary or its other objects.
    return bool(not preferred_healthy or stride_cycle)


def _expand_path(path, base_dir):
    expanded = os.path.expanduser(os.path.expandvars(str(path)))
    if "$" in expanded:
        raise ValueError(
            f"Unresolved environment variable in path '{path}'. "
            "Set YCB_VIDEO_DIR or replace the path in the configuration."
        )
    if not os.path.isabs(expanded):
        expanded = os.path.join(base_dir, expanded)
    return os.path.abspath(expanded)


def load_pose_source_config(config_path):
    config_path = os.path.abspath(os.path.expanduser(config_path))
    with open(config_path, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}

    objects = config.get("objects")
    if not isinstance(objects, list) or not objects:
        raise ValueError("Configuration must contain a non-empty 'objects' list")

    config_dir = os.path.dirname(config_path)
    specs = []
    seen_ids = set()
    for index, item in enumerate(objects):
        if not isinstance(item, dict):
            raise ValueError(f"objects[{index}] must be a mapping")

        object_id = str(item.get("id", "")).strip()
        category = str(item.get("category", "")).strip()
        mesh = item.get("mesh")
        if not object_id or not category or not mesh:
            raise ValueError(
                f"objects[{index}] requires non-empty id, category, and mesh values"
            )
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", object_id):
            raise ValueError(
                f"Object id '{object_id}' may only contain letters, numbers, '.', '_', and '-'"
            )
        if object_id in seen_ids:
            raise ValueError(f"Duplicate object id '{object_id}'")
        seen_ids.add(object_id)

        mesh_path = _expand_path(mesh, config_dir)
        if not os.path.isfile(mesh_path):
            raise FileNotFoundError(
                f"Mesh for {object_id} was not found: {mesh_path}"
            )
        # Preserve the legacy bowl behavior; other objects opt in explicitly.
        rotation_symmetry = item.get(
            "rotation_symmetry", "axial_z" if category == "bowl" else "none"
        )
        if rotation_symmetry not in ("none", "axial_z"):
            raise ValueError(
                f"Unsupported rotation_symmetry '{rotation_symmetry}' for {object_id}"
            )
        depth_check_max_width = item.get("depth_check_max_width", 320)
        if (isinstance(depth_check_max_width, bool)
                or not isinstance(depth_check_max_width, int)
                or depth_check_max_width < 32):
            raise ValueError(f"depth_check_max_width for {object_id} must be an integer >= 32")
        specs.append(ObjectSpec(object_id, category, mesh_path, rotation_symmetry,
                                depth_check_max_width))

    camera_items = config.get("cameras")
    if camera_items is None:
        camera_items = [
            {
                "name": "camera",
                "serial": config.get("camera_serial"),
                "frame": config.get(
                    "camera_frame", "camera_color_optical_frame"
                ),
            }
        ]
    if not isinstance(camera_items, list) or not camera_items:
        raise ValueError("'cameras' must be a non-empty list")

    cameras = []
    seen_camera_names = set()
    seen_camera_serials = set()
    seen_camera_frames = set()
    for index, item in enumerate(camera_items):
        if not isinstance(item, dict):
            raise ValueError(f"cameras[{index}] must be a mapping")
        name = str(item.get("name", "")).strip()
        serial_value = item.get("serial")
        serial = str(serial_value).strip() if serial_value is not None else ""
        frame = str(item.get("frame", "")).strip()
        width = int(item.get("width", 640))
        height = int(item.get("height", 480))
        fps = int(item.get("fps", 30))
        depth_laser_power = item.get("depth_laser_power")
        if depth_laser_power is not None:
            depth_laser_power = float(depth_laser_power)
            if not math.isfinite(depth_laser_power) or depth_laser_power < 0:
                raise ValueError("depth_laser_power must be finite and nonnegative")
        color_controls = item.get("color_controls", {}) or {}
        if color_controls:
            if not isinstance(color_controls, dict) or set(color_controls) != {"exposure", "gain", "white_balance"}:
                raise ValueError("color_controls requires exposure, gain, and white_balance")
            color_controls = {k: float(v) for k, v in color_controls.items()}
            if not all(math.isfinite(v) and v >= 0 for v in color_controls.values()):
                raise ValueError("color_controls must contain finite, nonnegative values")
        if not name or not frame:
            raise ValueError(f"cameras[{index}] requires non-empty name and frame")
        if width <= 0 or height <= 0 or fps <= 0:
            raise ValueError(
                f"cameras[{index}] width, height, and fps must be positive"
            )
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", name):
            raise ValueError(
                f"Camera name '{name}' may only contain letters, numbers, '.', '_', and '-'"
            )
        if name in seen_camera_names:
            raise ValueError(f"Duplicate camera name '{name}'")
        if serial and serial in seen_camera_serials:
            raise ValueError(f"Duplicate camera serial '{serial}'")
        if frame in seen_camera_frames:
            raise ValueError(f"Duplicate camera frame '{frame}'")
        seen_camera_names.add(name)
        if serial:
            seen_camera_serials.add(serial)
        seen_camera_frames.add(frame)
        cameras.append(
            CameraSpec(
                name=name,
                serial=serial,
                frame=frame,
                width=width,
                height=height,
                fps=fps,
                color_controls=color_controls,
                depth_laser_power=depth_laser_power,
            )
        )

    validation = config.get("validation", {}) or {}
    recovery = config.get("recovery", {})
    if not isinstance(recovery, dict):
        raise ValueError("recovery must be a mapping")
    auto_reselect = recovery.get("auto_reselect_on_loss", False)
    if not isinstance(auto_reselect, bool):
        raise ValueError("recovery.auto_reselect_on_loss must be a boolean")
    recovery_settings = {"auto_reselect_on_loss": auto_reselect}
    for name, default in (("lost_seconds", 2.), ("rearm_seconds", 5.), ("cooldown_seconds", 30.)):
        value = recovery.get(name, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"recovery.{name} must be a finite positive number")
        recovery_settings[name] = float(value)
    udp = (config.get("transport", {}) or {}).get("udp", {}) or {}

    return {
        # Keep the singular keys for callers using the original one-camera schema.
        "camera_serial": cameras[0].serial or None,
        "camera_frame": cameras[0].frame,
        "cameras": cameras,
        "pose_output": config.get("pose_output", "output/poses.jsonl"),
        "mask_dir": config.get("mask_dir", "output/masks"),
        "objects": specs,
        "rgb_stream": config.get("rgb_stream", {}) or {},
        "recovery": recovery_settings,
        "validation": {
            "min_depth_m": float(validation.get("min_depth_m", 0.15)),
            "max_depth_m": float(validation.get("max_depth_m", 2.0)),
            "max_translation_jump_m": float(
                validation.get("max_translation_jump_m", 0.15)
            ),
            "max_rotation_jump_deg": float(
                validation.get("max_rotation_jump_deg", 60.0)
            ),
            "max_rotation_orthogonality_error": float(
                validation.get("max_rotation_orthogonality_error", 0.05)
            ),
        },
        "udp": {
            "enabled": bool(udp.get("enabled", False)),
            "host": str(udp.get("host", "127.0.0.1")),
            "port": int(udp.get("port", 5005)),
        },
    }


def pose_record(
    *,
    timestamp_ns,
    camera_timestamp_ms,
    frame_number,
    camera_frame,
    camera_name=None,
    spec,
    transform,
    tracking_status="TRACKING",
    validation_reason=None,
):
    record = {
        "timestamp": int(timestamp_ns),
        "timestamp_unit": "nanoseconds",
        "camera_timestamp_ms": float(camera_timestamp_ms),
        "frame_number": int(frame_number),
        "camera_frame": camera_frame,
        "object_id": spec.object_id,
        "category": spec.category,
        "mesh": spec.mesh_path,
        "tracking_status": tracking_status,
    }
    if camera_name:
        record["camera_name"] = str(camera_name)
    if validation_reason:
        record["validation_reason"] = str(validation_reason)
    if transform is None:
        record["pose"] = None
        return record

    transform = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    if not np.isfinite(transform).all():
        raise ValueError(f"Pose for {spec.object_id} contains non-finite values")

    quaternion = Rotation.from_matrix(transform[:3, :3]).as_quat()
    record["pose"] = {
        "position": [float(value) for value in transform[:3, 3]],
        "quaternion": [float(value) for value in quaternion],
    }
    return record


class JsonlPosePublisher:
    def __init__(self, output_path, publish_stdout=False):
        self.publish_stdout = publish_stdout
        self.output_path = output_path
        self.stream = None

        if output_path == "-":
            self.stream = sys.stdout
            self.publish_stdout = False
        elif output_path:
            output_path = os.path.abspath(os.path.expanduser(output_path))
            os.makedirs(os.path.dirname(output_path), exist_ok=True)
            self.output_path = output_path
            self.stream = open(output_path, "w", encoding="utf-8", buffering=1)

    def publish(self, record):
        line = json.dumps(record, separators=(",", ":"), allow_nan=False)
        if self.stream is not None:
            self.stream.write(line + "\n")
            self.stream.flush()
        if self.publish_stdout:
            print(f"POSE {line}", flush=True)

    def close(self):
        if self.stream not in (None, sys.stdout, sys.stderr):
            self.stream.close()
            self.stream = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()


class UdpPosePublisher:
    def __init__(self, host, port):
        if not 1 <= int(port) <= 65535:
            raise ValueError(f"UDP port must be between 1 and 65535, got {port}")
        self.destination = (str(host), int(port))
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def publish(self, record):
        payload = json.dumps(record, separators=(",", ":"), allow_nan=False).encode(
            "utf-8"
        )
        if len(payload) > 65507:
            raise ValueError("Pose record is too large for one UDP datagram")
        self.socket.sendto(payload, self.destination)

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None


class PosePublisherGroup:
    def __init__(self, publishers):
        self.publishers = [publisher for publisher in publishers if publisher is not None]

    def publish(self, record):
        for publisher in self.publishers:
            publisher.publish(record)

    def close(self):
        for publisher in reversed(self.publishers):
            publisher.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()


class PoseValidator:
    def __init__(
        self,
        *,
        min_depth_m,
        max_depth_m,
        max_translation_jump_m,
        max_rotation_jump_deg,
        max_rotation_orthogonality_error,
        rotation_symmetry="none",
    ):
        if not 0 <= min_depth_m < max_depth_m:
            raise ValueError("Validation depth range is invalid")
        if max_translation_jump_m <= 0 or max_rotation_jump_deg <= 0:
            raise ValueError("Pose jump limits must be positive")
        self.min_depth_m = min_depth_m
        self.max_depth_m = max_depth_m
        self.max_translation_jump_m = max_translation_jump_m
        self.max_rotation_jump_rad = math.radians(max_rotation_jump_deg)
        self.max_rotation_orthogonality_error = max_rotation_orthogonality_error
        self.last_accepted_pose = None
        if rotation_symmetry not in ("none", "axial_z"):
            raise ValueError("Unsupported pose rotation symmetry")
        self.rotation_symmetry = rotation_symmetry

    def validate(self, transform):
        try:
            transform = np.asarray(transform, dtype=np.float64).reshape(4, 4)
        except (TypeError, ValueError):
            return False, "pose_shape"
        if not np.isfinite(transform).all():
            return False, "non_finite_pose"
        if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-4):
            return False, "invalid_homogeneous_row"

        rotation = transform[:3, :3]
        orthogonality_error = np.linalg.norm(
            rotation.T @ rotation - np.eye(3), ord="fro"
        )
        if (
            orthogonality_error > self.max_rotation_orthogonality_error
            or np.linalg.det(rotation) <= 0
        ):
            return False, "invalid_rotation"

        depth = float(transform[2, 3])
        if not self.min_depth_m <= depth <= self.max_depth_m:
            return False, "depth_out_of_range"

        if self.last_accepted_pose is not None:
            translation_jump = np.linalg.norm(
                transform[:3, 3] - self.last_accepted_pose[:3, 3]
            )
            if translation_jump > self.max_translation_jump_m:
                return False, "translation_jump"

            relative_rotation = self.last_accepted_pose[:3, :3].T @ rotation
            if self.rotation_symmetry == "axial_z":
                # Ignore spin about local Z, retaining the directed axis tilt.
                cosine = np.clip(relative_rotation[2, 2], -1.0, 1.0)
            else:
                cosine = np.clip((np.trace(relative_rotation) - 1.0) / 2.0, -1.0, 1.0)
            if math.acos(cosine) > self.max_rotation_jump_rad:
                return False, "rotation_jump"

        self.last_accepted_pose = transform.copy()
        return True, None
