import json
import os
import re
import sys
from dataclasses import dataclass

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class ObjectSpec:
    object_id: str
    category: str
    mesh_path: str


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
        specs.append(ObjectSpec(object_id, category, mesh_path))

    camera_frame = str(
        config.get("camera_frame", "camera_color_optical_frame")
    ).strip()
    if not camera_frame:
        raise ValueError("camera_frame cannot be empty")

    return {
        "camera_serial": (
            str(config["camera_serial"]).strip()
            if config.get("camera_serial") is not None
            else None
        ),
        "camera_frame": camera_frame,
        "pose_output": config.get("pose_output", "output/poses.jsonl"),
        "mask_dir": config.get("mask_dir", "output/masks"),
        "objects": specs,
    }


def pose_record(
    *,
    timestamp_ns,
    camera_timestamp_ms,
    frame_number,
    camera_frame,
    spec,
    transform,
    tracking_status="TRACKING",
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
