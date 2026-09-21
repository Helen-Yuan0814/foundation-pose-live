#!/usr/bin/env python3
"""Estimate base<-table from paired object centers, holding base<-primary fixed.

Produces a candidate and diagnostics only. Does not change calibration or ROS TF.
Use several stationary placements of the same object with both cameras fixed.
In placements mode object orientation is unused. Single-pose-axis mode aligns
the center and directed long axis, taking the remaining rotation from the prior.
Dependencies: numpy, scipy, PyYAML.
"""

import argparse
from datetime import datetime, timezone
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def rigid_fit(source, target):
    """Return target<-source; reject collinear/insufficient point sets."""
    source, target = np.asarray(source), np.asarray(target)
    if len(source) < 3 or source.shape != target.shape or source.shape[1] != 3:
        raise ValueError("Need at least three paired 3D points")
    a, b = source.mean(0), target.mean(0)
    for points in (source - a, target - b):
        spread = np.linalg.svd(points, compute_uv=False) / np.sqrt(len(points))
        if spread[1] < .005:
            raise ValueError("Placements are collinear or too close to determine rotation")
    u, _, vh = np.linalg.svd((source - a).T @ (target - b))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(vh.T @ u.T)
    rotation = vh.T @ correction @ u.T
    return rotation, b - rotation @ a


def transform_from_yaml(calibration):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(calibration["quaternion_xyzw"]).as_matrix()
    result[:3, 3] = calibration["translation"]
    return result


def pair_records(records, primary_frame, table_frame, object_id, max_skew_s=.060):
    streams = {}
    for frame in (primary_frame, table_frame):
        stream = [r for r in records if r.get("camera_frame") == frame
                  and r.get("object_id") == object_id
                  and r.get("tracking_status") == "TRACKING" and r.get("pose")]
        streams[frame] = sorted(stream, key=lambda r: r["timestamp"])
    primary, table = streams[primary_frame], streams[table_frame]
    if not primary or not table:
        return []
    stamps = np.array([r["timestamp"] for r in table], dtype=np.int64)
    pairs, used = [], set()
    for p in primary:
        index = int(np.searchsorted(stamps, p["timestamp"]))
        candidates = [i for i in (index - 1, index) if 0 <= i < len(table) and i not in used]
        if not candidates:
            continue
        index = min(candidates, key=lambda i: abs(int(stamps[i]) - p["timestamp"]))
        skew = abs(int(stamps[index]) - p["timestamp"]) / 1e9
        if skew > max_skew_s:
            continue
        t = table[index]
        xyz = np.asarray([p["pose"]["position"], t["pose"]["position"]], dtype=float)
        if xyz.shape != (2, 3) or not np.isfinite(xyz).all():
            continue
        used.add(index)
        pairs.append({"timestamp_ns": (int(stamps[index]) + p["timestamp"]) // 2,
                      "skew_s": skew, "primary": xyz[0].tolist(), "table": xyz[1].tolist(),
                      "primary_quaternion": p["pose"]["quaternion"],
                      "table_quaternion": t["pose"]["quaternion"]})
    return pairs


def stationary_placements(pairs, window_s=2., min_samples=15):
    """Accept quiet two-second windows and merge repeated locations equally."""
    if not pairs:
        return []
    origin = pairs[0]["timestamp_ns"]
    buckets = {}
    for pair in pairs:
        bucket = int((pair["timestamp_ns"] - origin) / (window_s * 1e9))
        buckets.setdefault(bucket, []).append(pair)
    placements = []
    for bucket in buckets.values():
        if len(bucket) < min_samples or (bucket[-1]["timestamp_ns"] - bucket[0]["timestamp_ns"]) / 1e9 < 1.2:
            continue
        primary, table = np.array([p["primary"] for p in bucket]), np.array([p["table"] for p in bucket])
        centers = np.median(primary, axis=0), np.median(table, axis=0)
        radii = [float(np.percentile(np.linalg.norm(points - center, axis=1), 95))
                 for points, center in zip((primary, table), centers)]
        if radii[0] > .006 or radii[1] > .012:
            continue
        existing = next((p for p in placements if np.linalg.norm(np.array(p["primary"]) - centers[0]) < .03
                         and np.linalg.norm(np.array(p["table"]) - centers[1]) < .03), None)
        if existing is None:
            placements.append({"primary": centers[0].tolist(), "table": centers[1].tolist(),
                               "windows": [bucket], "p95_jitter_m": radii})
        else:
            existing["windows"].append(bucket)
    for placement in placements:
        samples = [p for window in placement.pop("windows") for p in window]
        for name in ("primary", "table"):
            placement[name] = np.median([p[name] for p in samples], axis=0).tolist()
        placement["samples"] = len(samples)
        placement["start_timestamp_ns"] = samples[0]["timestamp_ns"]
        placement["end_timestamp_ns"] = samples[-1]["timestamp_ns"]
    return placements


def estimate(placements, reference):
    if len(placements) < 6:
        raise ValueError(f"Need at least 6 distinct stationary placements; found {len(placements)}")
    source = np.array([p["table"] for p in placements])
    primary = np.array([p["primary"] for p in placements])
    for name, points in (("primary", primary), ("table", source)):
        spread = np.linalg.svd(points - points.mean(0), compute_uv=False) / np.sqrt(len(points))
        if spread[0] < .05 or spread[1] < .025:
            raise ValueError(f"{name} placement coverage too small: principal spreads {spread.tolist()} m")
    triples = list(itertools.combinations(range(len(source)), 3))
    if len(triples) > 1000:
        rng = np.random.default_rng(0)
        triples = [triples[i] for i in rng.choice(len(triples), 1000, replace=False)]
    best = None
    for subset in triples:
        try:
            rot, trans = rigid_fit(source[list(subset)], primary[list(subset)])
        except ValueError:
            continue
        residual = np.linalg.norm(source @ rot.T + trans - primary, axis=1)
        inliers = residual < .020
        score = (int(inliers.sum()), -float(np.median(residual)))
        if best is None or score > best[0]:
            best = score, inliers
    if best is None or best[1].sum() < max(6, int(np.ceil(.8 * len(source)))):
        raise ValueError("No rigid transform explains at least six and 80% of the placements within 20 mm")
    inliers = best[1]
    rot, trans = rigid_fit(source[inliers], primary[inliers])
    residual = np.linalg.norm(source @ rot.T + trans - primary, axis=1)
    held_out = []
    indices = np.flatnonzero(inliers)
    for i in indices:
        training = indices[indices != i]
        rr, tt = rigid_fit(source[training], primary[training])
        held_out.append(float(np.linalg.norm(rr @ source[i] + tt - primary[i])))
    if max(held_out) > .025:
        raise ValueError(f"Leave-one-placement-out error too high: {max(held_out)*1000:.1f} mm")
    relative = np.eye(4)
    relative[:3, :3], relative[:3, 3] = rot, trans
    base_from_table = transform_from_yaml(reference) @ relative
    return base_from_table, {
        "T_primary_table": relative.tolist(),
        "placement_count": len(placements), "inlier_indices": indices.tolist(),
        "fit_residuals_m": residual.tolist(),
        "fit_inlier_rms_m": float(np.sqrt(np.mean(residual[inliers] ** 2))),
        "leave_one_placement_out_errors_m": held_out,
        "leave_one_placement_out_max_m": max(held_out),
        "independent_robot_frame_validation_completed": False
    }


def mean_axis(axes):
    center = axes.mean(0)
    if np.linalg.norm(center) < .8:
        raise ValueError("Marker long-axis estimates are inconsistent or flipped")
    center /= np.linalg.norm(center)
    error = np.arccos(np.clip(axes @ center, -1, 1))
    center = axes[error <= np.percentile(error, 90)].mean(0)
    return center / np.linalg.norm(center)


def closest_axis_rotation(old_rotation, source_axis, target_axis):
    """Resolve the one-axis rotational null space by minimum change to the prior."""
    current = old_rotation @ source_axis
    cross = np.cross(current, target_axis)
    sine, cosine = np.linalg.norm(cross), float(current @ target_axis)
    if sine < 1e-10:
        if cosine < 0:
            raise ValueError("Opposite axes: nib direction or tracking identity is ambiguous")
        return old_rotation.copy()
    delta = Rotation.from_rotvec(cross / sine * np.arctan2(sine, cosine)).as_matrix()
    return delta @ old_rotation


def estimate_single_axis(pairs, reference, previous_table):
    if len(pairs) < 200 or (pairs[-1]["timestamp_ns"] - pairs[0]["timestamp_ns"]) / 1e9 < 20:
        raise ValueError("Need at least 200 paired observations spanning 20 seconds")
    pos = {n: np.asarray([p[n] for p in pairs]) for n in ("primary", "table")}
    rots = {n: Rotation.from_quat([p[n + "_quaternion"] for p in pairs]) for n in pos}
    axes = {n: rots[n].as_matrix()[:, :, 2] for n in pos}
    for n in pos:
        center = np.median(pos[n], axis=0)
        p95 = np.percentile(np.linalg.norm(pos[n] - center, axis=1), 95)
        if p95 > .015:
            raise ValueError(f"{n} object center is not stationary: p95 spread {p95*1000:.1f} mm")
        axis = mean_axis(axes[n])
        if np.percentile(np.degrees(np.arccos(np.clip(axes[n] @ axis, -1, 1))), 95) > 8:
            raise ValueError(f"{n} long-axis estimates are too unstable")
    # Hold out the final third in time. This tests temporal agreement at one pose,
    # not unseen workspace locations and not robot-frame ground truth accuracy.
    split = int(len(pairs) * 2 / 3)
    bp, old = transform_from_yaml(reference), transform_from_yaml(previous_table)
    direction_p = bp[:3, :3] @ mean_axis(axes["primary"][:split])
    direction_t = mean_axis(axes["table"][:split])
    rotation = closest_axis_rotation(old[:3, :3], direction_t, direction_p)
    base_primary = pos["primary"] @ bp[:3, :3].T + bp[:3, 3]
    translation = np.median(base_primary[:split] - pos["table"][:split] @ rotation.T, axis=0)
    result = np.eye(4)
    result[:3, :3], result[:3, 3] = rotation, translation
    metrics = {"method": "single_pose_center_axis_alignment_with_rotation_prior",
               "unobservable_degree_of_freedom": "Rotation about the marker long axis",
               "rotation_prior": "Minimum rotation from previous table camera calibration",
               "training_pairs": split, "validation_pairs": len(pairs) - split,
               "window_start_timestamp_ns": pairs[0]["timestamp_ns"],
               "window_end_timestamp_ns": pairs[-1]["timestamp_ns"],
               "independent_robot_frame_validation_completed": False,
               "multi_position_validation_completed": False}
    for label, transform in (("before", old), ("after", result)):
        displacement = pos["table"] @ transform[:3, :3].T + transform[:3, 3] - base_primary
        distance = np.linalg.norm(displacement, axis=1)
        table_axes = axes["table"] @ transform[:3, :3].T
        primary_axes = axes["primary"] @ bp[:3, :3].T
        angles = np.degrees(np.arccos(np.clip(np.sum(table_axes * primary_axes, axis=1), -1, 1)))
        for part, subset in (("training", slice(None, split)), ("validation", slice(split, None))):
            metrics[f"{label}_{part}_position_median_m"] = float(np.median(distance[subset]))
            metrics[f"{label}_{part}_position_p95_m"] = float(np.percentile(distance[subset], 95))
            metrics[f"{label}_{part}_axis_median_deg"] = float(np.median(angles[subset]))
            metrics[f"{label}_{part}_axis_p95_deg"] = float(np.percentile(angles[subset], 95))
    if metrics["after_validation_position_p95_m"] > .020 or metrics["after_validation_axis_p95_deg"] > 8:
        raise ValueError("Held-out temporal agreement exceeds 20 mm / 8 degrees")
    metrics["camera_rotation_change_deg"] = float(np.degrees(Rotation.from_matrix(rotation @ old[:3, :3].T).magnitude()))
    metrics["camera_position_change_m"] = (translation - old[:3, 3]).tolist()
    metrics["T_base_table"] = result.tolist()
    return result, metrics


def estimate_single_full(pairs, reference, previous_table):
    """Use a stationary asymmetric object's full pose to recover all six DOFs."""
    if len(pairs) < 200 or (pairs[-1]["timestamp_ns"] - pairs[0]["timestamp_ns"]) / 1e9 < 20:
        raise ValueError("Need at least 200 paired observations spanning 20 seconds")
    positions = {n: np.asarray([p[n] for p in pairs]) for n in ("primary", "table")}
    rotations = {n: Rotation.from_quat([p[n + "_quaternion"] for p in pairs]) for n in positions}
    for name, xyz in positions.items():
        spread = np.percentile(np.linalg.norm(xyz - np.median(xyz, axis=0), axis=1), 95)
        if spread > .015:
            raise ValueError(f"{name} object center is not stationary: p95 spread {spread*1000:.1f} mm")
    split = int(len(pairs) * 2 / 3)
    relative_rotations = rotations["primary"] * rotations["table"].inv()
    training_rotations = relative_rotations[:split]
    mean = training_rotations.mean()
    for _ in range(3):
        deviation = (mean.inv() * training_rotations).magnitude()
        mean = training_rotations[deviation <= np.percentile(deviation, 90)].mean()
    if np.percentile(np.degrees((mean.inv() * training_rotations).magnitude()), 95) > 8:
        raise ValueError("Relative object rotations are unstable or ambiguous (p95 exceeds 8 degrees)")
    bp, old = transform_from_yaml(reference), transform_from_yaml(previous_table)
    result = np.eye(4)
    result[:3, :3] = bp[:3, :3] @ mean.as_matrix()
    base_primary = positions["primary"] @ bp[:3, :3].T + bp[:3, 3]
    result[:3, 3] = np.median(base_primary[:split] - positions["table"][:split] @ result[:3, :3].T, axis=0)
    metrics = {"method": "single_pose_full_se3_alignment",
               "training_pairs": split, "validation_pairs": len(pairs) - split,
               "window_start_timestamp_ns": pairs[0]["timestamp_ns"],
               "window_end_timestamp_ns": pairs[-1]["timestamp_ns"],
               "independent_robot_frame_validation_completed": False,
               "multi_position_validation_completed": False,
               "transform_equation": "T_base_table = T_base_primary @ T_primary_object @ inverse(T_table_object)"}
    for label, transform in (("before", old), ("after", result)):
        distances = np.linalg.norm(positions["table"] @ transform[:3, :3].T + transform[:3, 3] - base_primary, axis=1)
        target_rotations = Rotation.from_matrix(bp[:3, :3]) * rotations["primary"]
        predicted_rotations = Rotation.from_matrix(transform[:3, :3]) * rotations["table"]
        angles = np.degrees((target_rotations.inv() * predicted_rotations).magnitude())
        for part, subset in (("training", slice(None, split)), ("validation", slice(split, None))):
            metrics[f"{label}_{part}_position_median_m"] = float(np.median(distances[subset]))
            metrics[f"{label}_{part}_position_p95_m"] = float(np.percentile(distances[subset], 95))
            metrics[f"{label}_{part}_rotation_median_deg"] = float(np.median(angles[subset]))
            metrics[f"{label}_{part}_rotation_p95_deg"] = float(np.percentile(angles[subset], 95))
    if metrics["after_validation_position_p95_m"] > .020 or metrics["after_validation_rotation_p95_deg"] > 8:
        raise ValueError("Held-out temporal agreement exceeds 20 mm / 8 degrees")
    metrics["camera_rotation_change_deg"] = float(np.degrees(Rotation.from_matrix(result[:3, :3] @ old[:3, :3].T).magnitude()))
    metrics["camera_position_change_m"] = (result[:3, 3] - old[:3, 3]).tolist()
    metrics["T_base_table"] = result.tolist()
    return result, metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--table", type=Path, required=True)
    parser.add_argument("--start-timestamp-ns", type=int, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--object-id", default="clarus_marker_1")
    parser.add_argument("--method", choices=("placements", "single-pose-axis", "single-pose-full"), default="placements")
    args = parser.parse_args()
    reference, table = yaml.safe_load(args.reference.read_text()), yaml.safe_load(args.table.read_text())
    records = []
    for line in args.poses.read_text().splitlines():
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue  # A live file may end in a partially written record.
        if record.get("timestamp", 0) >= args.start_timestamp_ns:
            records.append(record)
    pairs = pair_records(records, reference["child_frame"], table["child_frame"], args.object_id)
    placements = stationary_placements(pairs)
    report = {"created_utc": datetime.now(timezone.utc).isoformat(),
              "reference_file": str(args.reference), "table_file": str(args.table),
              "reference_sha256": hashlib.sha256(args.reference.read_bytes()).hexdigest(),
              "previous_table_sha256": hashlib.sha256(args.table.read_bytes()).hexdigest(),
              "source_file": str(args.poses), "start_timestamp_ns": args.start_timestamp_ns,
              "record_count": len(records), "pair_count": len(pairs), "placements": placements,
              "max_pair_skew_s": max((p["skew_s"] for p in pairs), default=None)}
    args.output_dir.mkdir(parents=True, exist_ok=True)
    # Preserve the exact input used for this fit; the live source can be restarted.
    (args.output_dir / "observations.jsonl").write_text("".join(json.dumps(r) + "\n" for r in records))
    try:
        if args.method == "single-pose-axis":
            transform, metrics = estimate_single_axis(pairs, reference, table)
        elif args.method == "single-pose-full":
            transform, metrics = estimate_single_full(pairs, reference, table)
        else:
            transform, metrics = estimate(placements, reference)
        report.update(metrics)
        report["accepted"] = True
        candidate = {
            "calibrated": True, "parent_frame": reference["parent_frame"],
            "child_frame": table["child_frame"], "camera_serial": table["camera_serial"],
            "translation": transform[:3, 3].tolist(),
            "quaternion_xyzw": Rotation.from_matrix(transform[:3, :3]).as_quat().tolist(),
            "method": metrics.get("method", "cross_camera_stationary_object_center_alignment"),
            "reference_camera_serial": reference["camera_serial"],
            "reference_calibration_sha256": report["reference_sha256"],
            "calibration_object_id": args.object_id,
            "calibration_report": str(args.output_dir / "report.json"),
            "independent_validation_completed": False
        }
        if args.method == "single-pose-axis":
            candidate.update({
                "calibration_status": "provisional_single_pose_alignment",
                "rotation_prior": metrics["rotation_prior"],
                "unobservable_degree_of_freedom": metrics["unobservable_degree_of_freedom"],
                "multi_position_validation_completed": False,
                "calibration_placement_count": 1,
                "alignment_validation_position_p95_m": metrics["after_validation_position_p95_m"],
                "alignment_validation_axis_p95_deg": metrics["after_validation_axis_p95_deg"]
            })
        elif args.method == "single-pose-full":
            candidate.update({
                "calibration_status": "single_pose_alignment_temporally_validated",
                "multi_position_validation_completed": False,
                "calibration_placement_count": 1,
                "alignment_validation_position_p95_m": metrics["after_validation_position_p95_m"],
                "alignment_validation_rotation_p95_deg": metrics["after_validation_rotation_p95_deg"]
            })
        else:
            candidate.update({"fit_inlier_rms_m": metrics["fit_inlier_rms_m"],
                              "leave_one_placement_out_max_m": metrics["leave_one_placement_out_max_m"],
                              "calibration_placement_count": len(metrics["inlier_indices"])})
        (args.output_dir / "candidate.yml").write_text(yaml.safe_dump(candidate, sort_keys=False))
    except ValueError as error:
        report.update({"accepted": False, "reason": str(error)})
        (args.output_dir / "candidate.yml").unlink(missing_ok=True)
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "placements"}, indent=2))
    print(f"Distinct stationary placements: {len(placements)}")


if __name__ == "__main__":
    main()
