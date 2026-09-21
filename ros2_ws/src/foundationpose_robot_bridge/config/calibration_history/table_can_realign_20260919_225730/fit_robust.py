"""Fit this archived capture using stationary block centers and raw holdout checks.

The standard fit rejected raw primary jitter. This alternative checks whether
five-second median centers move, retains all raw position observations for
fitting/validation, and does not change the production fitter's thresholds.
"""
from pathlib import Path
import json
import hashlib
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

folder = Path(__file__).resolve().parent
repo = next(p for p in folder.parents if (p / "calibrate_table_from_tracking.py").exists())
sys.path.insert(0, str(repo))
from calibrate_table_from_tracking import pair_records, transform_from_yaml

primary = yaml.safe_load((folder / "before_source_calibration_dual_primary.yml").read_text())
previous = yaml.safe_load((folder / "before_source_calibration_dual_table.yml").read_text())
records = [json.loads(line) for line in (folder / "capture_window.jsonl").read_text().splitlines()]
pairs = pair_records(records, primary["child_frame"], previous["child_frame"], "meat_can_1", max_skew_s=.100)
timestamps = np.array([p["timestamp_ns"] for p in pairs], dtype=np.int64)
assert len(pairs) >= 200 and timestamps[-1] - timestamps[0] >= 20e9
positions = {name: np.array([p[name] for p in pairs]) for name in ("primary", "table")}
rotations = {name: Rotation.from_quat([p[name + "_quaternion"] for p in pairs]) for name in positions}
report = {"method": "single_pose_full_se3_robust_alignment", "pair_count": len(pairs),
          "max_pair_skew_s": max(p["skew_s"] for p in pairs), "pairing_limit_s": .100,
          "pairing_rationale": "Stationary target; sequential 1280x720 inference. Five-second median centers must stay within 5 mm.",
          "window_start_timestamp_ns": int(timestamps[0]), "window_end_timestamp_ns": int(timestamps[-1]),
          "stationarity_method": "five_second_median_centers", "stationarity_limit_m": .005,
          "validation_position_p95_limit_m": .020, "validation_rotation_p95_limit_deg": 8.,
          "independent_robot_frame_validation_completed": False,
          "multi_position_validation_completed": False,
          "standard_fit_rejection": json.loads((folder / "report.json").read_text())["reason"]}
blocks = (timestamps - timestamps[0]) // 5_000_000_000
for name, xyz in positions.items():
    centers = np.array([np.median(xyz[blocks == b], axis=0) for b in np.unique(blocks) if (blocks == b).sum() >= 25])
    assert len(centers) >= 4, "Insufficient stationary time blocks"
    max_shift = float(np.linalg.norm(centers - np.median(centers, axis=0), axis=1).max())
    report[name + "_block_center_max_shift_m"] = max_shift
    report[name + "_raw_position_p95_m"] = float(np.percentile(np.linalg.norm(xyz - np.median(xyz, axis=0), axis=1), 95))
    report[name + "_block_centers"] = centers.tolist()
    report[name + "_stationarity_passed"] = max_shift <= .005

split = len(pairs) * 2 // 3
relative = rotations["primary"] * rotations["table"].inv()
training = relative[:split]
mean = training.mean()
for _ in range(3):
    deviation = (mean.inv() * training).magnitude()
    mean = training[deviation <= np.percentile(deviation, 90)].mean()
assert np.percentile(np.degrees((mean.inv() * training).magnitude()), 95) <= 8
base = transform_from_yaml(primary)
old = transform_from_yaml(previous)
result = np.eye(4)
result[:3, :3] = base[:3, :3] @ mean.as_matrix()
base_positions = positions["primary"] @ base[:3, :3].T + base[:3, 3]
result[:3, 3] = np.median(base_positions[:split] - positions["table"][:split] @ result[:3, :3].T, axis=0)
for label, transform in (("before", old), ("after", result)):
    distances = np.linalg.norm(positions["table"] @ transform[:3, :3].T + transform[:3, 3] - base_positions, axis=1)
    angles = np.degrees(((Rotation.from_matrix(base[:3, :3]) * rotations["primary"]).inv() *
                        (Rotation.from_matrix(transform[:3, :3]) * rotations["table"])).magnitude())
    for part, subset in (("training", slice(None, split)), ("validation", slice(split, None))):
        report[f"{label}_{part}_position_median_m"] = float(np.median(distances[subset]))
        report[f"{label}_{part}_position_p95_m"] = float(np.percentile(distances[subset], 95))
        report[f"{label}_{part}_rotation_median_deg"] = float(np.median(angles[subset]))
        report[f"{label}_{part}_rotation_p95_deg"] = float(np.percentile(angles[subset], 95))
report.update(training_pairs=split, validation_pairs=len(pairs)-split,
              camera_rotation_change_deg=float(np.degrees(Rotation.from_matrix(result[:3, :3] @ old[:3, :3].T).magnitude())),
              camera_translation_change_m=float(np.linalg.norm(result[:3, 3] - old[:3, 3])),
              T_base_table=result.tolist())
report["accepted"] = all(report[n + "_stationarity_passed"] for n in positions) and report["after_validation_position_p95_m"] <= .020 and report["after_validation_rotation_p95_deg"] <= 8
(folder / "robust_report.json").write_text(json.dumps(report, indent=2) + "\n")
print(json.dumps({k: v for k, v in report.items() if not k.endswith("_block_centers")}, indent=2))
if not report["accepted"]:
    raise SystemExit("Stationarity or raw held-out validation failed; no candidate produced")
candidate = dict(calibrated=True, parent_frame=primary["parent_frame"], child_frame=previous["child_frame"],
                 camera_serial=previous["camera_serial"], translation=result[:3, 3].tolist(),
                 quaternion_xyzw=Rotation.from_matrix(result[:3, :3]).as_quat().tolist(),
                 method=report["method"], reference_camera_serial=primary["camera_serial"],
                 reference_calibration_sha256=hashlib.sha256((folder / "before_source_calibration_dual_primary.yml").read_bytes()).hexdigest(),
                 calibration_object_id="meat_can_1", calibration_report=str((folder / "robust_report.json").relative_to(repo)),
                 independent_validation_completed=False, multi_position_validation_completed=False,
                 calibration_placement_count=1, calibration_status="single_pose_alignment_temporally_validated",
                 alignment_validation_position_p95_m=report["after_validation_position_p95_m"],
                 alignment_validation_rotation_p95_deg=report["after_validation_rotation_p95_deg"])
(folder / "candidate.yml").write_text(yaml.safe_dump(candidate, sort_keys=False))
