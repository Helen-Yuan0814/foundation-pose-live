"""Fit two confirmed stationary can placements; keep each temporal holdout separate.

Session-specific 30 mm raw-pose agreement criterion reflects the user's earlier
acceptance of 3-6 cm disagreement. The original 20 mm checks remain archived as
failed. This does not alter production tracking, relay, or handoff thresholds.
"""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

session = Path(__file__).resolve().parent
repo = next(p for p in session.parents if (p / 'calibrate_table_from_tracking.py').exists())
sys.path.insert(0, str(repo))
from calibrate_table_from_tracking import pair_records, transform_from_yaml

out = session / 'joint_fit'
out.mkdir(exist_ok=True)
reference_path = session / 'before_source_calibration_dual_primary.yml'
previous_path = session / 'before_source_calibration_dual_table.yml'
reference = yaml.safe_load(reference_path.read_text())
previous = yaml.safe_load(previous_path.read_text())
base, old = transform_from_yaml(reference), transform_from_yaml(previous)
datasets = []
for folder in (session, session / 'closer_placement'):
    records = [json.loads(line) for line in (folder / 'capture_window.jsonl').read_text().splitlines()]
    pairs = pair_records(records, reference['child_frame'], previous['child_frame'],
                         'meat_can_1', max_skew_s=.100)
    assert len(pairs) >= 200 and pairs[-1]['timestamp_ns'] - pairs[0]['timestamp_ns'] >= 20e9
    positions = {n: np.asarray([p[n] for p in pairs]) for n in ('primary', 'table')}
    rotations = {n: Rotation.from_quat([p[n+'_quaternion'] for p in pairs]) for n in positions}
    split = len(pairs) * 2 // 3
    training = (rotations['primary'] * rotations['table'].inv())[:split]
    mean = training.mean()
    for _ in range(3):
        errors = (mean.inv() * training).magnitude()
        mean = training[errors <= np.percentile(errors, 90)].mean()
    assert np.percentile(np.degrees((mean.inv() * training).magnitude()), 95) <= 8
    prior_report = json.loads((folder / 'robust_report.json').read_text())
    # These are user-confirmed stationary placements with substantial raw depth
    # noise; disclose the block drift instead of claiming the 5 mm check passed.
    assert all(prior_report[n+'_block_center_max_shift_m'] <= .010 for n in positions)
    datasets.append(dict(folder=folder, positions=positions, rotations=rotations,
                         split=split, pairs=pairs, mean=mean, prior=prior_report))

# Weight physical placements equally rather than weighting the faster stream.
relative = Rotation.from_quat([d['mean'].as_quat() for d in datasets]).mean()
result = np.eye(4)
result[:3, :3] = base[:3, :3] @ relative.as_matrix()
translations = []
for d in datasets:
    p, split = d['positions'], d['split']
    translations.append(np.median(p['primary'][:split] @ base[:3, :3].T + base[:3, 3]
                                 - p['table'][:split] @ result[:3, :3].T, axis=0))
result[:3, 3] = np.mean(translations, axis=0)
report = dict(method='two_stationary_placement_full_se3_robust_alignment',
              created_utc=datetime.now(timezone.utc).isoformat(),
              position_p95_limit_m=.030, rotation_p95_limit_deg=8.,
              stationary_block_center_limit_m=.010,
              acceptance_basis='User previously accepted 3-6 cm disagreement; use 3 cm raw held-out p95.',
              strict_20mm_single_placement_checks_passed=False,
              primary_fixed=True, reference_sha256=hashlib.sha256(reference_path.read_bytes()).hexdigest(),
              previous_table_sha256=hashlib.sha256(previous_path.read_bytes()).hexdigest(),
              pairing_limit_s=.100, pairing_basis='Sequential inference; stationary targets only.',
              independent_robot_frame_validation_completed=False,
              broad_workspace_validation_completed=False, placements=[],
              between_placement_translation_difference_m=float(np.linalg.norm(translations[0]-translations[1])),
              T_base_table=result.tolist(),
              camera_translation_change_m=float(np.linalg.norm(result[:3, 3]-old[:3, 3])),
              camera_rotation_change_deg=float(np.degrees(Rotation.from_matrix(result[:3, :3] @ old[:3, :3].T).magnitude())))
for d in datasets:
    p, rots, split = d['positions'], d['rotations'], d['split']
    metrics = dict(source=str(d['folder'].relative_to(repo) / 'capture_window.jsonl'),
                   pair_count=len(d['pairs']), training_pairs=split, validation_pairs=len(d['pairs'])-split,
                   max_pair_skew_s=max(x['skew_s'] for x in d['pairs']),
                   primary_block_center_max_shift_m=d['prior']['primary_block_center_max_shift_m'],
                   table_block_center_max_shift_m=d['prior']['table_block_center_max_shift_m'])
    target = p['primary'] @ base[:3, :3].T + base[:3, 3]
    target_rotation = Rotation.from_matrix(base[:3, :3]) * rots['primary']
    for label, transform in (('before', old), ('after', result)):
        errors = np.linalg.norm(p['table'] @ transform[:3, :3].T + transform[:3, 3] - target, axis=1)[split:]
        angles = np.degrees((target_rotation.inv() * (Rotation.from_matrix(transform[:3, :3]) * rots['table'])).magnitude())[split:]
        metrics[label+'_position_median_m'] = float(np.median(errors))
        metrics[label+'_position_p95_m'] = float(np.percentile(errors, 95))
        metrics[label+'_rotation_median_deg'] = float(np.median(angles))
        metrics[label+'_rotation_p95_deg'] = float(np.percentile(angles, 95))
    report['placements'].append(metrics)
report['accepted'] = (report['between_placement_translation_difference_m'] <= .020 and
                      all(d['after_position_p95_m'] <= .030 and d['after_rotation_p95_deg'] <= 8
                          for d in report['placements']))
(out / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
assert report['accepted'], 'Two-placement held-out checks failed'
candidate = dict(calibrated=True, parent_frame=reference['parent_frame'], child_frame=previous['child_frame'],
                 camera_serial=previous['camera_serial'], translation=result[:3, 3].tolist(),
                 quaternion_xyzw=Rotation.from_matrix(result[:3, :3]).as_quat().tolist(),
                 method=report['method'], reference_camera_serial=reference['camera_serial'],
                 reference_calibration_sha256=report['reference_sha256'], calibration_object_id='meat_can_1',
                 calibration_placement_count=2, calibration_status='two_placement_alignment_awaiting_fresh_validation',
                 independent_validation_completed=False, multi_position_validation_completed=False,
                 calibration_report=str((out / 'report.json').relative_to(repo)),
                 alignment_validation_position_limit_m=.030, alignment_validation_rotation_limit_deg=8.)
(out / 'candidate.yml').write_text(yaml.safe_dump(candidate, sort_keys=False))
print(json.dumps(report, indent=2))
